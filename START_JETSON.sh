#!/usr/bin/env bash
# ORTHOALIGN AI — démarrage du contrôleur unique sur la Jetson.
# Usage : ./START_JETSON.sh [--synthetic] [--no-ros] [--no-open]
# Aucun mouvement physique n'est déclenché par ce script.
set -uo pipefail
cd -- "$(dirname -- "$0")" || exit 1

SYNTHETIC=0
NO_ROS=0
OPEN_LOCAL=0
NO_OPEN=0
for arg in "$@"; do
  case "$arg" in
    --synthetic) SYNTHETIC=1 ;;
    --no-ros) NO_ROS=1 ;;
    --no-open) NO_OPEN=1 ;;
    --open) OPEN_LOCAL=1 ;;
    -h|--help)
      sed -n '2,6p' "$0"
      exit 0
      ;;
    *) echo "Option inconnue : $arg" >&2; exit 2 ;;
  esac
done

mkdir -p logs/run logs/live
# shellcheck disable=SC1091
source tools/env_defaults.sh
load_env_defaults config/workflows.env .env config/banc.env
export ORTHO_API_HOST="${ORTHO_API_HOST:-127.0.0.1}"
export ORTHO_API_PORT="${ORTHO_API_PORT:-5000}"
export ORTHO_WS_HOST="${ORTHO_WS_HOST:-127.0.0.1}"
export ORTHO_WS_PORT="${ORTHO_WS_PORT:-8765}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-${ORTHO_ROS_DOMAIN_ID:-0}}"
export ORTHO_ROS_BRIDGE_API="${ORTHO_ROS_BRIDGE_API:-http://127.0.0.1:${ORTHO_API_PORT}}"
export ROS_LOG_DIR="${ROS_LOG_DIR:-$PWD/logs/ros}"
export ROS_HOME="${ROS_HOME:-$PWD/logs/ros_home}"
mkdir -p "$ROS_LOG_DIR" "$ROS_HOME"
export ORT_DISABLE_TELEMETRY=1
export OPENBLAS_NUM_THREADS=1
export OMP_NUM_THREADS=1
export MKL_NUM_THREADS=1
if [[ "${ORTHO_OPEN_LOCAL_TWIN:-0}" == "1" || "$OPEN_LOCAL" == "1" ]]; then
  OPEN_LOCAL=1
fi
if [[ "$NO_OPEN" == "1" ]]; then OPEN_LOCAL=0; fi

if [[ "${EUID:-$(id -u)}" -eq 0 ]]; then
  echo "Ne pas lancer ce script avec sudo/root : il ouvrirait le matériel avec un autre propriétaire." >&2
  exit 1
fi

# Un seul lancement de la storyline Jetson à la fois.
exec 9>logs/run/start_jetson.lock
if ! flock -n 9; then
  echo "Un démarrage OrthoAlign est déjà en cours (logs/run/start_jetson.lock)." >&2
  exit 1
fi
if [[ -f logs/run/server.pid ]] && kill -0 "$(cat logs/run/server.pid)" 2>/dev/null; then
  echo "Le contrôleur OrthoAlign tourne déjà (PID $(cat logs/run/server.pid)). Utiliser STOP_SYSTEM.sh." >&2
  exit 1
fi

if [[ "$SYNTHETIC" == "1" ]]; then
  echo "MODE SYNTHÉTIQUE : aucun matériel ne sera ouvert. Ce n'est pas un essai banc."
  python3 -m orthoalign_live.preflight --no-hardware-probe --strict || {
    echo "Diagnostic logiciel bloquant. Corriger avant de continuer." >&2
    exit 1
  }
else
  echo "== Diagnostic matériel (aucun mouvement, port série non ouvert) =="
  python3 -m orthoalign_live.preflight --strict || {
    echo
    echo "Diagnostic bloquant : corriger les points ci-dessus avant l'armement."
    echo "Le banc n'a PAS été ouvert et aucun mouvement n'a été commandé."
    exit 1
  }
  if [[ "${ORTHO_SKIP_GPU_PREPARE:-0}" != "1" ]]; then
    echo "== Préparation du moteur d'inférence =="
    bash tools/build_cuda_resize.sh >logs/live/gpu-build.log 2>&1 || true
    echo "Chargement du modèle SEG (construction TensorRT éventuelle, plusieurs minutes)…"
    python3 -m orthoalign_live.check_gpu >logs/live/gpu-check.log 2>&1 || true
    grep -E '^(Moteur SEG|Device|Précision|Inférence|Prétraitement|GPU inactif|ERREUR|Repli)' \
      logs/live/gpu-check.log || tail -n 8 logs/live/gpu-check.log
  fi
fi

# Démarrage du contrôleur. Le PID et le log sont locaux et ignorés par Git.
if [[ "$SYNTHETIC" == "1" ]]; then
  SERVER_ARGS=(--synthetic)
else
  SERVER_ARGS=()
fi
python3 -u -m orthoalign_live.server \
  --host "$ORTHO_API_HOST" --port "$ORTHO_API_PORT" \
  --ws-host "$ORTHO_WS_HOST" --ws-port "$ORTHO_WS_PORT" \
  "${SERVER_ARGS[@]}" >logs/live/server.log 2>&1 9>&- &
SERVER_PID=$!
echo "$SERVER_PID" > logs/run/server.pid

ros_sourced() {
  # Source discret de ROS 2 dans un sous-shell. Les setup.bash ne sont pas
  # compatibles avec set -u.
  set +u
  if [[ -f "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash" ]]; then
    # shellcheck disable=SC1090
    source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash" >/dev/null 2>&1 || true
  fi
  if [[ -f "$PWD/install/setup.bash" ]]; then
    # shellcheck disable=SC1091
    source "$PWD/install/setup.bash" >/dev/null 2>&1 || true
  fi
  if [[ -f "$PWD/orthoalign_p09/ros2_ws/install/setup.bash" ]]; then
    # shellcheck disable=SC1091
    source "$PWD/orthoalign_p09/ros2_ws/install/setup.bash" >/dev/null 2>&1 || true
  fi
  set -u
}

ready=0
for _attempt in $(seq 1 240); do
  if ! kill -0 "$SERVER_PID" 2>/dev/null; then
    echo "Le contrôleur s'est arrêté au démarrage. Journal :" >&2
    tail -n 40 logs/live/server.log >&2 || true
    exit 1
  fi
  if command -v curl >/dev/null 2>&1; then
    if curl -fsS --max-time 1 "http://127.0.0.1:${ORTHO_API_PORT}/api/health" >/dev/null 2>&1; then
      ready=1
      break
    fi
  else
    if python3 -c "import urllib.request; urllib.request.urlopen('http://127.0.0.1:${ORTHO_API_PORT}/api/health', timeout=1)" >/dev/null 2>&1; then
      ready=1
      break
    fi
  fi
  sleep 0.25
done
if [[ "$ready" != "1" ]]; then
  echo "Le contrôleur n'a pas répondu sur le port ${ORTHO_API_PORT}." >&2
  tail -n 40 logs/live/server.log >&2 || true
  kill -TERM "$SERVER_PID" 2>/dev/null || true
  exit 1
fi

ROSB_PID=""
BRIDGE_PID=""
if [[ "$NO_ROS" != "1" && "${ORTHO_ROS_BRIDGE:-1}" != "0" ]]; then
  if ( set +u; source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash" >/dev/null 2>&1 || true; python3 -c 'import rclpy' >/dev/null 2>&1 ); then
    (
      set +u
      ros_sourced
      set -u
      export ORTHO_ROS_BRIDGE_API
      export ORTHO_ROS_IMAGE_FPS="${ORTHO_ROS_IMAGE_FPS:-2}"
      exec python3 -u -m orthoalign_live.ros_bridge
    ) >logs/live/ros_bridge.log 2>&1 9>&- &
    BRIDGE_PID=$!
    echo "$BRIDGE_PID" > logs/run/ros_bridge.pid
    sleep 1
    if kill -0 "$BRIDGE_PID" 2>/dev/null; then
      echo "Pont ROS 2 lancé (PID $BRIDGE_PID, lecture seule)."
    else
      echo "Le pont ROS 2 s'est arrêté. Journal : logs/live/ros_bridge.log" >&2
      tail -n 8 logs/live/ros_bridge.log >&2 || true
      BRIDGE_PID=""
      rm -f logs/run/ros_bridge.pid
    fi
  else
    echo "rclpy indisponible : pont ROS 2 non lancé."
  fi
fi

if [[ "$NO_ROS" != "1" && "${ORTHO_START_ROSBRIDGE:-1}" != "0" ]]; then
  if ( set +u; source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash" >/dev/null 2>&1 || true; ros2 pkg prefix rosbridge_server >/dev/null 2>&1 ); then
    (
      set +u
      ros_sourced
      set -u
      # Nouvelle session pour pouvoir arrêter aussi les processus enfants
      # (rosbridge_websocket et rosapi_node) depuis STOP_SYSTEM.sh.
      exec setsid ros2 launch rosbridge_server rosbridge_websocket_launch.xml port:="${ORTHO_ROSBRIDGE_PORT:-9090}"
    ) >logs/live/rosbridge.log 2>&1 9>&- &
    ROSB_PID=$!
    echo "$ROSB_PID" > logs/run/rosbridge.pid
    echo "rosbridge lancé sur le port ${ORTHO_ROSBRIDGE_PORT:-9090} (PID $ROSB_PID)."
  else
    echo "rosbridge_server indisponible : le Digital Twin utilisera le WebSocket direct ou SSE."
  fi
fi

cleanup() {
  local code=$?
  trap - EXIT INT TERM
  if kill -0 "$SERVER_PID" 2>/dev/null; then
    if command -v curl >/dev/null 2>&1; then
      curl -fsS --max-time 2 -X POST "http://127.0.0.1:${ORTHO_API_PORT}/api/action/stop" >/dev/null 2>&1 || true
    fi
    sleep 1
    kill -TERM "$SERVER_PID" 2>/dev/null || true
    for _wait in $(seq 1 20); do
      kill -0 "$SERVER_PID" 2>/dev/null || break
      sleep 0.25
    done
    kill -KILL "$SERVER_PID" 2>/dev/null || true
  fi
  for pid in "$BRIDGE_PID" "$ROSB_PID"; do
    [[ -n "$pid" ]] || continue
    pgid="$(ps -o pgid= -p "$pid" 2>/dev/null | tr -d ' ' || true)"
    if [[ -n "$pgid" && "$pgid" == "$pid" ]]; then
      kill -TERM -- "-$pgid" 2>/dev/null || true
    else
      kill -TERM "$pid" 2>/dev/null || true
    fi
  done
  wait 2>/dev/null || true
  rm -f logs/run/server.pid logs/run/ros_bridge.pid logs/run/rosbridge.pid
  exit "$code"
}
trap cleanup EXIT INT TERM

LAN_IP="$(hostname -I 2>/dev/null | awk '{print $1}')"
echo
echo "======================================================================"
echo " OrthoAlign live · source=$([[ "$SYNTHETIC" == "1" ]] && echo SYNTHETIC_TEST || echo OA6-P09)"
echo "======================================================================"
echo "Contrôleur API : http://${ORTHO_API_HOST}:${ORTHO_API_PORT}/api/status"
echo "Télémétrie WS  : ws://${ORTHO_WS_HOST}:${ORTHO_WS_PORT}/ws"
echo "Télémétrie SSE : http://${ORTHO_API_HOST}:${ORTHO_API_PORT}/telemetry/stream"
echo "Images 960x540 : http://${ORTHO_API_HOST}:${ORTHO_API_PORT}/p09/live/0"
echo "STOP           : curl -X POST http://127.0.0.1:${ORTHO_API_PORT}/api/action/stop"
if [[ -n "$LAN_IP" && "$ORTHO_API_HOST" != "127.0.0.1" && "$ORTHO_API_HOST" != "localhost" ]]; then
  echo "Depuis le Digital Twin (LAN) : VITE_P09_SERVER=http://${LAN_IP}:${ORTHO_API_PORT}"
  echo "                               VITE_TELEMETRY_WS=ws://${LAN_IP}:${ORTHO_WS_PORT}/ws"
  echo "                               VITE_ROSBRIDGE_URL=ws://${LAN_IP}:${ORTHO_ROSBRIDGE_PORT:-9090}"
else
  echo "Écoute locale seulement : utiliser un tunnel SSH ou définir ORTHO_API_HOST=0.0.0.0"
  echo "sur un réseau de laboratoire de confiance, puis adapter VITE_P09_SERVER."
fi
echo "Moteur SEG     : $(grep -m1 '^Moteur SEG' logs/live/gpu-check.log 2>/dev/null || echo 'voir logs/live/server.log')"
echo "Journal        : logs/live/server.log"
echo "Garder ce terminal ouvert. Ctrl-C arrête proprement le contrôleur (STOP puis terminaison)."
echo "STOP logiciel ne garantit pas l'absence de couple : utiliser l'arrêt d'urgence matériel."
echo "======================================================================"

if [[ "$OPEN_LOCAL" == "1" && -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" && -n "${ORTHO_TWIN_URL:-}" ]]; then
  if command -v xdg-open >/dev/null 2>&1; then
    xdg-open "$ORTHO_TWIN_URL" >/dev/null 2>&1 &
  fi
fi

if [[ -t 1 ]] && command -v tail >/dev/null 2>&1; then
  tail --pid="$SERVER_PID" -n 0 -f logs/live/server.log &
  TAIL_PID=$!
  wait "$SERVER_PID"
  kill "$TAIL_PID" 2>/dev/null || true
else
  wait "$SERVER_PID"
fi
