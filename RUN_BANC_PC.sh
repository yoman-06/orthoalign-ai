#!/usr/bin/env bash
# ORTHOALIGN AI — lancement deux machines depuis le PC.
#
#   PC (WSL/Ubuntu) : ce script, avec le Digital Twin et le navigateur Windows
#   NVIDIA Jetson    : contrôleur OA6-P09 + pont ROS 2 + rosbridge, via SSH
#
# Le script démarre le backend sur la Jetson, attend l'API, puis lance le Twin
# sur le PC. Il N'ARME JAMAIS le banc et ne commande aucun mouvement : l'opérateur
# coche la confirmation et actionne Armer/Fracture/Valider dans le Digital Twin.
#
# Usage :
#   ./RUN_BANC_PC.sh [--synthetic] [--no-open] [--keep-remote] [--yes] [--dry-run]
#
# Variables utiles (environnement ou .env.local du Twin) :
#   ORTHO_JETSON_SSH=utilisateur@jetson      cible SSH (ou prompt)
#   ORTHO_REMOTE_BACKEND=/home/user/OA/backend  chemin absolu distant (défaut ~/OA/backend)
#   ORTHO_REMOTE_WAIT=600                    attente maximale du backend, secondes
#   ORTHO_TWIN_DIR=...                       dossier du Digital Twin
#   ORTHO_JETSON_API_PORT / WS_PORT / ROSBRIDGE_PORT
#
# CTRL-C arrête le Twin local, son tunnel SSH et, si ce script l'a démarré,
# le contrôleur Jetson (sauf --keep-remote). Un backend déjà présent n'est
# pas arrêté.
set -uo pipefail

BACKEND_ROOT="$(cd -- "$(dirname -- "$0")" && pwd)"
SYNTHETIC=0
NO_OPEN=0
KEEP_REMOTE=0
ASSUME_YES=0
DRY_RUN=0

usage() { sed -n '2,30p' "$0"; }

for arg in "$@"; do
  case "$arg" in
    --synthetic) SYNTHETIC=1 ;;
    --no-open) NO_OPEN=1 ;;
    --keep-remote) KEEP_REMOTE=1 ;;
    --yes) ASSUME_YES=1 ;;
    --dry-run) DRY_RUN=1 ;;
    -h|--help) usage; exit 0 ;;
    *) echo "Option inconnue : $arg" >&2; exit 2 ;;
  esac
done

find_twin() {
  local candidate
  for candidate in \
    "${ORTHO_TWIN_DIR:-}" \
    "${HOME}/OA/twin/traumatologie-digital-twin-main" \
    "${BACKEND_ROOT}/../twin/traumatologie-digital-twin-main" \
    "${BACKEND_ROOT}/digitaltwin/traumatologie-digital-twin-main" \
    "${HOME}/traumatologie-digitaltwin/traumatologie-digital-twin-main" \
    "${BACKEND_ROOT}/../traumatologie-digitaltwin/traumatologie-digital-twin-main"; do
    if [[ -n "$candidate" && -f "$candidate/START_DGX.sh" ]]; then
      printf '%s\n' "$candidate"
      return 0
    fi
  done
  return 1
}

TWIN_DIR="$(find_twin || true)"
if [[ -z "$TWIN_DIR" ]]; then
  echo "Digital Twin introuvable. Définir ORTHO_TWIN_DIR vers le dossier contenant START_DGX.sh." >&2
  exit 1
fi

# shellcheck disable=SC1091
source "${BACKEND_ROOT}/tools/env_defaults.sh"
load_env_defaults "${TWIN_DIR}/.env.local" "${TWIN_DIR}/.env" "${BACKEND_ROOT}/.env"

SSH_TARGET="${ORTHO_JETSON_SSH:-}"
API_PORT="${ORTHO_JETSON_API_PORT:-5000}"
WS_PORT="${ORTHO_JETSON_WS_PORT:-8765}"
ROS_PORT="${ORTHO_JETSON_ROSBRIDGE_PORT:-9090}"
REMOTE_WAIT="${ORTHO_REMOTE_WAIT:-600}"
TWIN_HOST="${ORTHO_TWIN_HOST:-127.0.0.1}"
REMOTE_BACKEND="${ORTHO_REMOTE_BACKEND:-}"

if [[ -z "$SSH_TARGET" ]]; then
  if [[ -t 0 ]]; then
    read -r -p "Cible SSH de la Jetson (utilisateur@hôte ou alias) : " SSH_TARGET
  fi
  if [[ -z "$SSH_TARGET" ]]; then
    echo "ORTHO_JETSON_SSH absent. Exemple : export ORTHO_JETSON_SSH=myi@192.168.1.42" >&2
    exit 2
  fi
fi
if [[ -n "$REMOTE_BACKEND" && "$REMOTE_BACKEND" != /* ]]; then
  echo "ORTHO_REMOTE_BACKEND doit être un chemin absolu distant (défaut ~/OA/backend)." >&2
  exit 2
fi
if ! command -v ssh >/dev/null 2>&1; then
  echo "Client ssh absent." >&2
  exit 2
fi

if [[ "$SYNTHETIC" == "1" ]]; then
  echo "MODE SYNTHÉTIQUE : le backend Jetson démarre sans matériel, télémesure de test."
else
  echo "MODE BANC RÉEL : le backend Jetson ouvrira caméras et CH340. Aucun mouvement ne sera commandé."
  if [[ "$ASSUME_YES" != "1" && "$DRY_RUN" != "1" ]]; then
    if [[ ! -t 0 ]]; then
      echo "Mode réel non interactif : utiliser --yes après vérification du banc." >&2
      exit 2
    fi
    read -r -p "Banc dégagé, arrêt matériel vérifié, S7 à 180°. Taper OUI pour continuer : " answer
    [[ "$answer" == "OUI" ]] || { echo "Annulé."; exit 1; }
  fi
fi

REMOTE_PORT_ENV="ORTHO_API_PORT=${API_PORT} ORTHO_WS_PORT=${WS_PORT} ORTHO_ROSBRIDGE_PORT=${ROS_PORT} ORTHO_REMOTE_WAIT=${REMOTE_WAIT}"
if [[ -n "$REMOTE_BACKEND" ]]; then
  REMOTE_PORT_ENV="${REMOTE_PORT_ENV} ORTHO_REMOTE_BACKEND=$(printf '%q' "$REMOTE_BACKEND")"
fi
REMOTE_ARGS=("--no-open")
if [[ "$SYNTHETIC" == "1" ]]; then
  REMOTE_ARGS=("--synthetic" "--no-open")
fi
REMOTE_ARGS_TEXT="${REMOTE_ARGS[*]}"

if [[ "$DRY_RUN" == "1" ]]; then
  echo "SSH       : ${SSH_TARGET}"
  echo "Jetson    : ${REMOTE_BACKEND:-~/OA/backend} (via SSH)"
  echo "Twin      : ${TWIN_DIR}"
  echo "Ports     : API ${API_PORT}, WS ${WS_PORT}, rosbridge ${ROS_PORT}"
  echo "Commande  : bash START_JETSON.sh ${REMOTE_ARGS_TEXT} (nohup, log logs/live/pc_launch.log)"
  echo "Twin PC   : ORTHO_TRANSPORT=ssh ORTHO_JETSON_SSH=${SSH_TARGET} ./START_DGX.sh"
  exit 0
fi

mkdir -p "${BACKEND_ROOT}/logs/run" "${BACKEND_ROOT}/logs/pc"
exec 6>"${BACKEND_ROOT}/logs/run/run_banc_pc.lock"
if ! flock -n 6; then
  echo "Un lancement RUN_BANC_PC.sh est déjà en cours sur ce PC." >&2
  exit 1
fi

STARTED_REMOTE=0
START_LOG="$(mktemp /tmp/orthoalign-jetson-start.XXXXXX)"
REMOTE_STOP_ENV="${REMOTE_PORT_ENV}"

remote_stop() {
  ssh "$SSH_TARGET" "${REMOTE_STOP_ENV} bash -s" <<'REMOTE_STOP'
set -uo pipefail
cd "${ORTHO_REMOTE_BACKEND:-$HOME/OA/backend}" || exit 1
bash STOP_SYSTEM.sh
REMOTE_STOP
}

cleanup() {
  local code=$?
  trap - EXIT INT TERM
  if [[ "$STARTED_REMOTE" == "1" && "$KEEP_REMOTE" != "1" ]]; then
    echo
    echo "Arrêt du contrôleur Jetson démarré par ce script…"
    remote_stop || echo "Arrêt distant à vérifier manuellement (ssh ${SSH_TARGET})." >&2
  elif [[ "$STARTED_REMOTE" == "1" && "$KEEP_REMOTE" == "1" ]]; then
    echo
    echo "Backend Jetson laissé actif (--keep-remote). Arrêt manuel :"
    echo "  ssh ${SSH_TARGET} 'cd ~/OA/backend && bash STOP_SYSTEM.sh'"
  fi
  rm -f "$START_LOG"
  exit "$code"
}
trap cleanup EXIT INT TERM

echo "== Jetson : démarrage du contrôleur et de ROS 2 =="
echo "SSH ${SSH_TARGET} · backend ${REMOTE_BACKEND:-~/OA/backend} · attente ${REMOTE_WAIT}s"
set +e
ssh "$SSH_TARGET" "${REMOTE_PORT_ENV} bash -s -- ${REMOTE_ARGS_TEXT}" <<'REMOTE' 2>&1 | tee "$START_LOG"
set -uo pipefail
cd "${ORTHO_REMOTE_BACKEND:-$HOME/OA/backend}" || { echo "REMOTE_ERROR_NO_REPO"; exit 1; }
curl_health() { curl -fsS --max-time 2 "http://127.0.0.1:${ORTHO_API_PORT}/api/health" 2>/dev/null; }
health="$(curl_health || true)"
if [[ -n "$health" ]]; then
  syn="$(printf '%s' "$health" | python3 -c 'import json,sys; d=json.load(sys.stdin); print("true" if d.get("synthetic") else "false")' 2>/dev/null || echo unknown)"
  echo "REMOTE_ALREADY synthetic=${syn}"
  exit 0
fi

set +u
if [[ -f .venv/bin/activate ]]; then . .venv/bin/activate; fi
if [[ -f /opt/ros/jazzy/setup.bash ]]; then . /opt/ros/jazzy/setup.bash; fi
if [[ -f install/setup.bash ]]; then . install/setup.bash; fi
if [[ -f orthoalign_p09/ros2_ws/install/setup.bash ]]; then . orthoalign_p09/ros2_ws/install/setup.bash; fi
set -u
export ORTHO_API_HOST=127.0.0.1 ORTHO_WS_HOST=127.0.0.1
mkdir -p logs/live logs/run
nohup bash START_JETSON.sh "$@" > logs/live/pc_launch.log 2>&1 < /dev/null &
launcher=$!
echo "$launcher" > logs/run/pc_launch.pid
echo "REMOTE_LAUNCHED pid=${launcher}"
deadline=$((SECONDS + ${ORTHO_REMOTE_WAIT:-600}))
while [[ "$SECONDS" -lt "$deadline" ]]; do
  if curl_health >/dev/null; then
    echo "REMOTE_READY"
    exit 0
  fi
  if ! kill -0 "$launcher" 2>/dev/null; then
    echo "REMOTE_FAILED"
    tail -n 80 logs/live/pc_launch.log
    exit 1
  fi
  sleep 2
done
echo "REMOTE_TIMEOUT"
tail -n 80 logs/live/pc_launch.log
exit 1
REMOTE
rc=${PIPESTATUS[0]}
set -e

# Le marqueur est écrit avant l'attente ; il permet de savoir si le backend
# doit être arrêté même sur un échec ultérieur.
if grep -q '^REMOTE_LAUNCHED' "$START_LOG"; then
  STARTED_REMOTE=1
fi
if grep -q '^REMOTE_ALREADY' "$START_LOG"; then
  STARTED_REMOTE=0
  remote_syn="$(grep -m1 '^REMOTE_ALREADY' "$START_LOG" | sed -n 's/.*synthetic=\([^[:space:]]*\).*/\1/p')"
  if [[ "$SYNTHETIC" == "1" && "$remote_syn" != "true" ]]; then
    echo "Un backend réel tourne déjà sur la Jetson ; arrêter ou relancer en mode réel." >&2
    exit 1
  fi
  if [[ "$SYNTHETIC" != "1" && "$remote_syn" != "false" ]]; then
    echo "Un backend synthétique tourne déjà sur la Jetson ; utiliser --synthetic ou l'arrêter." >&2
    exit 1
  fi
  echo "Backend Jetson déjà actif (synthetic=${remote_syn}) : réutilisé, il ne sera pas arrêté."
fi
if [[ "$rc" -ne 0 ]]; then
  echo "Démarrage Jetson en échec (code ${rc}). Journal distant :" >&2
  echo "  ssh ${SSH_TARGET} 'tail -n 80 ~/OA/backend/logs/live/pc_launch.log'" >&2
  exit 1
fi
if ! grep -q '^REMOTE_READY' "$START_LOG"; then
  echo "Le backend Jetson n'a pas confirmé REMOTE_READY." >&2
  exit 1
fi
echo "Backend Jetson prêt (API ${API_PORT}, ROS 2 ${ROS_PORT})."

# Le Twin conserve son tunnel SSH propre (START_DGX.sh en mode ssh). Il ouvre
# le navigateur Windows sauf --no-open.
export ORTHO_TRANSPORT=ssh
export ORTHO_JETSON_SSH="$SSH_TARGET"
export ORTHO_JETSON_API_PORT="$API_PORT"
export ORTHO_JETSON_WS_PORT="$WS_PORT"
export ORTHO_JETSON_ROSBRIDGE_PORT="$ROS_PORT"
export ORTHO_TWIN_HOST="$TWIN_HOST"
# La demande est explicite : ROS 2 sur la Jetson, Twin sur le PC. On force la
# voie ROS 2 (le WebSocket/SSE reste repli automatique si rosbridge tombe).
export VITE_USE_ROSBRIDGE=1
TWIN_ARGS=()
if [[ "$NO_OPEN" == "1" ]]; then TWIN_ARGS+=("--no-open"); fi

echo "== PC : démarrage du Digital Twin original =="
cd "$TWIN_DIR" || exit 1
./START_DGX.sh "${TWIN_ARGS[@]}"
