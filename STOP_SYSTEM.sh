#!/usr/bin/env bash
# ORTHOALIGN AI — arrêt logiciel du contrôleur et des processus du projet.
# Envoie STOP au firmware si le port est ouvert, puis arrête le serveur et ses
# relais. Un STOP logiciel ne garantit pas la suppression du couple : utiliser
# l'arrêt d'urgence matériel en cas de danger, puis inspecter le banc.
set -uo pipefail
cd -- "$(dirname -- "$0")" || exit 1
# shellcheck disable=SC1091
source tools/env_defaults.sh
load_env_defaults .env config/banc.env
HOST="${ORTHO_API_HOST:-127.0.0.1}"
PORT="${ORTHO_API_PORT:-5000}"
REQUEST_HOST="$HOST"
if [[ "$REQUEST_HOST" == "0.0.0.0" || "$REQUEST_HOST" == "::" ]]; then REQUEST_HOST="127.0.0.1"; fi
API="http://${REQUEST_HOST}:${PORT}"

if [[ "${EUID:-$(id -u)}" -eq 0 ]]; then
  echo "Ne pas lancer ce script avec sudo/root." >&2
  exit 1
fi

echo "== Arrêt du contrôleur OrthoAlign =="
if command -v curl >/dev/null 2>&1; then
  if curl -fsS --max-time 2 -X POST "${API}/api/action/stop" >/dev/null 2>&1; then
    echo "STOP logiciel envoyé au contrôleur (${API})."
  else
    echo "Contrôleur non joignable sur ${API} (déjà arrêté ou port différent)."
  fi
else
  echo "curl absent : envoi STOP via Python."
  python3 - "$API" <<'PY' || true
import sys, urllib.request
try:
    request = urllib.request.Request(sys.argv[1] + "/api/action/stop", data=b"{}", method="POST")
    with urllib.request.urlopen(request, timeout=2) as response:
        print("STOP logiciel envoyé", response.status)
except Exception as exc:
    print("Contrôleur non joignable :", exc)
PY
fi

stopped_any=0
descendants_of() {
  local parent="$1" child
  for child in $(pgrep -P "$parent" 2>/dev/null || true); do
    descendants_of "$child"
    echo "$child"
  done
}

stop_by_pidfile() {
  local file="$1" pattern="$2" label="$3"
  [[ -f "$file" ]] || return 0
  local pid
  pid="$(cat "$file" 2>/dev/null || true)"
  if [[ ! "$pid" =~ ^[0-9]+$ ]]; then rm -f "$file"; return 0; fi
  if ! kill -0 "$pid" 2>/dev/null; then rm -f "$file"; return 0; fi
  local args
  args="$(ps -p "$pid" -o args= 2>/dev/null || true)"
  if [[ "$args" != *"$pattern"* ]]; then
    echo "PID $pid ignoré (${label}) : commande inattendue."
    rm -f "$file"
    return 0
  fi
  echo "Arrêt ${label} (PID $pid)…"
  local pgid children
  pgid="$(ps -o pgid= -p "$pid" 2>/dev/null | tr -d ' ' || true)"
  children="$(descendants_of "$pid" || true)"
  if [[ "$label" == *rosbridge* && -n "$children" ]]; then
    # ros2 launch laisse deux enfants (websocket + rosapi) : les arrêter avant
    # que le parent ne termine, sinon ils sont réparentés à PID 1.
    for child in $children; do kill -TERM "$child" 2>/dev/null || true; done
  fi
  if [[ -n "$pgid" && "$pgid" == "$pid" ]]; then
    kill -TERM -- "-$pgid" 2>/dev/null || true
  else
    kill -TERM "$pid" 2>/dev/null || true
  fi
  for _attempt in $(seq 1 20); do
    kill -0 "$pid" 2>/dev/null || break
    sleep 0.25
  done
  if kill -0 "$pid" 2>/dev/null; then
    echo "  relance SIGKILL après 5 s"
    if [[ -n "$pgid" && "$pgid" == "$pid" ]]; then
      kill -KILL -- "-$pgid" 2>/dev/null || true
    else
      kill -KILL "$pid" 2>/dev/null || true
    fi
  fi
  # Filet de sécurité pour les enfants déjà reparentés.
  if [[ "$label" == *rosbridge* && -n "$children" ]]; then
    for child in $children; do kill -KILL "$child" 2>/dev/null || true; done
  fi
  stopped_any=1
  rm -f "$file"
}

stop_by_pidfile logs/run/ros_bridge.pid orthoalign_live.ros_bridge "pont ROS 2"
stop_by_pidfile logs/run/rosbridge.pid rosbridge "rosbridge"
stop_by_pidfile logs/run/server.pid orthoalign_live.server "contrôleur live"

if [[ "$stopped_any" == "0" ]]; then
  echo "Aucun processus OrthoAlign identifié par logs/run/*.pid."
  echo "Si un serveur a été lancé manuellement, l'arrêter dans son terminal (Ctrl-C)."
fi

echo
echo "STOP logiciel envoyé. Le couple peut subsister : couper l'alimentation des"
echo "servos et utiliser l'arrêt d'urgence matériel avant toute inspection."
echo "Vérifier logs/live/server.log et l'état du banc avant de relancer."
exit 0
