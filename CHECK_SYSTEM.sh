#!/usr/bin/env bash
# ORTHOALIGN AI — diagnostic complet, AUCUN mouvement physique.
# Usage : ./CHECK_SYSTEM.sh [--fast] [--strict] [--json]
# --fast     : ne recharge pas le moteur SEG (plus rapide)
# --strict   : code retour non nul en cas de blocage matériel
# --json     : sortie JSON du diagnostic (sans préparation moteur)
set -uo pipefail
cd -- "$(dirname -- "$0")" || exit 1
# shellcheck disable=SC1091
source tools/env_defaults.sh
load_env_defaults .env config/banc.env
export ORTHO_API_HOST="${ORTHO_API_HOST:-127.0.0.1}"
export ORTHO_API_PORT="${ORTHO_API_PORT:-5000}"
export ORTHO_WS_PORT="${ORTHO_WS_PORT:-8765}"
export ORT_DISABLE_TELEMETRY=1
export OPENBLAS_NUM_THREADS=1
export OMP_NUM_THREADS=1
export MKL_NUM_THREADS=1

FAST=0
STRICT=0
JSON=0
for arg in "$@"; do
  case "$arg" in
    --fast) FAST=1 ;;
    --strict) STRICT=1 ;;
    --json) JSON=1 ;;
    -h|--help) sed -n '2,7p' "$0"; exit 0 ;;
    *) echo "Option inconnue : $arg" >&2; exit 2 ;;
  esac
done

if [[ "$JSON" == "1" ]]; then
  if [[ "$STRICT" == "1" ]]; then
    python3 -m orthoalign_live.preflight --json --strict
  else
    python3 -m orthoalign_live.preflight --json
  fi
  exit $?
fi

if [[ -f logs/run/server.pid ]] && kill -0 "$(cat logs/run/server.pid)" 2>/dev/null; then
  echo "Contrôleur actif (PID $(cat logs/run/server.pid)) : la préparation du moteur"
  echo "est ignorée pour ne pas charger une seconde instance du modèle SEG."
  FAST=1
fi

PREFLIGHT_ARGS=()
if [[ "$STRICT" == "1" ]]; then PREFLIGHT_ARGS+=(--strict); fi
python3 -m orthoalign_live.preflight "${PREFLIGHT_ARGS[@]}"
rc=$?

if [[ "$FAST" != "1" ]]; then
  echo
  echo "== Moteur d'inférence (préparation locale, sans caméra ni port série) =="
  echo "Le premier chargement TensorRT peut prendre plusieurs minutes."
  python3 -m orthoalign_live.check_gpu
  engine_rc=$?
  if [[ "$engine_rc" != "0" ]]; then
    echo "Le moteur d'inférence n'est pas prêt (code $engine_rc)."
    if [[ "$STRICT" == "1" || "$rc" == "0" ]]; then rc=1; fi
  fi
fi

echo
echo "Rappel : aucun mouvement n'a été commandé. Le port série n'a pas été ouvert."
echo "Pour lancer le banc : ./START_JETSON.sh (après avoir vérifié l'AU et la zone)."
exit "$rc"
