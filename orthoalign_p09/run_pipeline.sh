#!/usr/bin/env bash
# Lance le pipeline de mesure avec les binaires natifs compilés localement.
# GLFW est extrait sans sudo dans ~/.local/glfw (voir setup_native.sh).
#   ./run_pipeline.sh --example demo
#   ./run_pipeline.sh --example demo --yolo
#   ./run_pipeline.sh --pair runs/<id>/pair.json
#   ./run_pipeline.sh --live --yolo
set -euo pipefail
cd "$(dirname "$0")"
export LD_LIBRARY_PATH="${HOME}/.local/glfw/usr/lib/x86_64-linux-gnu:${LD_LIBRARY_PATH:-}"
# numpy 1.26 isolé : le SciPy système 1.11 ne supporte pas NumPy 2.x.
if [ -d "$PWD/.pydeps" ]; then export PYTHONPATH="$PWD/.pydeps:${PYTHONPATH:-}"; fi
exec python3 -u start.py "$@"
