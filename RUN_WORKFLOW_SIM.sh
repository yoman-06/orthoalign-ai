#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "$(readlink -f -- "$0")")"
set -a
source config/workflows.env
set +a
for channel in WF1 WF2 WF2_TWIN WF3 WF4; do
    source_name="ORTHO_WEBHOOK_$channel"
    export "ORTHO_TEST_WEBHOOK_$channel=${!source_name}"
done
export ORTHO_CALLBACK_PORT=18000
export ORTHO_SESSION_STORE="$PWD/logs/workflow-sim/sessions"
exec .venv/bin/python -u -m orthoalign_live.server --synthetic --port 15000 --ws-port 18765
