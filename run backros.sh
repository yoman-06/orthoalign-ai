#!/usr/bin/env bash
# Start the OA6 backend, read-only ROS 2 bridge, and rosbridge on the Jetson.
# This script does not arm the bench or command any physical movement.
set -euo pipefail
cd -- "$(dirname -- "$(readlink -f -- "$0")")"

if [[ "${EUID:-$(id -u)}" -eq 0 ]]; then
  echo 'Run this as the normal Jetson user, not with sudo.' >&2
  exit 1
fi

exec ./START_JETSON.sh "$@"
