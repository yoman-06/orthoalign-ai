#!/usr/bin/env bash
# Compile le firmware reel sur le PC, avec des en-tetes Arduino simules, et
# rejoue des commandes serie. Aucun ESP32 requis.
#
#   tools/firmware_sim/run.sh [dossier_src_du_firmware]
#
# Le firmware vit dans le projet PlatformIO (cote Windows), pas dans ce repo :
#   C:\Users\sa3d\Documents\PlatformIO\Projects\hexap\src
set -euo pipefail
cd "$(dirname "$0")/../.."

src="${1:-/mnt/c/Users/sa3d/Documents/PlatformIO/Projects/hexap/src}"
if [ ! -f "$src/main.cpp" ]; then
    echo "main.cpp introuvable dans : $src" >&2
    echo "passe le dossier en argument : tools/firmware_sim/run.sh /chemin/vers/src" >&2
    exit 1
fi

out="${TMPDIR:-/tmp}/orthoalign_fw_test"
g++ -std=c++17 -O1 -Wall -Wextra \
    -I tools/firmware_sim -I "$src" \
    "$src/main.cpp" tools/firmware_sim/test_firmware.cpp \
    -o "$out"
"$out"
