#!/usr/bin/env bash
# Reconstruit les binaires natifs du pipeline (a relancer apres une copie neuve).
#   ./setup_native.sh
# Ne necessite pas sudo : GLFW est extrait dans ~/.local/glfw.
set -euo pipefail
cd "$(dirname "$0")"

GLFW_DIR="$HOME/.local/glfw"
GLFW_LIB="$GLFW_DIR/usr/lib/x86_64-linux-gnu"

# 1. Rasteriseur C++ (le gros gain : M3 passe de >300 s a ~68 s)
mkdir -p build
g++ -std=c++17 -fPIC -shared -O3 geometry/raster.cpp -o build/raster.so
echo "build/raster.so OK"

# 2. GLFW sans sudo (requis par le M3T du DLR)
if [ ! -f "$GLFW_DIR/usr/include/GLFW/glfw3.h" ]; then
    tmp="$(mktemp -d)"
    ( cd "$tmp" && apt-get download libglfw3-dev libglfw3 >/dev/null 2>&1 )
    mkdir -p "$GLFW_DIR"
    for deb in "$tmp"/*.deb; do dpkg-deb -x "$deb" "$GLFW_DIR"; done
    rm -rf "$tmp"
    echo "GLFW extrait dans $GLFW_DIR"
fi

# 3. M3T (DLR) -> build/refine
make -C vendor/m3t-kit OBJDIR="$(pwd)/build/native" \
    INCS="-I/usr/include/eigen3 -I/usr/include/opencv4 -I$GLFW_DIR/usr/include" \
    LIBS="-L$GLFW_LIB -lglfw -lGLEW -lGL -lOpenGL -lopencv_highgui -lopencv_calib3d -lopencv_imgcodecs -lopencv_imgproc -lopencv_core"
cp build/native/replay build/refine
echo "build/refine OK"
