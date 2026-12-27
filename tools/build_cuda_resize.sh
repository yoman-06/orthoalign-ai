#!/usr/bin/env bash
# Compile localement le redimensionnement GPU (Jetson Orin, SM 8.7).
# Le binaire reste dans orthoalign_live/native/ et n'est pas versionné.
set -euo pipefail
cd -- "$(dirname -- "$0")/.."
export PATH=/usr/local/cuda/bin:$PATH
mkdir -p orthoalign_live/native logs
out=orthoalign_live/native/resize.so
tmp=orthoalign_live/native/resize.so.tmp
if [[ "${OA_CPU:-0}" == "1" || "${ORTHO_DISABLE_CUDA:-0}" == "1" ]]; then
  echo "Compilation GPU ignorée (OA_CPU/ORTHO_DISABLE_CUDA)."
  exit 0
fi
if command -v pkg-config >/dev/null && pkg-config --exists opencv4 \
   && pkg-config --libs opencv4 2>/dev/null | grep -q opencv_cudawarping; then
  if g++ -O3 -shared -fPIC orthoalign_live/native/resize.cpp -o "$tmp" \
       $(pkg-config --libs --cflags opencv4) -lopencv_cudawarping; then
    mv "$tmp" "$out"
    printf 'OpenCV CUDA C++\n' > orthoalign_live/native/resize.txt
    echo "Module de redimensionnement : OpenCV CUDA C++"
    exit 0
  fi
fi
if command -v nvcc >/dev/null; then
  if nvcc -arch=sm_87 -O3 -shared -Xcompiler=-fPIC \
       orthoalign_live/native/resize.cu -o "$tmp"; then
    mv "$tmp" "$out"
    printf 'CUDA natif\n' > orthoalign_live/native/resize.txt
    echo "Module de redimensionnement : noyau CUDA natif (SM 8.7)"
    exit 0
  fi
fi
rm -f "$tmp"
echo "Aucun redimensionnement GPU compilé : repli OpenCV CPU."
