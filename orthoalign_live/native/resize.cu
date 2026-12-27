// Redimensionnement linéaire CUDA avec tampons persistants.
// Évite cudaMalloc/cudaFree à chaque appel (la caméra et les masques sont
// redimensionnés en continu). Compilé localement par tools/build_cuda_resize.sh ;
// le binaire n'est jamais versionné.
#include <cuda_runtime.h>
#include <mutex>

namespace {
std::mutex g_mutex;
unsigned char *g_source = nullptr;
unsigned char *g_dest = nullptr;
size_t g_source_bytes = 0;
size_t g_dest_bytes = 0;

__global__ void linear(const unsigned char *src, int w, int h,
                       unsigned char *dst, int W, int H) {
  int x = blockIdx.x * blockDim.x + threadIdx.x;
  int y = blockIdx.y * blockDim.y + threadIdx.y;
  if (x >= W || y >= H) return;
  float u = fmaxf(0.0f, (x + 0.5f) * w / W - 0.5f);
  float v = fmaxf(0.0f, (y + 0.5f) * h / H - 0.5f);
  int i = min(int(u), w - 1), j = min(int(v), h - 1);
  int k = min(i + 1, w - 1), l = min(j + 1, h - 1);
  float a = u - i, b = v - j;
  for (int c = 0; c < 3; c++) {
    float f = src[(j * w + i) * 3 + c] * (1 - a) + src[(j * w + k) * 3 + c] * a;
    float g = src[(l * w + i) * 3 + c] * (1 - a) + src[(l * w + k) * 3 + c] * a;
    dst[(y * W + x) * 3 + c] = __float2uint_rn(f * (1 - b) + g * b);
  }
}
}

extern "C" int oa_resize(void *in, int w, int h, void *out, int W, int H) {
  if (w <= 0 || h <= 0 || W <= 0 || H <= 0) return 1;
  std::lock_guard<std::mutex> lock(g_mutex);
  const size_t source_bytes = size_t(w) * h * 3;
  const size_t dest_bytes = size_t(W) * H * 3;
  if (source_bytes > g_source_bytes) {
    if (g_source != nullptr) cudaFree(g_source);
    g_source = nullptr;
    g_source_bytes = 0;
    if (cudaMalloc(&g_source, source_bytes) != cudaSuccess) return 2;
    g_source_bytes = source_bytes;
  }
  if (dest_bytes > g_dest_bytes) {
    if (g_dest != nullptr) cudaFree(g_dest);
    g_dest = nullptr;
    g_dest_bytes = 0;
    if (cudaMalloc(&g_dest, dest_bytes) != cudaSuccess) return 3;
    g_dest_bytes = dest_bytes;
  }
  if (cudaMemcpy(g_source, in, source_bytes, cudaMemcpyHostToDevice) != cudaSuccess) return 4;
  dim3 threads(16, 16);
  dim3 blocks((W + threads.x - 1) / threads.x, (H + threads.y - 1) / threads.y);
  linear<<<blocks, threads>>>(g_source, w, h, g_dest, W, H);
  cudaError_t error = cudaGetLastError();
  if (error != cudaSuccess) return 5;
  error = cudaMemcpy(out, g_dest, dest_bytes, cudaMemcpyDeviceToHost);
  return error == cudaSuccess ? 0 : 6;
}
