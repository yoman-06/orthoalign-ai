#include <cuda_runtime.h>
__global__ void linear(const unsigned char *src,int w,int h,unsigned char *dst,int W,int H){
 int x=blockIdx.x*blockDim.x+threadIdx.x,y=blockIdx.y*blockDim.y+threadIdx.y;
 if(x>=W||y>=H)return;
 float u=fmaxf(0,(x+.5f)*w/W-.5f),v=fmaxf(0,(y+.5f)*h/H-.5f);
 int i=min(int(u),w-1),j=min(int(v),h-1),k=min(i+1,w-1),l=min(j+1,h-1);
 float a=u-i,b=v-j;
 for(int c=0;c<3;c++){
 float f=src[(j*w+i)*3+c]*(1-a)+src[(j*w+k)*3+c]*a;
 float g=src[(l*w+i)*3+c]*(1-a)+src[(l*w+k)*3+c]*a;
 dst[(y*W+x)*3+c]=__float2uint_rn(f*(1-b)+g*b);
 }}
extern "C" int oa_resize(void* in,int w,int h,void* out,int W,int H){
 unsigned char *p=nullptr,*q=nullptr;
 if(cudaMalloc(&p,w*h*3)!=cudaSuccess)return 1;
 if(cudaMalloc(&q,W*H*3)!=cudaSuccess){cudaFree(p);return 2;}
 int err=cudaMemcpy(p,in,w*h*3,cudaMemcpyHostToDevice);
 if(!err){linear<<<dim3((W+15)/16,(H+15)/16),dim3(16,16)>>>(p,w,h,q,W,H);
 err=cudaMemcpy(out,q,W*H*3,cudaMemcpyDeviceToHost);}
 cudaFree(p);cudaFree(q);return err;
}
