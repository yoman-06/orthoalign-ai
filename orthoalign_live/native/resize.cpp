#include <opencv2/core/cuda.hpp>
#include <opencv2/cudawarping.hpp>
extern "C" int oa_resize(void* in,int w,int h,void* out,int W,int H){
 try {cv::cuda::GpuMat src,dst;src.upload(cv::Mat(h,w,CV_8UC3,in));
 cv::cuda::resize(src,dst,cv::Size(W,H));cv::Mat result(H,W,CV_8UC3,out);dst.download(result);return 0;}
 catch(...){return 1;}
}
