// CUDA-X check: 32 camera matrices x 8 homogeneous calibration points.
#include <cublas_v2.h>
#include <cuda_runtime.h>
#include <cstdio>
#include <cmath>
#include <algorithm>
#include <array>
#include <vector>
#include <stdexcept>
#define CU(x) do{cudaError_t s=(x);if(s!=cudaSuccess)throw std::runtime_error(cudaGetErrorString(s));}while(0)
#define BL(x) do{cublasStatus_t s=(x);if(s!=CUBLAS_STATUS_SUCCESS)throw std::runtime_error("cuBLAS error "+std::to_string(s));}while(0)
int main() try{
  constexpr int N=32, M=8;
  cudaDeviceProp p{}; CU(cudaSetDevice(0)); CU(cudaGetDeviceProperties(&p,0));
  std::vector<float> a(N*16), b(N*4*M), c(b.size());
  for(int i=0;i<N;i++){
    float x=std::cos(.03f*i),y=std::sin(.03f*i);
    std::array<float,16> camera={x,y,0,0,-y,x,0,0,0,0,1,0,-.15f*i,1.7f,-1.8f,1};
    std::copy(camera.begin(),camera.end(),a.begin()+i*16);
    for(int j=0;j<M;j++){int q=4*(i*M+j);b[q]=j&1?2:-2;b[q+1]=j&2?.9f:-.9f;b[q+2]=j&4?1:0;b[q+3]=1;}
  }
  float *A,*B,*C;CU(cudaMalloc(&A,4*a.size()));CU(cudaMalloc(&B,4*b.size()));CU(cudaMalloc(&C,4*c.size()));
  CU(cudaMemcpy(A,a.data(),4*a.size(),cudaMemcpyHostToDevice));CU(cudaMemcpy(B,b.data(),4*b.size(),cudaMemcpyHostToDevice));
  cublasHandle_t h;BL(cublasCreate(&h));float alpha=1,beta=0;
  BL(cublasSgemmStridedBatched(h,CUBLAS_OP_N,CUBLAS_OP_N,4,M,4,&alpha,A,4,16,B,4,4*M,&beta,C,4,4*M,N));
  CU(cudaDeviceSynchronize());CU(cudaMemcpy(c.data(),C,c.size()*4,cudaMemcpyDeviceToHost));
  double err=0;
  for(int i=0;i<N;i++)for(int j=0;j<M;j++)for(int k=0;k<4;k++){
    double v=0;for(int m=0;m<4;m++)v+=double(a[16*i+4*m+k])*b[(M*i+j)*4+m];
    const float actual=c[(M*i+j)*4+k];if(!std::isfinite(actual))return 2;err=std::max(err,std::abs(v-actual));
  }
  BL(cublasDestroy(h));CU(cudaFree(A));CU(cudaFree(B));CU(cudaFree(C));
  std::printf("GPU=%s; CUDA capability=%d.%d; cuBLAS matrices=%d; points=%d; max_abs_error=%.10g\n",p.name,p.major,p.minor,N,M,err);
  return err>1e-5;
}catch(const std::exception &e){std::fprintf(stderr,"%s\n",e.what());return 1;}
