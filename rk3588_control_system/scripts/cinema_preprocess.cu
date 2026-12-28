#include <cuda_runtime.h>
#include <math.h>

using B=unsigned char;
constexpr int W=320,H=180,N=W*H,T=1920*1080*3;
__device__ inline int clip(int j,int n) { return min(max(j,0),n-1); }
template<int width,int height,bool vertical>
__global__ void shrink(const B* input,B* output){
    int k=blockIdx.x*blockDim.x+threadIdx.x;
    if(k>=width*height*3)return;
    const int j=vertical ? k/(3*width) : (k/3)%width;
    constexpr int n=vertical?height:width;
    int step=vertical ? 3*width:3;
    // Horizontal traversal must use the source row stride (six output widths).
    int start=k+(5*j-3)*step+(vertical?0:(k/(width*3))*(width*15));
    int d=(j==0 || j==n-1)?63:72;
    int sum=1<<21;
    #pragma unroll
    for(int i=0;i<12;i++){
        if((j==0 && i<3) || (j==n-1 && i>8)) continue;
        int q=2*min(i,11-i)+1;
        int coeff=(q*(1<<22)+d/2)/d;
        sum+=coeff*input[start+i*step];
    }
    output[k]=(B)min(sum>>22,255);
}
template<bool vert>
__global__ void smooth(const B* in,B* out) {
    int i=blockIdx.x*blockDim.x+threadIdx.x;
    if(i>=N*3)return;
    int j=vert?i/(W*3):i/3%W;
    int n=vert?H:W, stride=vert?W*3:3;
    unsigned int sum=1u<<23;
    #pragma unroll
    for(int t=-2;t<=2;t++)
        sum+=(abs(t)==2?1677722u:4473924u)*in[i+(clip(j+t,n)-j)*stride];
    out[i]=sum>>24;
}
__global__ void luminance(const B* in,float* gray) {
    int i=blockIdx.x*blockDim.x+threadIdx.x;
    if(i<N)gray[i]=((in[i*3]*.2126f+in[i*3+1]*.7152f)+in[i*3+2]*.0722f)/255.f;
}
__device__ float pix(const float* g,int x,int y){return g[clip(y,H)*W+clip(x,W)];}
__global__ void compose(const B* rgb,const float* g,const float* mask,float* out) {
    int i=blockIdx.x*blockDim.x+threadIdx.x;
    if(i>=N)return;
    int x=i%W,y=i/W;
    float lt=pix(g,x-1,y-1),ct=pix(g,x,y-1),rt=pix(g,x+1,y-1),lm=pix(g,x-1,y),
        rm=pix(g,x+1,y),lb=pix(g,x-1,y+1),cb=pix(g,x,y+1),rb=pix(g,x+1,y+1);
    float gx=((rt-lt)+2.f*(rm-lm))+(rb-lb);
    float gy=((lb-lt)+2.f*(cb-ct))+(rb-rt);
    float length=(float)sqrt(double(gx)*gx+double(gy)*gy);
    for(int t=0;t<3;t++)out[5*i+t]=rgb[3*i+t]/255.f;
    out[5*i+3]=fminf(1.f,length/sqrtf(32.f));
    out[5*i+4]=mask[i];
}
// HWC RGB8 1920x1080, Pillow-compatible bilinear 6:1 reduction, radius 2
// Gaussian approximation, and the U57 Sobel and observation channels.
// All device storage is owned by the worker's torch allocator. Launches
// use its current stream. No file-scope device pointers or per-call context.
extern "C" size_t manta_workspace_bytes() {
    return T + W*1080*3 + N*9 + 2*N*sizeof(float);
}

extern "C" int manta_prepare_1080(
    const B* source, size_t source_bytes, const float* target, size_t target_bytes,
    B* workspace, size_t workspace_bytes, float* dest, size_t dest_bytes,
    cudaStream_t stream) {
    if (!source || !target || !workspace || !dest ||
        source_bytes!=T || target_bytes!=N*sizeof(float) ||
        workspace_bytes!=manta_workspace_bytes() || dest_bytes!=N*5*sizeof(float))
        return int(cudaErrorInvalidValue);
    B* raw=workspace;
    B* tmp=raw+T;
    B* rgb=tmp+W*1080*3;
    B* a=rgb+N*3;
    B* b=a+N*3;
    float* gray=reinterpret_cast<float*>(b+N*3);
    float* mask=gray+N;
    cudaError_t err=cudaMemcpyAsync(raw,source,T,cudaMemcpyHostToDevice,stream);
    if(err==cudaSuccess)
        err=cudaMemcpyAsync(mask,target,target_bytes,cudaMemcpyHostToDevice,stream);
    if(err==cudaSuccess) {
        shrink<W,1080,false><<<(W*1080*3+255)/256,256,0,stream>>>(raw,tmp);
        shrink<W,H,true><<<(N*3+255)/256,256,0,stream>>>(tmp,rgb);
        const B* from=rgb;
        for(int pass=0;pass<6;pass++) {
            B* to=(pass%2==0)?a:b;
            if(pass<3)smooth<false><<<(N*3+255)/256,256,0,stream>>>(from,to);
            else smooth<true><<<(N*3+255)/256,256,0,stream>>>(from,to);
            from=to;
        }
        luminance<<<(N+255)/256,256,0,stream>>>(from,gray);
        compose<<<(N+255)/256,256,0,stream>>>(rgb,gray,mask,dest);
        err=cudaGetLastError();
    }
    // Source storage may be released immediately after this function returns.
    // Report failures before an observation can enter the policy queue.
    cudaError_t synced=cudaStreamSynchronize(stream);
    return int(err==cudaSuccess ? synced : err);
}

