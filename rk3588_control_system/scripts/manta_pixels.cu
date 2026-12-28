#ifndef __CUDACC_RTC__
#include <cuda_runtime.h>
#include <stdint.h>
#else
typedef unsigned char uint8_t;
typedef unsigned short uint16_t;
#endif
#include <cuda_fp16.h>

// The validated TensorRT engine uses RGB NCHW, batch 1. Input is already RGB.
template <typename T>
__global__ void planar(const uint8_t* rgb, T* dst) {
    constexpr int n = 640*640;
    int i = blockIdx.x*blockDim.x + threadIdx.x;
    if (i >= n) return;
    for (int c = 0; c < 3; ++c)
        dst[c*n + i] = rgb[3*i+c] * (1.f / 255.f);
}

// One 1280x720 BGR eye, selected by the pitched 2D transfer. The 2:1
// INTER_LINEAR sample is exactly a rounded 2x2 average on uint8 input.
template <typename T>
__global__ void eye640(const uint8_t* src, T* dst, int rotate) {
    constexpr int n = 640 * 640;
    constexpr int pitch = 1280 * 3;
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    int x = i % 640, y = i / 640 - 140;
    if ((unsigned)y >= 360u) {
        #pragma unroll
        for (int c = 0; c < 3; ++c) dst[c*n+i] = 114 * (1.f / 255.f);
        return;
    }
    if (rotate) {
        x = 639 - x;
        y = 359 - y;
    }
    const uint8_t* p = src + (2*y)*pitch + 6*x;
    #pragma unroll
    for (int c = 0; c < 3; ++c) {
        int bgr = 2 - c;
        int sum = p[bgr] + p[bgr+3] + p[pitch+bgr] + p[pitch+bgr+3];
        dst[c*n+i] = ((sum + 2) >> 2) * (1.f / 255.f);
    }
}

// Arbitrary BGR crop to the same letterboxed TensorRT tensor. This keeps
// detector retries and near-target crops on the GPU as well as full eyes.
template <typename T>
__global__ void crop640(const uint8_t* src, T* dst, int src_w, int src_h,
                        int resized_w, int resized_h, int off_x, int off_y) {
    constexpr int n = 640 * 640;
    constexpr int pitch = 1280 * 3;
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    int x = i % 640, y = i / 640;
    if (x < off_x || x >= off_x + resized_w || y < off_y || y >= off_y + resized_h) {
        #pragma unroll
        for (int c = 0; c < 3; ++c) dst[c*n+i] = 114 * (1.f / 255.f);
        return;
    }
    float sx = ((x - off_x + .5f) * src_w / resized_w) - .5f;
    float sy = ((y - off_y + .5f) * src_h / resized_h) - .5f;
    sx = fminf(fmaxf(sx, 0.f), (float)(src_w - 1));
    sy = fminf(fmaxf(sy, 0.f), (float)(src_h - 1));
    int x0 = (int)floorf(sx), y0 = (int)floorf(sy);
    int x1 = min(x0 + 1, src_w - 1), y1 = min(y0 + 1, src_h - 1);
    float ax = sx - x0, ay = sy - y0;
    const uint8_t* p00 = src + y0*pitch + 3*x0;
    const uint8_t* p01 = src + y0*pitch + 3*x1;
    const uint8_t* p10 = src + y1*pitch + 3*x0;
    const uint8_t* p11 = src + y1*pitch + 3*x1;
    #pragma unroll
    for (int c = 0; c < 3; ++c) {
        int bgr = 2 - c;
        float top = p00[bgr] * (1.f-ax) + p01[bgr] * ax;
        float bot = p10[bgr] * (1.f-ax) + p11[bgr] * ax;
        dst[c*n+i] = ((top * (1.f-ay) + bot * ay) * (1.f / 255.f));
    }
}

#ifndef __CUDACC_RTC__
extern "C" int manta_eye640(const uint8_t* src, void* dst, int bytes, int rotate,
                             cudaStream_t stream) {
    if (bytes == 2) eye640<<<1600,256,0,stream>>>(src,(__half*)dst,rotate);
    else if (bytes == 4) eye640<<<1600,256,0,stream>>>(src,(float*)dst,rotate);
    else return cudaErrorInvalidValue;
    return cudaGetLastError();
}

extern "C" int manta_crop640(const uint8_t* src, void* dst, int src_w, int src_h,
                             int resized_w, int resized_h, int off_x, int off_y,
                             int bytes, cudaStream_t stream) {
    if (bytes == 2) crop640<<<1600,256,0,stream>>>(src,(__half*)dst,src_w,src_h,
                                                   resized_w,resized_h,off_x,off_y);
    else if (bytes == 4) crop640<<<1600,256,0,stream>>>(src,(float*)dst,src_w,src_h,
                                                       resized_w,resized_h,off_x,off_y);
    else return cudaErrorInvalidValue;
    return cudaGetLastError();
}

extern "C" int manta_planar(const uint8_t* src, void* dst, int bytes, cudaStream_t stream) {
    if (bytes == 2) planar<<<1600,256,0,stream>>>(src,(__half*)dst);
    else if (bytes == 4) planar<<<1600,256,0,stream>>>(src,(float*)dst);
    else return cudaErrorInvalidValue;
    return cudaGetLastError();
}

#endif
// Each camera is sampled with its own zero border, even at the center seam.
template <bool gray>
__device__ __forceinline__ int pixel(const uint8_t* bgr, int x, int y, int c) {
    if ((unsigned)x >= 1280u || (unsigned)y >= 720u) return 0;
    auto p = bgr + (y*2560+x)*3;
    if (gray) return (3735*p[0] + 19235*p[1] + 9798*p[2] + 16384) >> 15;
    return p[c];
}

// cv2.CV_16SC2 maps encode two 5-bit fractional parts in the second map.
// Interpolate after the per-pixel BGR-to-gray conversion as in the CPU path.
template <bool gray>
__global__ void remap_eye(const uint8_t* src, const short2* base, const uint16_t* frac,
                          uint8_t* output, int count) {
    int i = blockIdx.x*blockDim.x + threadIdx.x;
    if (i >= count) return;
    int x = base[i].x, y = base[i].y;
    int u = frac[i]&31, v = (frac[i]>>5)&31;
    constexpr int channels = gray ? 1 : 3;
    #pragma unroll
    for (int c = 0; c < channels; ++c) {
        int a = pixel<gray>(src,x,y,c)*(32-u) + pixel<gray>(src,x+1,y,c)*u;
        int b = pixel<gray>(src,x,y+1,c)*(32-u) + pixel<gray>(src,x+1,y+1,c)*u;
        output[i*channels+c] = (a*(32-v) + b*v + 512) >> 10;
    }
}

template <bool gray>
__global__ void remap_eye_generic(const uint8_t* src, const short2* base,
                                  const uint16_t* frac, uint8_t* output,
                                  int width, int height, int source_x) {
    int i = blockIdx.x*blockDim.x + threadIdx.x;
    int count = width * height;
    if (i >= count) return;
    int x = base[i].x, y = base[i].y;
    int u = frac[i]&31, v = (frac[i]>>5)&31;
    constexpr int channels = gray ? 1 : 3;
    const uint8_t* eye = src + source_x*3;
    #pragma unroll
    for (int c = 0; c < channels; ++c) {
        int a = pixel<gray>(eye,x,y,c)*(32-u)
              + pixel<gray>(eye,x+1,y,c)*u;
        int b = pixel<gray>(eye,x,y+1,c)*(32-u)
              + pixel<gray>(eye,x+1,y+1,c)*u;
        output[i*channels+c] = (a*(32-v) + b*v + 512) >> 10;
    }
}

#ifndef __CUDACC_RTC__
extern "C" int manta_remap(const uint8_t* src, const short2* base, const uint16_t* frac,
                            uint8_t* dst, int mode, cudaStream_t stream) {
    if (mode == 0) {
        remap_eye<false><<<900,256,0,stream>>>(src,base,frac,dst,640*360);
    } else {
        constexpr int n = 480*270;
        remap_eye<true><<<(n+255)/256,256,0,stream>>>(src+(mode==2 ? 1280*3 : 0),
                                                       base,frac,dst,n);
    }
    return cudaGetLastError();
}

extern "C" int manta_remap_generic(const uint8_t* src, const short2* base,
                                   const uint16_t* frac, uint8_t* dst,
                                   int width, int height, int source_x, int gray,
                                   cudaStream_t stream) {
    int count = width * height;
    if (gray) remap_eye_generic<true><<<(count+255)/256,256,0,stream>>>(
        src,base,frac,dst,width,height,source_x);
    else remap_eye_generic<false><<<(count+255)/256,256,0,stream>>>(
        src,base,frac,dst,width,height,source_x);
    return cudaGetLastError();
}
#endif
// Manta NCC for uint8 grayscale templates with valid-only search bounds.
#ifndef __CUDACC_RTC__
__global__ void manta_ncc_kernel(const uint8_t* src, const uint8_t* ref, float* result,
                                 int w, int out_w, int out_h, int tw, int th) {
    const int x = blockIdx.x*blockDim.x+threadIdx.x;
    const int y = blockIdx.y*blockDim.y+threadIdx.y;
    if (x >= out_w || y >= out_h) return;
    // The host limits template area to 65535, so each sum fits a uint32.
    unsigned a=0, b=0, aa=0, bb=0, ab=0;
    for (int row=0; row<th; row++) {
        const uint8_t* p = src+(y+row)*w+x;
        const uint8_t* q = ref+row*tw;
        for (int j=0; j<tw; j++) {
            unsigned u=p[j], v=q[j];
            a+=u; b+=v; aa+=u*u; bb+=v*v; ab+=u*v;
        }
    }
    const double n=tw*th;
    const double va=n*aa-(double)a*a, vb=n*bb-(double)b*b;
    const double val=vb<=0 ? 1.0 : (va<=0 ? 0.0 : (n*ab-(double)a*b)/sqrt(va*vb));
    result[y*out_w+x]=(float)fmax(-1.0,fmin(1.0,val));
}
extern "C" int manta_ncc(const uint8_t* src,const uint8_t* ref,float* dst,
                         int w,int h,int tw,int th,cudaStream_t stream) {
    const int ow=w-tw+1, oh=h-th+1;
    if (ow<1 || oh<1 || tw<1 || th<1 || tw*th>65535) return cudaErrorInvalidValue;
    manta_ncc_kernel<<<dim3((ow+31)/32,(oh+7)/8),dim3(32,8),0,stream>>>(src,ref,dst,w,ow,oh,tw,th);
    return cudaGetLastError();
}
#endif
