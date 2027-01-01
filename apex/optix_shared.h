#pragma once
// Data layout shared by the host (optix_main.cpp) and the device (optix_device.cu).
// Everything here is plain data; sh:: types come from the shading contract.
#include <optix_types.h>
#include <vector_types.h>
#include <cstdint>
#include "shading.cuh"
#include "optix_refract.h"

namespace rt {

// Shading attributes of one triangle at one motion key. Positions live in GeomData::pos.
struct TriAttr {
    uint32_t n[3];  // octahedral normals, 2x16 bit; kNoNormal = use the geometric normal
    float uv[6];
    int mat;        // material index local to the scene
    int light;      // emitter index local to the scene, or -1
};
constexpr uint32_t kNoNormal = 0x80008000u;  // -32768 in both halves, never produced by the encoder

struct GeomData {
    const float* pos;     // [key][tri][vertex][xyz]
    const TriAttr* attr;  // [key][tri]
    uint32_t nTris, nKeys;
    int matBase;          // first material of this scene in World::mats
    int pad;
};

struct InstData {
    float o2w[2][12];  // row-major 3x4 at shutter open and close, in the rebased world frame
    uint32_t geom;
    int32_t lightBase; // first emitter of this instance in World::lights, or -1 when not sampled (moving)
    uint32_t moving;
    uint32_t pad;
};

struct TexData {
    uint64_t tex;  // CUtexObject
    float maxDim;
    float pad;
};

// All vectors are lerped over the shutter, which matches the matrix interpolation of a parent instance.
struct CamData {
    float eye[2][3], right[2][3], up[2][3], fwd[2][3];
    float tanHalf, aspect, lensRadius, focus, k1, k2, spread;
    int blades;
};

struct Params {
    OptixTraversableHandle scene;
    sh::World world;
    const GeomData* geoms;
    const InstData* insts;
    const InstData* prevInsts;  // null when there is no usable previous frame
    const TexData* texs;
    CamData cam, prevCam;
    float4* sum;        // radiance sum, w = samples
    float4* sumAlbedo;
    float4* sumNormal;
    float4* color;      // resolved radiance, w = 1
    float4* albedo;
    float4* normal;     // xyz mean normal, w = primary depth
    float4* final;      // denoised, or the same buffer as `color`
    float2* flow;
    uchar4* ldr;
    int width, height;
    uint32_t firstSample, passSpp, frame;
    float exposure;
    float timeOpen, timeClose;  // absolute lap time in seconds at shutter open and close, for animated materials
    int left, top;              // film position of launch index (0, 0) in the path program
    air::Bend air;              // refraction of camera rays, or air.on = 0
};

enum RayType { RAY_RADIANCE = 0, RAY_SHADOW = 1, RAY_TYPES = 2 };

}  // namespace rt
