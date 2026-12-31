// Apex shading core: BSDFs, procedural microsurface, light sampling, sampler, path integrator.
// Dependency-free. Compiles as CUDA/OptiX device code and as plain C++17 so the same code is tested on CPU.
// All colours are linear RGB; distances are metres; directions point away from the surface.
#pragma once
#include <cstdint>
#include <cmath>
#if defined(__CUDACC__)
#include <vector_types.h>
#include <vector_functions.h>
#define SH_FN static __host__ __device__ __forceinline__
#define SH_MEM __host__ __device__ __forceinline__
#else
#define SH_FN static inline
#define SH_MEM inline
#endif

// A single participating medium on the camera path, before exposure and tonemapping.
// Starts at SH_AIR_START so studio shots and the car itself are untouched. Define SH_AIR_BETA as 0 to disable.
#ifndef SH_AIR_BETA
#define SH_AIR_BETA 0.000385f
#endif
#ifndef SH_AIR_START
#define SH_AIR_START 30.f
#endif

namespace sh {

constexpr float kPi = 3.14159265358979f, kInvPi = 0.318309886183791f;

// ---------------------------------------------------------------- vectors
struct F2 {
    float x, y;
    F2() = default;
    SH_MEM F2(float x, float y) : x(x), y(y) {}
#if defined(__CUDACC__)
    SH_MEM F2(float2 v) : x(v.x), y(v.y) {}
    SH_MEM operator float2() const { return make_float2(x, y); }
#endif
};
struct F3 {
    float x, y, z;
    F3() = default;
    SH_MEM F3(float x, float y, float z) : x(x), y(y), z(z) {}
#if defined(__CUDACC__)
    SH_MEM F3(float3 v) : x(v.x), y(v.y), z(v.z) {}
    SH_MEM operator float3() const { return make_float3(x, y, z); }
#endif
};
SH_FN F3 f3(float v) { return F3(v, v, v); }
SH_FN F3 operator+(F3 a, F3 b) { return F3(a.x + b.x, a.y + b.y, a.z + b.z); }
SH_FN F3 operator-(F3 a, F3 b) { return F3(a.x - b.x, a.y - b.y, a.z - b.z); }
SH_FN F3 operator-(F3 a) { return F3(-a.x, -a.y, -a.z); }
SH_FN F3 operator*(F3 a, F3 b) { return F3(a.x * b.x, a.y * b.y, a.z * b.z); }
SH_FN F3 operator*(F3 a, float s) { return F3(a.x * s, a.y * s, a.z * s); }
SH_FN F3 operator*(float s, F3 a) { return a * s; }
SH_FN F3 operator/(F3 a, float s) { return a * (1.f / s); }
SH_FN F2 operator+(F2 a, F2 b) { return F2(a.x + b.x, a.y + b.y); }
SH_FN F2 operator-(F2 a, F2 b) { return F2(a.x - b.x, a.y - b.y); }
SH_FN F2 operator*(F2 a, float s) { return F2(a.x * s, a.y * s); }
SH_FN float dot(F3 a, F3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
SH_FN F3 cross(F3 a, F3 b) { return F3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x); }
SH_FN float len(F3 a) { return sqrtf(dot(a, a)); }
SH_FN float fmax2(float a, float b) { return a > b ? a : b; }
SH_FN float fmin2(float a, float b) { return a < b ? a : b; }
SH_FN float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
SH_FN float sat(float v) { return clampf(v, 0.f, 1.f); }
SH_FN float safeSqrt(float v) { return sqrtf(fmax2(v, 0.f)); }
SH_FN float lerpf(float a, float b, float t) { return a + (b - a) * t; }
SH_FN F3 mix(F3 a, F3 b, float t) { return a + (b - a) * t; }
SH_FN float smooth(float a, float b, float x) { float t = sat((x - a) / (b - a)); return t * t * (3.f - 2.f * t); }
SH_FN float lum(F3 c) { return 0.2126f * c.x + 0.7152f * c.y + 0.0722f * c.z; }
SH_FN float maxc(F3 c) { return fmax2(c.x, fmax2(c.y, c.z)); }
SH_FN F3 unit(F3 a) { float l = dot(a, a); return l > 1e-20f ? a * (1.f / sqrtf(l)) : F3(0, 0, 1); }
SH_FN F3 vmin(F3 a, F3 b) { return F3(fmin2(a.x, b.x), fmin2(a.y, b.y), fmin2(a.z, b.z)); }
SH_FN F3 vmax(F3 a, F3 b) { return F3(fmax2(a.x, b.x), fmax2(a.y, b.y), fmax2(a.z, b.z)); }
SH_FN bool finite1(float v) {  // bit test: survives fast-math builds that assume no NaN
    union { float f; uint32_t u; } b; b.f = v; return (b.u & 0x7f800000u) != 0x7f800000u;
}
SH_FN bool finite3(F3 a) { return finite1(a.x) && finite1(a.y) && finite1(a.z); }
SH_FN void basis(F3 n, F3& t, F3& b) {  // Duff et al. 2017
    float s = copysignf(1.f, n.z), a = -1.f / (s + n.z), c = n.x * n.y * a;
    t = F3(1.f + s * n.x * n.x * a, s * c, -s * n.x);
    b = F3(c, s + n.y * n.y * a, -n.y);
}

// ---------------------------------------------------------------- shared structures
enum : int { PLAIN_ = 0, CARBON_ = 1, RUBBER_ = 2, ASPHALT_ = 3, PAINT_ = 4, CONCRETE_ = 5, FABRIC_ = 6,
             STEEL_ = 7, GLASS_ = 8, SKIN_ = 9, LEAF_ = 10, ROADPAINT_ = 11, WATER_ = 12, TURF_ = 13, RUNOFF_ = 14, BLADE_ = 15 };

struct Material { F3 color; float rough; F3 emit; float metal; float coat; int finish; int tex; int light; };
struct AreaLight { F3 p, u, v, e; };  // rectangle, half vectors, emits along +cross(u,v)
struct LightNode { F3 lo; float phi; F3 hi; float cosE; F3 w; float cosO; int right; int light; int pad0, pad1; };
enum : int { MODE_MIS = 0, MODE_LIGHT_ONLY = 1, MODE_BSDF_ONLY = 2 };
struct World {
    const Material* mats; const AreaLight* lights; const LightNode* nodes; const uint32_t* trails;
    int nLights, nNodes;
    F3 skyZenith, skyHorizon;
    int maxDepth;         // scattering bounces, 5-7 suggested
    float clampIndirect;  // luminance cap on each indirect contribution, 0 disables
    float regularize;     // roughens reflections seen after a rough bounce, 0 disables, 0.3 suggested
    int mode;             // MODE_MIS in production; the others exist for tests
    float wetness;        // rain on the ground and tyres, 0 = dry to 1 = soaked
};
struct Hit {
    F3 P, Po, Ng, Ns, dPdu, Ox, Oy, Oz;
    F2 uv; float uvPerMetre, t; int mat, light;
};
struct PathOut { F3 L, albedo, normal, P; float depth; };

// ---------------------------------------------------------------- hashing and sampler
SH_FN uint32_t hashu(uint32_t x) {
    x ^= x >> 16; x *= 0x21f0aaadu; x ^= x >> 15; x *= 0xd35a2d97u; x ^= x >> 15; return x;
}
SH_FN uint32_t hash2(uint32_t a, uint32_t b) { return hashu(a ^ (hashu(b) + 0x9e3779b9u + (a << 6) + (a >> 2))); }
SH_FN float toUnit(uint32_t x) { return (x >> 8) * (1.f / 16777216.f); }
SH_FN uint32_t revBits(uint32_t x) {
    x = (x << 16) | (x >> 16);
    x = ((x & 0x00ff00ffu) << 8) | ((x & 0xff00ff00u) >> 8);
    x = ((x & 0x0f0f0f0fu) << 4) | ((x & 0xf0f0f0f0u) >> 4);
    x = ((x & 0x33333333u) << 2) | ((x & 0xccccccccu) >> 2);
    return ((x & 0x55555555u) << 1) | ((x & 0xaaaaaaaau) >> 1);
}
SH_FN uint32_t lkPerm(uint32_t x, uint32_t seed) {  // Laine-Karras hash, constants from Burley 2020
    x += seed; x ^= x * 0x6c50b47cu; x ^= x * 0xb82f1e52u; x ^= x * 0xc7afe638u; x ^= x * 0x8d22f6e6u; return x;
}
SH_FN uint32_t owen(uint32_t x, uint32_t seed) { return revBits(lkPerm(revBits(x), seed)); }
SH_FN uint32_t sobolY(uint32_t i) {  // second Sobol dimension, bit-parallel Pascal matrix
    i ^= (i & 0x0000ffffu) << 16; i ^= (i & 0x00ff00ffu) << 8; i ^= (i & 0x0f0f0f0fu) << 4;
    i ^= (i & 0x33333333u) << 2; i ^= (i & 0x55555555u) << 1; return i;
}
// Padded, shuffled, Owen-scrambled Sobol (Burley 2020). Each pair of dimensions is a (0,2)-sequence.
struct Sampler {
    uint32_t seed, index, dim;
    SH_MEM Sampler(uint32_t px, uint32_t py, uint32_t sample, uint32_t frame)
        : seed(hash2(hash2(px, py), frame)), index(sample), dim(0) {}
    SH_MEM float next() {
        uint32_t s = hash2(seed, dim++), i = owen(index, s);
        return toUnit(owen(revBits(i), hashu(s ^ 0xa511e9b3u)));
    }
    SH_MEM F2 next2() {
        uint32_t s = hash2(seed, dim++), i = owen(index, s);
        return F2(toUnit(owen(revBits(i), hashu(s ^ 0xa511e9b3u))),
                  toUnit(owen(sobolY(revBits(i)), hashu(s ^ 0x63d83595u))));
    }
    // Pixel offset from the centre. Gaussian matched to a 3-pixel-wide Blackman-Harris window.
    SH_MEM F2 pixelFilter() {
        F2 u = next2(); const float sg = 0.4155f, c = 0.99852f;  // c truncates the radius at 1.5 px
        float r = sg * sqrtf(-2.f * logf(1.f - u.x * c)), a = 2.f * kPi * u.y;
        return F2(r * cosf(a), r * sinf(a));
    }
    SH_MEM F2 disk() {
        F2 u = next2(); float r = sqrtf(u.x), a = 2.f * kPi * u.y; return F2(r * cosf(a), r * sinf(a));
    }
};

// ---------------------------------------------------------------- noise with analytic slopes
SH_FN float cellRand(int x, int y, uint32_t s) { return toUnit(hash2(hash2((uint32_t)x, (uint32_t)y), s)); }
SH_FN F2 cellGrad(int x, int y, uint32_t s) {
    float a = 2.f * kPi * cellRand(x, y, s); return F2(cosf(a), sinf(a));
}
SH_FN F3 gnoise(F2 p, uint32_t s) {  // (value about -0.7..0.7, d/dx, d/dy)
    float fx = floorf(p.x), fy = floorf(p.y); int ix = (int)fx, iy = (int)fy;
    float x = p.x - fx, y = p.y - fy;
    float u = x * x * x * (x * (x * 6.f - 15.f) + 10.f), v = y * y * y * (y * (y * 6.f - 15.f) + 10.f);
    float du = 30.f * x * x * (x * (x - 2.f) + 1.f), dv = 30.f * y * y * (y * (y - 2.f) + 1.f);
    F2 ga = cellGrad(ix, iy, s), gb = cellGrad(ix + 1, iy, s), gc = cellGrad(ix, iy + 1, s), gd = cellGrad(ix + 1, iy + 1, s);
    float a = ga.x * x + ga.y * y, b = gb.x * (x - 1) + gb.y * y, c = gc.x * x + gc.y * (y - 1), d = gd.x * (x - 1) + gd.y * (y - 1);
    float k = a - b - c + d;
    return F3(a + u * (b - a) + v * (c - a) + u * v * k,
              ga.x + u * (gb.x - ga.x) + v * (gc.x - ga.x) + u * v * (ga.x - gb.x - gc.x + gd.x) + du * (v * k + b - a),
              ga.y + u * (gb.y - ga.y) + v * (gc.y - ga.y) + u * v * (ga.y - gb.y - gc.y + gd.y) + dv * (u * k + c - a));
}
struct Cell { F2 d; float f1, f2; uint32_t id; };
SH_FN Cell cells(F2 p, uint32_t s) {  // nearest feature point: offset, F1, F2, id
    int ix = (int)floorf(p.x), iy = (int)floorf(p.y); Cell c; c.f1 = c.f2 = 9.f; c.id = 0; c.d = F2(0, 0);
    for (int j = -1; j <= 1; ++j) for (int i = -1; i <= 1; ++i) {
        uint32_t h = hash2(hash2((uint32_t)(ix + i), (uint32_t)(iy + j)), s);
        F2 d(p.x - (ix + i + 0.1f + 0.8f * toUnit(h)), p.y - (iy + j + 0.1f + 0.8f * toUnit(hashu(h ^ 0x5bd1e995u))));
        float r = sqrtf(d.x * d.x + d.y * d.y);
        if (r < c.f1) { c.f2 = c.f1; c.f1 = r; c.id = h; c.d = d; } else if (r < c.f2) c.f2 = r;
    }
    return c;
}
SH_FN float idRand(uint32_t id, uint32_t k) { return toUnit(hashu(id + k * 0x9e3779b9u)); }
// 1 while a feature of this wavelength is resolved, 0 once it is smaller than the ray footprint.
SH_FN float resolved(float foot, float wavelength) { return 1.f - smooth(0.25f, 0.9f, foot / wavelength); }
// Soil and wear vary continuously across adjacent cut sods and across the
// boundaries of instanced blade patches. Use world metres, never patch UV.
SH_FN F3 lawnBed(F3 p) {
    F2 xy(p.x,p.y);
    float a=gnoise(F2(.122f*p.x,.63f*p.y),7801u).x;
    float b=gnoise(F2(.39f*p.x+.11f*a,1.47f*p.y-.21f*a),7802u).x;
    float c=gnoise(F2(1.85f*p.x,4.26f*p.y+.26f*b),7803u).x;
    float d=gnoise(xy*8.1f,7804u).x;
    float straight=(1.f-smooth(586.f,671.f,p.x))*(1.f-smooth(13.f,20.f,fabsf(p.y)));
    float drought=smooth(.05f,.57f,(1.f-.65f*straight)*(.52f*a+.78f*b+.29f*c+.28f*d));
    float edging=straight*(1.f-smooth(.02f,.63f,fabsf(p.y-7.52f+.17f*b)));
    float fall=clampf(1.07f+(.31f-.12f*straight)*a+(.33f-.26f*straight)*b+.15f*c+.11f*d,.58f,1.56f);
    F3 cut=mix(F3(1.04f,1.f,1.21f),F3(1.48f,1.21f,1.77f),sat(drought+.55f*edging))*fall;
    // Dust and silica on the infill lift the low blue reflectance. The straight
    // and the infield are different mixes under the same floodlights.
    return cut*mix(F3(1.29f,1.18f,2.28f),F3(2.28f,2.30f,10.6f),straight);
}

#include "river_ripple.cuh"  // waterRipple(), waterTint(): waves and tint of the WATER finish

// ---------------------------------------------------------------- energy fits (own numerical integration of GGX)
// Directional albedo with F=1 (E) and its Schlick-weighted part (B). Albedo for f0 is f0*(E-B)+B.
SH_FN void ggxAlbedo(float mu, float r, float& E, float& B) {
    float s = sqrtf(clampf(mu, 0.02f, 1.f)), m = clampf(mu, 0.02f, 1.f); r = clampf(r, 0.03f, 1.f);
    float a0 = r * (2.282052f + r * (-12.365799f + r * (19.336197f + r * -9.378293f)));
    float a1 = r * (-9.460062f + r * (65.511931f + r * (-111.956303f + r * 57.369282f)));
    float a2 = r * (10.912782f + r * (-91.793079f + r * (172.388835f + r * -92.437448f)));
    float a3 = r * (-3.466955f + r * (36.479686f + r * (-74.428423f + r * 41.699633f)));
    E = clampf(1.f - (a0 + s * (a1 + s * (a2 + s * a3))), 0.3f, 1.f);
    float b0 = 0.031117f + r * (-2.300193f + r * (-3.495328f + r * 2.684869f));
    float b1 = -4.025954f + r * (22.982136f + r * (-55.886113f + r * 31.507268f));
    float b2 = -8.412049f + r * (-29.423690f + r * (128.767541f + r * -90.827147f));
    float b3 = 2.118688f + r * (10.194116f + r * (-65.921491f + r * 52.971675f));
    B = clampf(expf(b0 + m * (b1 + m * (b2 + m * b3))), 0.f, E);
}
SH_FN float ggxAlbedoAvg(float f0, float r, float edge) {
    float e = 0.999429f + r * (-0.001673f + r * (0.275168f + r * (-2.112077f + r * 1.249538f)));
    float b = 0.046599f + r * (0.047845f + r * (-0.438020f + r * (0.580646f + r * -0.234526f)));
    b *= edge; return f0 * (e - b) + b;
}

// ---------------------------------------------------------------- GGX in a local frame (z = normal)
SH_FN float pow5(float x) { float x2 = x * x; return x2 * x2 * x; }
SH_FN float ggxLambda(F3 w, float ax, float ay) {
    float z2 = fmax2(w.z * w.z, 1e-12f), t = (ax * ax * w.x * w.x + ay * ay * w.y * w.y) / z2;
    return 0.5f * (sqrtf(1.f + t) - 1.f);
}
SH_FN float ggxD(F3 h, float ax, float ay) {
    float x = h.x / ax, y = h.y / ay, k = x * x + y * y + h.z * h.z; return 1.f / (kPi * ax * ay * k * k);
}
SH_FN F3 ggxSampleH(F3 o, float ax, float ay, F2 u) {  // visible normals, Dupuy and Benyoub 2023
    F3 w = unit(F3(ax * o.x, ay * o.y, o.z));
    float phi = 2.f * kPi * u.x, z = (1.f - u.y) * (1.f + w.z) - w.z, s = safeSqrt(1.f - z * z);
    F3 h(s * cosf(phi) + w.x, s * sinf(phi) + w.y, z + w.z);
    return unit(F3(ax * h.x, ay * h.y, fmax2(h.z, 0.f)));
}
SH_FN F3 cosineHemisphere(F2 u) {
    float r = sqrtf(u.x), a = 2.f * kPi * u.y; return F3(r * cosf(a), r * sinf(a), safeSqrt(1.f - u.x));
}
SH_FN F3 schlick(F3 f0, float c, bool sheet) {
    F3 f = f0 + (f3(1.f) - f0) * pow5(1.f - sat(c));
    return sheet ? F3(2 * f.x / (1 + f.x), 2 * f.y / (1 + f.y), 2 * f.z / (1 + f.z)) : f;  // both faces of a pane
}
constexpr float kWaterF0 = 0.0203731f;  // n = 1.333
SH_FN float waterFresnel(float c) {  // exact, unpolarised, air to fresh water
    c = sat(c); float g = sqrtf(1.333f * 1.333f - 1.f + c * c), a = (g - c) / (g + c), b = (c * (g + c) - 1.f) / (c * (g - c) + 1.f);
    return 0.5f * a * a * (1.f + b * b);
}
SH_FN float beckmannLambda(float cosT, float a2) {  // Smith masking, fit by Walter et al. 2007
    float c2 = cosT * cosT, a = sqrtf(c2 / fmax2(a2 * (1.f - c2), 1e-12f));
    return a < 1.6f ? (1.f + a * (-1.259f + a * 0.396f)) / (a * (3.535f + a * 2.181f) + 1e-12f) : 0.f;
}
// Straight-through transmission of a GLASS sheet. Also used by shadow rays.
SH_FN F3 glassTransmittance(const Material& m, float cosTheta) {
    return m.color * ((1.f - sat(m.metal)) * (1.f - schlick(f3(0.04f), cosTheta, true).x));
}

// ---------------------------------------------------------------- prepared surface
struct Surface {
    F3 N, T, B;     // base shading frame
    F3 Nc;          // clearcoat normal
    F3 Ng, Nsm;     // geometric and interpolated normals, facing the viewer
    F3 diff, trans, f0, sheen, through;
    float ax, ay, rough, coat, ac, rc, sigma, sheenR;
    bool sheet;
    // view-dependent terms
    float Eo, Bo, Eco, ms;  // base albedo pair, coat albedo, multiple-scattering factor
    bool stretched;         // energy budget follows the anisotropic lobe width seen from each direction (carbon)
    float edge;             // grazing Fresnel rise of the base; lacquer refracts light to under 42 degrees, which removes it
    float pDiff, pSpec, pCoat, pTrans, pThrough;
    float water;            // WATER only: share of light that crosses the surface toward the viewer, else 0
    F3 glow;                // WATER only: light leaving the water body, already faded by that share
    bool film;              // the coat is rain water: exact Fresnel and Gaussian slopes instead of lacquer
};

SH_FN F3 bend(F3 N, F3 Ng, F3 wo) {  // keep the mirror direction above the geometric surface (Keller et al. 2017)
    F3 r = N * (2.f * dot(N, wo)) - wo; float a = dot(Ng, r) - 0.01f;
    if (a >= 0.f && dot(N, wo) > 0.01f) return N;
    float b = fmax2(0.05f, dot(N, Ng));
    F3 n = unit(wo + unit(r + N * (fmax2(-a, 0.f) / b)));
    return dot(n, wo) > 0.01f && dot(n, Ng) > 0.f ? n : unit(Ng + wo * 0.02f);
}
SH_FN F3 bump(F3 N, F3 X, F3 Y, float sx, float sy) {  // slopes along world axes X, Y
    F3 g = X * sx + Y * sy; return unit(N - (g - N * dot(N, g)));
}

#include "wet_road.cuh"  // wetTone(), wetFilm(): where rain lies on the ground, only used when it is wet

// Isotropic roughness with the same shadowing toward w as the anisotropic base lobe.
SH_FN float lobeRough(const Surface& q, F3 w) {
    if (!q.stretched) return q.rough;
    float x = dot(q.T, w), y = dot(q.B, w), d = x * x + y * y;
    return d > 1e-6f ? sqrtf(sqrtf((x * x * q.ax * q.ax + y * y * q.ay * q.ay) / d)) : q.rough;
}

template <class Tr>
SH_FN Surface prepare(const Material& m, const Hit& h, F3 wo, float foot, float extraRough, Tr& tr, Sampler& s, float wet = 0.f) {
    Surface q;
    bool front = dot(h.Ng, wo) >= 0.f;
    q.Ng = front ? h.Ng : -h.Ng;
    F3 ns = dot(h.Ns, h.Ns) > 0.25f && finite3(h.Ns) ? h.Ns : h.Ng;
    q.Nsm = dot(ns, q.Ng) < 0.f ? -ns : ns;
    F3 N = q.Nsm, Nc = q.Nsm;

    F3 col = m.color;
    float r = clampf(m.rough, 0.02f, 1.f), metal = sat(m.metal), aniso = 0.f, extraA2 = 0.f;
    q.coat = sat(m.coat); q.rc = 0.04f; q.sigma = 0.f; q.sheen = f3(0.f); q.sheenR = 0.4f; q.edge = 1.f; q.stretched = false;
    q.trans = f3(0.f); q.through = f3(0.f); q.sheet = false; q.water = 0.f; q.glow = f3(0.f); q.film = false;
    float relief = 0.f, seen = 1.f;  // height of the grain, for water to lie around
    F3 f0d = f3(0.04f);
    // Primary rays already integrate the pixel, shutter and aperture with independent
    // subpixel samples. Use a subpixel reconstruction kernel on these ground surfaces;
    // keep the full diffuse cone for indirect bounces. No screen-space detail is added.
    if ((m.finish == ASPHALT_ || m.finish == ROADPAINT_ || m.finish == TURF_ || m.finish == RUNOFF_) && extraRough < 1e-6f)
        foot *= .34f;
    float texL = -1.f;
    if (m.tex >= 0 && m.finish==RUNOFF_) {
        // Both the road-edge ribbon and the infield use the same world-space nap,
        // regardless of the triangulation or the width of a kerb block.
        F2 pos(h.Po.x,h.Po.y);
        F3 patch=tr.texture(m.tex,pos*(1.f/3.65f),foot/3.65f);
        F3 nap=tr.texture(m.tex,F2(.60f*pos.x-.80f*pos.y,.80f*pos.x+.60f*pos.y)*(1.f/2.19f),foot/2.19f);
        F3 t=mix(patch,nap,.39f);
        float L=lum(t);
        col=col*(mix(f3(.055f),f3(L),.61f)*.70f+t*.30f);
        // The infield mat south of the apex is lighter, less weathered than
        // the mat the tyres ride over on corner exit. Grade by ground location.
        float infield=(1.f-smooth(-11.f,-7.f,pos.y))*(1.f-smooth(706.f,715.f,pos.x));
        float exitMat=smooth(721.4f,726.8f,pos.x)*(1.f-smooth(6.f,10.8f,pos.y));
        col=col*mix(F3(1.06f,1.35f,1.79f),F3(1.56f,1.80f,2.75f),infield)
               *mix(f3(1.f),F3(.652f,.676f,.669f),exitMat);
        texL=L;
    } else if (m.tex >= 0) { F3 t = tr.texture(m.tex, h.uv, foot * h.uvPerMetre); col = col * t; texL = lum(t); }

    // Procedural coordinates in metres: metric UVs when tex == -2, else an object-space planar projection.
    F2 c; F3 X, Y;
    if (m.tex == -2 && dot(h.dPdu, h.dPdu) > 1e-12f) {
        c = h.uv; X = unit(h.dPdu - N * dot(N, h.dPdu)); Y = cross(N, X);
    } else {
        float nx = fabsf(dot(h.Ox, h.Ng)), ny = fabsf(dot(h.Oy, h.Ng)), nz = fabsf(dot(h.Oz, h.Ng));
        nx = pow5(nx) * nx * nx * nx; ny = pow5(ny) * ny * ny * ny; nz = pow5(nz) * nz * nz * nz;
        float u = s.next() * (nx + ny + nz);  // stochastic blend across projection seams
        if (u < nz) { c = F2(h.Po.x, h.Po.y); X = h.Ox; Y = h.Oy; }
        else if (u < nz + ny) { c = F2(h.Po.x, h.Po.z); X = h.Ox; Y = h.Oz; }
        else { c = F2(h.Po.y, h.Po.z); X = h.Oy; Y = h.Oz; }
    }
    F3 Tdir = X;
    // Height-from-texture slope so relief lines up with the painted aggregate.
    bool ground = m.finish == ASPHALT_ || m.finish == ROADPAINT_ || m.finish == CONCRETE_;
    if (texL >= 0.f && ground && h.uvPerMetre > 0.f && foot < 0.02f && dot(h.dPdu, h.dPdu) > 1e-12f) {
        F3 tu = unit(h.dPdu - N * dot(N, h.dPdu)), tv = cross(N, tu);
        float d = fmax2(foot, 0.0015f), du = d * h.uvPerMetre;
        float lx = lum(tr.texture(m.tex, F2(h.uv.x + du, h.uv.y), foot * h.uvPerMetre)) - texL;
        float ly = lum(tr.texture(m.tex, F2(h.uv.x, h.uv.y + du), foot * h.uvPerMetre)) - texL;
        float k = 0.008f / d * resolved(foot, 0.012f);
        N = bump(N, tu, tv, clampf(lx * k, -0.6f, 0.6f), clampf(ly * k, -0.6f, 0.6f));
    }

    switch (m.finish) {
    case CARBON_: {  // 2x2 twill, 2 mm tows, each tow a bundle of parallel cylinders
        const float w = 0.002f; float px = c.x / w, py = c.y / w, ix = floorf(px), iy = floorf(py);
        float fx = px - ix, fy = py - iy; int k = ((int)ix - (int)iy) & 3; bool warp = k < 2;
        float along = warp ? (1 - k + fy) * 0.5f : (k - 2 + fx) * 0.5f, across = warp ? fx : fy;
        float e = 2.f * along - 1.f, sAl = 0.30f * e * e * e, sAc = 0.42f * (2.f * across - 1.f);
        int tow = warp ? (int)ix : (int)iy;
        float jit = 0.05f * (cellRand(tow, warp ? 1 : 2, 91u) - 0.5f);
        float vis = resolved(foot, w);
        F2 fib = warp ? F2(c.x / 0.00012f, c.y / 0.004f) : F2(c.x / 0.004f, c.y / 0.00012f);
        float streak = gnoise(fib, 7u).x * resolved(foot, 0.0003f);
        N = bump(N, X, Y, vis * (warp ? sAc : sAl + jit), vis * (warp ? sAl + jit : sAc));
        Tdir = warp ? Y : X;
        aniso = 0.75f * vis; extraA2 = (1.f - vis) * 0.06f;
        float gap = smooth(0.f, 0.10f, fmin2(across, 1.f - across));
        col = col * lerpf(1.f, (0.35f + 0.65f * gap) * (1.f + 0.5f * streak), vis);
        f0d = f3(0.05f * lerpf(0.8f, 0.4f + 0.6f * gap, vis)); metal = 0.f;
        q.rc = clampf(m.rough, 0.03f, 0.6f); r = lerpf(fmax2(m.rough, 0.42f), 0.42f, q.coat); q.edge = 1.f - q.coat; q.stretched = true;
        F3 o = gnoise(c * (1.f / 0.006f), 3u); float op = 0.006f * resolved(foot, 0.006f);  // resin print-through
        Nc = bump(Nc, X, Y, o.y * op, o.z * op);
    } break;
    case RUBBER_: {
        F3 a = gnoise(c * (1.f / 0.0013f), 11u), b = gnoise(c * (1.f / 0.0005f), 12u);
        float va = resolved(foot, 0.0013f), vb = resolved(foot, 0.0005f);
        N = bump(N, X, Y, 0.05f * va * a.y + 0.08f * vb * b.y, 0.05f * va * a.z + 0.08f * vb * b.z);
        extraA2 = 0.004f * (1.f - va) + 0.008f * (1.f - vb);
        F3 big = gnoise(c * (1.f / 0.05f), 13u);
        col = col * (1.f + 0.25f * big.x + 0.12f * va * a.x); r = clampf(r + 0.10f * big.x, 0.05f, 1.f); q.sigma = 0.6f; metal = 0.f;
    } break;
    case ASPHALT_: {  // rounded stones of two sizes set in dark binder; relief and gloss only when a texture supplies colour
        float vis = resolved(foot, 0.009f), v2 = resolved(foot, 0.0042f), sx = 0.f, sy = 0.f, stone = 0.f, tone = 0.5f, pol = 0.5f, amp = texL >= 0.f ? 0.45f : 1.f;
        if (vis > 0.f) {
            F3 wa = gnoise(c * (1.f / 0.0048f), 25u), wb = gnoise(c * (1.f / 0.0048f), 26u); F2 cw(c.x + 0.0019f * wa.x, c.y + 0.0019f * wb.x);
            Cell v = cells(cw * (1.f / 0.0105f), 21u); float R = 0.30f + 0.26f * idRand(v.id, 5), e = v.f1 / R, k = 1.f - smooth(0.82f, 1.06f, e);
            uint32_t id = v.id; float slope = 0.42f * e * e * e / R;
            if (idRand(v.id, 6) > 0.80f) k = 0.f;
            if (k < 0.5f && v2 > 0.f) {
                Cell t = cells(cw * (1.f / 0.0045f), 27u); float R2 = 0.28f + 0.26f * idRand(t.id, 5), e2 = t.f1 / R2, k2 = (1.f - smooth(0.75f, 1.08f, e2)) * v2;
                if (k2 > k && idRand(t.id, 6) < 0.82f) { v = t; id = t.id; k = k2; slope = 0.34f * e2 * e2 * e2 / R2; }
            }
            stone = k; tone = idRand(id, 1); pol = idRand(id, 2); float dl = fmax2(v.f1, 1e-4f);
            sx = k * (0.16f * (idRand(id, 3) - 0.5f) + slope * v.d.x * 0.5f * (1.f + 0.2f / (dl + 0.2f))); sy = k * (0.16f * (idRand(id, 4) - 0.5f) + slope * v.d.y * 0.5f * (1.f + 0.2f / (dl + 0.2f)));
        }
        F3 g = gnoise(c * (1.f / 0.0014f), 22u), g2 = gnoise(c * (1.f / 0.0036f), 28u); float vg = resolved(foot, 0.0014f), bind = 1.f - 0.65f * stone;
        N = bump(N, X, Y, amp * vis * sx + bind * (0.17f * vg * g.y + 0.15f * v2 * g2.y), amp * vis * sy + bind * (0.17f * vg * g.z + 0.15f * v2 * g2.z));
        F3 big = gnoise(c * (1.f / 23.f), 23u), mid = gnoise(c * (1.f / 2.7f), 24u);
        if (texL < 0.f) {
            F3 tint = mix(F3(0.93f, 0.98f, 1.05f), F3(1.10f, 1.00f, 0.88f), idRand((uint32_t)(tone * 65536.f), 9));
            col = col * mix(f3(1.f), mix(f3(0.62f + 0.12f * g2.x), tint * (0.85f + 1.15f * tone * tone), stone) * 1.02f, vis);
        }
        // This binder is shared across the laid surface, racing groove, patches and
        // deposited rubber. Coordinates are in metres, so tyre marks moving relative
        // to a camera retain the identical high and low points as the main pavement.
        F2 laid(c.x*.893f+c.y*.45f, c.y*.893f-c.x*.45f);
        F3 lift=gnoise(laid*(1.f/.47f),2101u);
        // Independently rotated and locally irregular aggregate fields. No common
        // lattice between the laid binder, the gravel and the tyre path.
        F2 substrate(.8183f*c.x-.5748f*c.y+.043f*lift.x,
                     .5748f*c.x+.8183f*c.y+.034f*mid.x);
        F3 bed=gnoise(substrate*(1.f/.249f),2102u);
        F3 pores=gnoise((laid+F2(.038f*bed.x,.057f*lift.x))*(1.f/.071f),2103u);
        F3 chip=gnoise(F2(.362f*c.x+.932f*c.y+.007f*pores.x,
                          -.932f*c.x+.362f*c.y+.008f*bed.x)*(1.f/.023f),2104u);
        const float wm=resolved(foot,.249f), wp=resolved(foot,.071f), wc=resolved(foot,.023f);
        float straight=(1.f-smooth(611.f,668.f,c.x))*(1.f-smooth(13.f,35.f,fabsf(c.y)));
        float joint=lerpf(gnoise(laid*2.84f,2106u).x,
                    gnoise(F2(c.x*.36f+.044f*lift.x,c.y*3.65f+.10f*bed.x),2105u).x,straight);
        float deposit=texL>=0.f?sat((.895f-lum(m.color))*1.6f):0.f;
        float fleck=smooth(.29f,.55f,-.67f*pores.x-.59f*chip.x+.37f*bed.x);
        float grain=.093f*wm*bed.x+.118f*wp*pores.x+.196f*wc*chip.x-.25f*wp*fleck;
        float matTone=1.f+.13f*big.x+.07f*mid.x+.078f*lift.x+.054f*wm*joint;
        float polish=wm*sat(.24f+.45f*joint-.40f*bed.x);
        // Asphalt is neither a uniform coat nor a bed of centimetre-sized
        // stones. Rolling, rubber pickup and repair work leave elongated
        // structures that are still resolvable hundreds of metres away.
        // Orient the lay along the straights, with a common isotropic binder
        // through the turns. All microrelief remains in the BSDF.
        float mainRun=(1.f-smooth(640.f,703.f,c.x))*(1.f-smooth(15.f,35.f,fabsf(c.y)));
        float backRun=smooth(99.f,199.f,-c.y)*smooth(500.f,616.f,c.x);
        float alignment=sat(mainRun+backRun);
        // The return straight isn't parallel to Y. Its measured centreline moves
        // by -0.594 m in X for each -3.956 m in Y. At grazing incidence the
        // old Y-aligned paver marks integrated away across the optical footprint.
        F2 uphill(c.x-689.625f,c.y+305.154f);
        F2 road=backRun>.5f?F2(-.14862f*uphill.x-.98889f*uphill.y,
                                .98889f*uphill.x-.14862f*uphill.y):c;
        float paving=gnoise(F2(road.x*.086f,road.y*.69f),20161u).x;
        float warp=.093f*paving+.049f*lift.x+.021f*bed.x;
        float crossRoad=road.y+warp;
        float sweep=gnoise(F2(.26f*road.x,crossRoad*4.4f),20162u).x;
        float crosscut=gnoise(F2(.74f*road.x,crossRoad*15.2f+.36f*sweep),20163u).x;
        float stria=gnoise(F2(.29f*road.x,42.f*crossRoad+.44f*crosscut),20164u).x;
        float slurry=gnoise(F2(.091f*road.x,1.92f*crossRoad+.28f*mid.x),20165u).x;
        float spread=smooth(-.47f,.44f,.71f*mid.x-.52f*paving+.32f*lift.x);
        float streaks=.115f*paving+.136f*slurry+(.26f+.74f*spread)*
                     (.137f*sweep+.125f*resolved(foot,.063f)*crosscut+.132f*wc*stria);
        float peel=smooth(.16f,.56f,.77f*bed.x-.63f*lift.x+.56f*chip.x-.39f*pores.x);
        float patch=smooth(.105f,.49f,-.68f*paving+.73f*mid.x-.45f*lift.x+.17f*pores.x);
        float wear=alignment*streaks+.063f*lift.x+.057f*wm*bed.x+.069f*wp*pores.x+.084f*wc*chip.x;
        float exposed=.158f*wm*peel-.127f*patch;
        // Broken dark lines, track-out rubber and binder streaks on the uphill
        // straight. All are attached to the laid surface, never the raster.
        if(backRun>.0f){
            const float climb=smooth(210.f,288.f,-c.y)*backRun;
            const float offset=road.y+.12f*paving+.068f*mid.x;
            const float bedload=gnoise(F2(road.x*.064f,offset*1.19f),21021u).x;
            const float ripple=gnoise(F2(road.x*.44f,offset*7.71f+.25f*bedload),21022u).x;
            const float scuff=gnoise(F2(road.x*.89f,offset*23.f+.75f*bedload),21023u).x;
            const float marble=smooth(.27f,.48f,-ripple+.55f*scuff+.31f*pores.x);
            const float rubber=smooth(.06f,.42f,-bedload+.45f*paving);
            wear+=climb*(.13f*bedload+.20f*ripple+.23f*scuff-.21f*marble-.096f*rubber);
            matTone-=climb*.064f;
            polish+=climb*(.18f*rubber-.075f*ripple);
        }
        col=col*clampf(matTone+(wear+grain+exposed)*(1.f-.34f*deposit),.36f,1.73f);
        col=col*F3(1.015f+.026f*lift.x,1.002f,.973f-.038f*lift.x);
        // Small relief on the binder and larger pits: differential slopes, not
        // additive luminance. Reflections and scattering move with the floodlights.
        N=bump(N,X,Y,.0045f*lift.y+.021f*wm*bed.y+.044f*wp*pores.y+.088f*wc*chip.y,
                     .0045f*lift.z+.021f*wm*bed.z+.044f*wp*pores.z+.088f*wc*chip.z);
        r = clampf(r + vis * lerpf(0.05f, -0.24f + 0.26f * pol, stone) + 0.06f * big.x
                      + .062f*wm*bed.x+.079f*wp*pores.x-.07f*polish
                      + .055f*peel-.062f*patch+.047f*alignment*sweep, 0.25f, 1.f);
        extraA2 = 0.03f * (1.f - vis); q.sigma = 0.8f; metal = 0.f;
        // Dark, rough deposits absorb the grazing highlights instead of polishing
        // the road. This keeps the wheel paths visible from the low onboard lens.
        float bare=clampf(1.f+.58f*wear-.18f*patch+.17f*peel,.68f,1.35f);
        f0d=f3(lerpf(.032f*bare,.008f,deposit));
        q.edge=lerpf(.65f*bare,.12f,deposit);
        if (wet > 0.f) {  // stones and binder stand up, rolling marks and pores hold water; rubber sheds it until soaked
            relief = .60f*vis*(stone - .59f) + .26f*wm*bed.x + .46f*wp*pores.x + .48f*wc*chip.x + .30f*alignment*(sweep + resolved(foot,.063f)*crosscut + wc*stria)
                     + .45f*deposit*(1.f-wet);
            seen = .5f*vis + .5f*wc;
        }
    } break;
    case RUNOFF_: {
        // Flattened short pile, compacted around the outside of the hairpin. The
        // measured reference has light and dark panels with scuffs across the joins.
        F2 p(h.Po.x,h.Po.y);
        F2 axis(.91f*p.x+.4146f*p.y,-.4146f*p.x+.91f*p.y);
        F3 roll=gnoise(F2(axis.x*.54f,axis.y*1.56f),1414u);
        F3 pile=gnoise(p*(1.f/.182f),1415u);
        F3 rub=gnoise(F2(axis.x*8.1f,axis.y*23.1f),1416u);
        F3 thread=gnoise(F2(axis.x*71.f+pile.x,axis.y*110.f+rub.x),1417u);
        float w=resolved(foot,.182f),v=resolved(foot,.055f),u=resolved(foot,.012f);
        float worn=smooth(.19f,.51f,-.53f*roll.x-.79f*pile.x-.42f*rub.x);
        float amp=1.f+.27f*roll.x+.36f*w*pile.x+.42f*v*rub.x+.47f*u*thread.x;
        col=col*clampf(amp-.21f*worn,.49f,1.58f)*mix(f3(1.f),F3(1.14f,.95f,.92f),worn);
        N=bump(N,X,Y,.035f*w*pile.y+.073f*v*rub.y+.13f*u*thread.y,
                     .035f*w*pile.z+.073f*v*rub.z+.13f*u*thread.z);
        metal=0.f;q.edge=.12f;f0d=f3(.005f);q.sigma=.78f;
        r=clampf(.86f+.087f*roll.x+.13f*w*pile.x-.11f*worn,.64f,.98f);
        aniso=.19f;
    } break;
    case BLADE_: {
        col=col*lawnBed(h.P);
        q.trans = vmin(col, f3(.9f)) * F3(.34f,.38f,.22f);
        col=col*.70f;metal=0.f;f0d=f3(.010f);q.edge=.16f;q.sigma=.3f;
    } break;
    case TURF_: {
        // Short-cut lawn seen between the modelled stems. Clusters of curled blades
        // shadow the base, with a directional nap and sporadic dry straw tips.
        F2 t(c.x*.96f+c.y*.28f,c.y*.96f-c.x*.28f);
        F3 bed=gnoise(t*(1.f/.83f),708u),clump=gnoise(c*(1.f/.17f),709u);
        F3 scuff=gnoise(t*(1.f/.052f),710u);
        F3 leaf=gnoise(F2(t.x*106.f+clump.x,t.y*36.f+scuff.x),711u);
        float v=resolved(foot,.17f), w=resolved(foot,.052f), fine=resolved(foot,.014f);
        float cut=gnoise(F2(c.x*.28f,c.y*1.56f+.18f*bed.x),712u).x;
        float nap=clampf(1.f+.22f*cut+.27f*bed.x+.36f*v*clump.x+.53f*w*scuff.x+.51f*fine*leaf.x,.38f,1.63f);
        float straw=smooth(.18f,.57f,clump.x*.49f+.43f*bed.x+scuff.x*.49f+leaf.x*fine*.4f);
        col=col*lawnBed(h.P)*mix(f3(1.f),F3(1.58f,1.08f,1.16f),straw)*(.48f*nap);
        N=bump(N,X,Y,.112f*v*clump.y+.21f*w*scuff.y+.25f*fine*leaf.y,
                     .112f*v*clump.z+.21f*w*scuff.z+.15f*fine*leaf.z+.042f*cut);
        metal=0.f; f0d=f3(.004f);q.edge=.095f;q.sigma=.87f;
        r=clampf(.90f+.16f*v*clump.x,.69f,.99f);
    } break;
    case ROADPAINT_: {  // thick film: softened aggregate relief, glass beads, worn high spots
        const float w = 0.009f; float vis = resolved(foot, w), vf = resolved(foot, 0.0032f); F3 ra = gnoise(c * (1.f / w), 34u), rb = gnoise(c * (1.f / 0.0032f), 35u);
        N = bump(N, X, Y, 0.07f * vis * ra.y + 0.06f * vf * rb.y, 0.07f * vis * ra.z + 0.06f * vf * rb.z);
        F3 n1 = gnoise(c * (1.f / 0.35f), 31u), n2 = gnoise(c * (1.f / 0.03f), 32u);
        float v2 = resolved(foot, 0.03f), wear = smooth(0.30f, 0.46f, n1.x + 0.55f * v2 * n2.x + 0.30f * vis * ra.x + 0.12f * vf * rb.x);
        F3 old=gnoise(F2(c.x*1.87f,c.y*2.12f),3102u);
        float scuffed=smooth(.205f,.47f, .74f*n1.x+.75f*v2*n2.x+.62f*vis*ra.x+.38f*old.x);
        col = mix(col * (.915f+.12f*n1.x+.084f*old.x+.12f*v2*n2.x), F3(.055f,.055f,.057f), fmax2(.68f*wear,.72f*scuffed));
        Cell bd = cells(c * (1.f / 0.0011f), 33u); float vb = resolved(foot, 0.0011f);
        if (bd.f1 < 0.28f && wear < 0.5f) { N = bump(N, X, Y, vb * 1.2f * bd.d.x, vb * 1.2f * bd.d.y); r = lerpf(r, 0.15f, vb); }
        q.sigma = 0.4f; extraA2 = 0.01f * (1.f - vis); metal = 0.f;
        if (wet > 0.f) { relief = .55f*vis*ra.x + .20f*vf*rb.x + .35f*v2*n2.x - .30f*scuffed; seen = .5f*vis + .5f*v2; }  // worn hollows hold water
    } break;
    case PAINT_: {  // base coat with metallic flake under clearcoat
        if (metal > 0.f) {
            const float w = 0.00035f; float vis = resolved(foot, 3.f * w);
            Cell v = cells(c * (1.f / w), 41u); float a = 2.f * kPi * idRand(v.id, 1), t = 0.10f * metal * sqrtf(-logf(1.f - 0.98f * idRand(v.id, 2)));
            N = bump(N, X, Y, vis * t * cosf(a), vis * t * sinf(a));
            extraA2 = 0.0100f * metal * metal * (1.f - vis);
            col = col * (1.f + 0.25f * vis * metal * (idRand(v.id, 3) - 0.5f));
        }
        F3 o1 = gnoise(c * (1.f / 0.0045f), 42u), o2 = gnoise(c * (1.f / 0.014f), 43u);  // orange peel
        float p1 = 0.0045f * resolved(foot, 0.0045f), p2 = 0.0035f * resolved(foot, 0.014f);
        Nc = bump(Nc, X, Y, p1 * o1.y + p2 * o2.y, p1 * o1.z + p2 * o2.z);
        q.rc = 0.03f;
    } break;
    case CONCRETE_: {
        F3 a = gnoise(c * (1.f / 0.9f), 51u), b = gnoise(c * (1.f / 0.11f), 52u), d = gnoise(c * (1.f / 0.012f), 53u), g = gnoise(c * (1.f / 0.0025f), 54u);
        float vb = resolved(foot, 0.11f), vd = resolved(foot, 0.012f), vg = resolved(foot, 0.0025f);
        if (texL < 0.f) col = col * (1.f + 0.22f * a.x + 0.16f * vb * b.x + 0.14f * vd * d.x);
        // Pale compacted sand beside the back straight uses the aggregate atlas,
        // not the painted kerb response. Add long rake tracks and dragged grains
        // with a broad transition into the surrounding darker ground.
        if(texL>=0.f && m.color.x>2.07f && h.Po.y<-190.f && h.Po.x>500.f){
            float sand=smooth(190.f,288.f,-h.Po.y)*smooth(500.f,604.f,h.Po.x);
            F2 along(-.14862f*c.x-.98889f*c.y,.98889f*c.x-.14862f*c.y);
            float rake=gnoise(F2(along.x*.12f,along.y*2.44f+.065f*a.x),25117u).x;
            float tracks=gnoise(F2(along.x*.22f,along.y*8.54f+.52f*rake),25118u).x;
            col=col*mix(f3(1.f),F3(1.355f,1.32f,.96f)*(1.f+.18f*a.x+.15f*rake+.21f*tracks+.18f*vb*b.x),sand);
        }
        Cell p = cells(c * (1.f / 0.03f), 55u); float pr = 0.025f + 0.07f * idRand(p.id, 1) * idRand(p.id, 3), vp = resolved(foot, 0.006f);
        float pore = idRand(p.id, 2) < 0.35f ? (1.f - smooth(pr * 0.6f, pr, p.f1)) * vp : 0.f;
        col = col * (1.f - 0.6f * pore);
        N = bump(N, X, Y, 0.02f * vb * b.y + 0.035f * vd * d.y + 0.07f * vg * g.y - 0.4f * pore * p.d.x / pr,
                          0.02f * vb * b.z + 0.035f * vd * d.z + 0.07f * vg * g.z - 0.4f * pore * p.d.y / pr);
        q.sigma = 0.7f; r = clampf(r + 0.12f * a.x, 0.2f, 1.f); metal = 0.f;
    } break;
    case FABRIC_: {  // plain weave, 0.45 mm threads, with fibre sheen
        const bool baked = m.tex >= 0 && m.metal < -0.5f;  // opt-in: the image map already carries the knit
        const float w = 0.00045f; float px = c.x / w, py = c.y / w, ix = floorf(px), iy = floorf(py), fx = px - ix, fy = py - iy;
        bool warp = (((int)ix + (int)iy) & 1) == 0; float vis = baked ? 0.f : resolved(foot, w);
        float al = (warp ? fy : fx) * 2.f - 1.f, ac = (warp ? fx : fy) * 2.f - 1.f;
        N = bump(N, X, Y, vis * (warp ? 0.55f * ac : 0.35f * al), vis * (warp ? 0.35f * al : 0.55f * ac));
        F3 cr = gnoise(c * (1.f / 0.012f), 61u); float vc = baked ? 0.f : 0.05f * resolved(foot, 0.012f);  // slight pucker
        N = bump(N, X, Y, vc * cr.y, vc * cr.z);
        if (!baked) col = col * lerpf(0.93f, 1.f - 0.35f * ac * ac * ac * ac, vis);
        q.sheen = mix(f3(0.10f), col * 0.45f, 0.5f); q.sigma = 0.8f; r = fmax2(r, 0.55f); metal = 0.f;
    } break;
    case STEEL_: {
        if (metal <= 0.f) metal = 1.f;
        if (r > 0.08f) {  // brushed; polished parts and mirrors stay clean
            float v = resolved(foot, 0.0004f); F3 b = gnoise(F2(c.x / 0.02f, c.y / 0.00035f), 71u), g = gnoise(c * (1.f / 0.035f), 72u);
            N = bump(N, X, Y, 0.f, 0.05f * v * b.z);
            aniso = 0.45f; r = clampf(r + 0.05f * g.x + 0.05f * v * b.x, 0.05f, 1.f);
        }
    } break;
    case GLASS_: q.sheet = true; q.through = col * (1.f - metal); if (m.tex >= 0) q.through = m.color * (1.f - metal);
        col = col * metal; metal = 0.f; q.coat = 0.f; break;
    case SKIN_: { F3 g = gnoise(c * (1.f / 0.0012f), 81u); float v = 0.12f * resolved(foot, 0.0012f);
        N = bump(N, X, Y, v * g.y, v * g.z); f0d = f3(0.028f); metal = 0.f; } break;
    case LEAF_: {  // u across with midrib at 0.5, v from base to tip
        float du = fabsf(h.uv.x - 0.5f), mid = 1.f - smooth(0.012f, 0.04f, du);
        float sv = h.uv.y * 9.f - du * 5.f, fr = sv - floorf(sv), vein = (1.f - smooth(0.05f, 0.14f, fmin2(fr, 1.f - fr))) * 0.6f;
        float k = fmax2(mid, vein), vis = resolved(foot, 0.004f);
        F3 g = gnoise(c * (1.f / 0.02f), 82u);
        col = col * (1.f + 0.18f * g.x) * lerpf(1.f, 1.f + 0.45f * k, vis);
        q.trans = vmin(col, f3(0.9f)) * F3(0.40f, 0.36f, 0.14f) * (1.f - 0.4f * k * vis);  // light through the blade
        col = vmin(col, f3(0.9f)) * 0.65f; metal = 0.f;
    } break;
    case WATER_: {  // uv = wind exposure and silt, coat = slope variance of the waves, rough^4 = variance of anything finer
        float vx = dot(wo, h.Ox), vy = dot(wo, h.Oy), l = sqrtf(vx * vx + vy * vy), gx = 0.f, gy = 0.f;
        F2 view = l > 1e-4f ? F2(vx / l, vy / l) : F2(1.f, 0.f);
        extraA2 = waterRipple(F2(h.Po.x, h.Po.y), h.uv, foot, view, 1.f / fmax2(dot(q.Ng, wo), 0.015f), tr.lapTime(), m.coat, gx, gy);
        N = bump(N, h.Ox, h.Oy, gx, gy); q.coat = 0.f; metal = 0.f; f0d = f3(kWaterF0);
        F3 tint = waterTint(h.uv); col = col * tint; q.glow = m.emit * tint * waterFacing(gx, gy); q.water = 1.f;
    } break;
    default: break;
    }

    if (wet > 0.f) {
        const float soak = smooth(0.f, .30f, wet);
        const bool road = m.finish == ASPHALT_, paint = m.finish == ROADPAINT_, slab = m.finish == CONCRETE_, mat = m.finish == RUNOFF_;
        if (m.finish == TURF_ || m.finish == BLADE_) {  // grass holds drops, not a film: darker, a little glossier
            col = wetTone(col, .42f * soak); f0d = mix(f0d, f3(kWaterF0), .5f * soak); q.edge = lerpf(q.edge, .30f, soak); r = fmax2(r - .22f * soak, .45f);
        } else if ((road || paint || slab || mat) && q.Nsm.z > .8f) {
            // Water runs off kerbs and banks, sinks into sand and artificial grass, and only levels out on flat ground.
            const float flat = smooth(.9950f, .9990f, q.Nsm.z), level = (road ? 0.f : paint ? -.20f : -.75f) - .30f * (1.f - flat);
            const Film w = wetFilm(F2(h.Po.x, h.Po.y), foot, wet, relief, seen, level, road || paint ? flat : 0.f, lerpf(.075f, paint ? .026f : .032f, wet), 1.f / fmax2(dot(q.Ng, wo), .02f), tr.lapTime());
            const float in = fmax2(soak * (paint ? .30f : .92f), w.cover);
            col = wetTone(col, in) * mix(f3(1.f), F3(.86f, .89f, .87f), w.pool);
            // Below the film the grain is nearly index-matched. Bare stones only carry a damp skin.
            r = lerpf(r, fmax2(r - .30f, .36f), soak * (1.f - w.cover));
            f0d = mix(f0d, f3(.0035f), w.cover); q.edge = lerpf(q.edge, .08f, w.cover);
            q.film = true; q.coat = w.cover; q.rc = sqrtf(sqrtf(w.a2));
            Nc = unit(q.Nsm + (N - q.Nsm) * (lerpf(.18f, .07f, wet) * (1.f - w.pool)));
            Nc = bump(Nc, h.Ox, h.Oy, w.sx, w.sy);
        } else if (m.finish == RUBBER_) {  // thrown-off water leaves a broken skin and small beads
            const float v = resolved(foot, .0042f); const Cell d = cells(c * (1.f / .0042f), 30122u);
            const float size = .15f + .20f * idRand(d.id, 5), skin = smooth(-.10f, .38f, gnoise(c * (1.f / .019f), 30120u).x + .5f * gnoise(c * (1.f / .006f), 30121u).x * v);
            const bool bead = idRand(d.id, 6) < .34f * wet && d.f1 < size;
            q.film = true; q.coat = .38f * wet * wet * skin; q.rc = .40f;
            if (bead) { q.coat = lerpf(q.coat, 1.f, v); q.rc = lerpf(.40f, .22f, v); Nc = bump(Nc, X, Y, -.70f * v * d.d.x / size, -.70f * v * d.d.y / size); }
        }
    }

    col = vmin(vmax(col, f3(0.f)), f3(0.98f));
    r = clampf(sqrtf(sqrtf(r * r * r * r + extraA2)), 0.02f, 1.f);
    r = fmax2(r, extraRough); q.rc = fmax2(q.rc, extraRough);
    q.rough = r; q.ac = fmax2(q.rc * q.rc, 0.0005f);
    float a = fmax2(r * r, 0.0005f), asp = sqrtf(1.f - 0.9f * aniso);
    q.ax = fmax2(a * asp, 0.0005f); q.ay = fmin2(a / asp, 1.f);
    q.f0 = mix(f0d, col, metal); q.diff = col * (1.f - metal);

    q.N = bend(N, q.Ng, wo); q.Nc = q.coat > 0.f ? bend(Nc, q.Ng, wo) : q.N;
    F3 t = Tdir - q.N * dot(q.N, Tdir);
    if (dot(t, t) > 1e-6f) { q.T = unit(t); q.B = cross(q.N, q.T); } else basis(q.N, q.T, q.B);

    // View-dependent energy split.
    float mu = fmax2(dot(q.N, wo), 0.02f), muc = fmax2(dot(q.Nc, wo), 0.02f), Ec, Bc;
    ggxAlbedo(mu, lobeRough(q, wo), q.Eo, q.Bo); q.Bo *= q.edge; ggxAlbedo(muc, q.rc, Ec, Bc);
    q.Eco = q.film ? q.coat * waterFresnel(sqrtf(muc * muc + 0.6f * q.ac * q.ac)) : q.coat * (0.04f * (Ec - Bc) + Bc); q.ms = (1.f - q.Eo) / q.Eo;
    F3 es = q.f0 * (q.Eo - q.Bo) + f3(q.Bo); if (q.sheet) es = schlick(f3(0.04f), mu, true);
    q.trans = q.trans * (1.f - lum(es));
    float base = 1.f - q.Eco, wS = base * lum(es * (f3(1.f) + q.f0 * q.ms)), wD = base * (1.f - lum(es)) * lum(q.diff) + lum(q.sheen) * 0.5f;
    float wT = base * lum(q.trans), wC = q.Eco, wG = q.sheet ? (1.f - schlick(f3(0.04f), fabsf(dot(q.Ng, wo)), true).x) * lum(q.through) : 0.f;
    if (wS > 0.f) wS = fmax2(wS, q.sheet ? 0.25f : 0.04f);  // sheets mirror very bright emitters
    if (wC > 0.f) wC = fmax2(q.film ? 2.f * wC : wC, 0.04f);  // a film's mirror image carries the detail
    if (q.water > 0.f) {  // the mirror image carries the detail, so it gets most of the samples
        float R = waterFresnel(sqrtf(mu * mu + 0.6f * a * a));  // mean over the waves, fitted to this lobe; at or just above it
        q.water = 1.f - R; q.glow = q.glow * (q.water / (1.f - kWaterF0)); wD = q.water * lum(q.diff); wS = fmax2(6.f * R, wD);
    }
    float sum = wS + wD + wT + wC + wG;
    if (!(sum > 0.f)) { wS = 1.f; wD = wT = wC = wG = 0.f; sum = 1.f; }
    q.pDiff = wD / sum; q.pSpec = wS / sum; q.pCoat = wC / sum; q.pTrans = wT / sum; q.pThrough = wG / sum;
    return q;
}

// ---------------------------------------------------------------- BSDF evaluation and sampling
SH_FN float eonAlbedo(float mu, float r) {  // energy-preserving Oren-Nayar, Portsmouth et al. 2024
    float m = 1.f - mu, g = m * (0.0571085289f + m * (0.491881867f + m * (-0.332181442f + m * 0.0714429953f)));
    return (1.f + r * g) / (1.f + 0.287793409f * r);
}
SH_FN F3 eonDiffuse(F3 rho, float r, float ci, float co, float dio) {
    float s = dio - ci * co, st = s > 0.f ? s / fmax2(fmax2(ci, co), 1e-4f) : s;
    float AF = 1.f / (1.f + 0.287793409f * r), avg = AF * (1.f + 0.0724882111f * r);
    F3 f = rho * (kInvPi * AF * (1.f + r * st));
    F3 k(rho.x * rho.x * avg / (1.f - rho.x * (1.f - avg)), rho.y * rho.y * avg / (1.f - rho.y * (1.f - avg)), rho.z * rho.z * avg / (1.f - rho.z * (1.f - avg)));
    float e = fmax2(1.f - eonAlbedo(co, r), 1e-7f) * fmax2(1.f - eonAlbedo(ci, r), 1e-7f) / fmax2(1.f - avg, 1e-7f);
    return r > 0.f ? f + k * (kInvPi * e) : rho * kInvPi;
}
// Returns f * |cos| for all non-delta lobes and the matching solid-angle pdf.
SH_FN F3 evalBsdf(const Surface& q, F3 wo, F3 wi, float& pdf) {
    pdf = 0.f; F3 f = f3(0.f);
    float gi = dot(q.Ng, wi), ci = dot(q.N, wi), co = dot(q.N, wo);
    if (gi <= 0.f) {  // diffuse transmission
        if (ci >= 0.f || q.pTrans <= 0.f) return f;
        pdf = q.pTrans * -ci * kInvPi; return q.trans * ((1.f - q.Eco) * -ci * kInvPi);
    }
    if (co <= 0.f) return f;
    if (q.water > 0.f) {  // Beckmann slopes: wind waves are close to Gaussian, and GGX tails would put a halo round every lamp
        if (ci <= 0.f) return f;
        F3 h = unit(wo + wi); float hn = dot(q.N, h), a2 = q.ax * q.ax; if (hn <= 0.f) return f;
        float t2 = fmax2(1.f - hn * hn, 0.f) / (hn * hn), k = 1.f + t2 / a2, n = 1.f / (kPi * a2 * hn * hn * hn * hn);
        float D = n * expf(-t2 / a2) / (1.f + beckmannLambda(co, a2) + beckmannLambda(ci, a2));
        float G1 = 0.5f * (1.f + sqrtf(1.f + a2 * fmax2(1.f - co * co, 0.f) / (co * co)));  // GGX of the same width drives the sampling
        pdf = q.pSpec * n / (k * k * G1 * 4.f * co) + q.pDiff * ci * kInvPi;
        return f3(waterFresnel(dot(wo, h)) * D / (4.f * co)) + q.diff * (q.water * (1.f - waterFresnel(ci)) * ci * kInvPi);
    }
    // Softens the terminator where interpolated normals disagree with coarse facets (Chiang et al. 2019).
    float cs = dot(q.Nsm, wi), g = cs > 0.f ? fmin2(1.f, gi / fmax2(cs * dot(q.Ng, q.Nsm), 1e-4f)) : 0.f, term = g * (g * (1.f - g) + 1.f);
    float Tc = 1.f - q.Eco;
    if (q.coat > 0.f) {
        float cci = dot(q.Nc, wi), cco = dot(q.Nc, wo);
        if (q.film) {
            if (cci > 0.f && cco > 0.f) {  // same lobe as WATER: Beckmann slopes, sampled with a GGX of equal width
                F3 hw = unit(wo + wi); float hn = fmax2(dot(q.Nc, hw), 1e-4f), a2 = q.ac * q.ac, t2 = fmax2(1.f - hn * hn, 0.f) / (hn * hn), k = 1.f + t2 / a2;
                float n = 1.f / (kPi * a2 * hn * hn * hn * hn), G1 = 0.5f * (1.f + sqrtf(1.f + a2 * fmax2(1.f - cco * cco, 0.f) / (cco * cco)));
                f = f + f3(q.coat * waterFresnel(dot(wo, hw)) * n * expf(-t2 / a2) / ((1.f + beckmannLambda(cco, a2) + beckmannLambda(cci, a2)) * 4.f * cco));
                pdf += q.pCoat * n / (k * k * G1 * 4.f * cco); Tc *= 1.f - q.coat * waterFresnel(cci);
            }
        } else if (cci > 0.f && cco > 0.f) {
            F3 hw = unit(wo + wi); float hn = dot(q.Nc, hw); F3 hp = hw - q.Nc * hn; float a2 = q.ac * q.ac;
            float k = dot(hp, hp) / a2 + hn * hn, D = 1.f / (kPi * a2 * k * k);
            float lo = 0.5f * (sqrtf(1.f + a2 * fmax2(1.f - cco * cco, 0.f) / (cco * cco)) - 1.f), li = 0.5f * (sqrtf(1.f + a2 * fmax2(1.f - cci * cci, 0.f) / (cci * cci)) - 1.f);
            float F = q.coat * (0.04f + 0.96f * pow5(1.f - sat(dot(wo, hw))));
            f = f + f3(D * F / ((1.f + lo + li) * 4.f * cco)); pdf += q.pCoat * D / ((1.f + lo) * 4.f * cco);
            float Ei, Bi; ggxAlbedo(cci, q.rc, Ei, Bi); Tc *= 1.f - q.coat * (0.04f * (Ei - Bi) + Bi);
        }
    }
    if (ci <= 0.f) return f;
    F3 lo(dot(q.T, wo), dot(q.B, wo), co), li(dot(q.T, wi), dot(q.B, wi), ci), h = unit(lo + li);
    float D = ggxD(h, q.ax, q.ay), Lo = ggxLambda(lo, q.ax, q.ay), Li = ggxLambda(li, q.ax, q.ay);
    F3 F = q.sheet ? schlick(q.f0, dot(lo, h), true) : q.f0 + (f3(1.f) - q.f0) * (q.edge * pow5(1.f - sat(dot(lo, h)))), ms = f3(1.f) + q.f0 * q.ms;
    f = f + F * ms * (Tc * D / ((1.f + Lo + Li) * 4.f * co)); pdf += q.pSpec * D / ((1.f + Lo) * 4.f * co);
    if (q.pDiff > 0.f) {
        float Ei, Bi; ggxAlbedo(ci, lobeRough(q, wi), Ei, Bi); Bi *= q.edge;
        float s0 = lum(q.f0), ko, ki, kn;
        if (q.sheet) { ko = 1.f - schlick(f3(0.04f), co, true).x; ki = 1.f - schlick(f3(0.04f), ci, true).x; kn = 1.f; }
        else { ko = 1.f - (s0 * (q.Eo - q.Bo) + q.Bo); ki = 1.f - (s0 * (Ei - Bi) + Bi); kn = 1.f / fmax2(1.f - ggxAlbedoAvg(s0, q.rough, q.edge), 0.05f); }
        F3 d = eonDiffuse(q.diff, q.sigma, ci, co, dot(wo, wi)) * (ko * ki * kn);
        if (maxc(q.sheen) > 0.f) {  // Charlie sheen, Estevez and Kulla 2017
            float st = safeSqrt(1.f - h.z * h.z), inv = 1.f / q.sheenR, Ds = (2.f + inv) * powf(st, inv) * 0.5f * kInvPi;
            d = d * (1.f - 0.5f * maxc(q.sheen)) + q.sheen * (Ds / (4.f * (ci + co - ci * co)));
        }
        f = f + d * (Tc * ci * term); pdf += q.pDiff * ci * kInvPi;
    }
    return f;
}
struct BsdfSample { F3 wi, weight; float pdf, alpha; bool through; };
SH_FN bool sampleBsdf(const Surface& q, F3 wo, float uLobe, F2 u, BsdfSample& o) {
    o.through = false; float x = uLobe;
    if (x < q.pThrough) {
        o.wi = -wo; o.through = true; o.pdf = 0.f; o.alpha = 0.f;
        o.weight = q.through * ((1.f - schlick(f3(0.04f), fabsf(dot(q.Ng, wo)), true).x) / q.pThrough); return true;
    }
    x -= q.pThrough;
    if (x < q.pCoat) {
        F3 t, b; basis(q.Nc, t, b);
        F3 h = ggxSampleH(F3(dot(t, wo), dot(b, wo), dot(q.Nc, wo)), q.ac, q.ac, u), hw = t * h.x + b * h.y + q.Nc * h.z;
        o.wi = unit(hw * (2.f * dot(wo, hw)) - wo); o.alpha = q.ac;
    } else if (x - q.pCoat < q.pSpec) {
        F3 h = ggxSampleH(F3(dot(q.T, wo), dot(q.B, wo), dot(q.N, wo)), q.ax, q.ay, u), hw = q.T * h.x + q.B * h.y + q.N * h.z;
        o.wi = unit(hw * (2.f * dot(wo, hw)) - wo); o.alpha = sqrtf(q.ax * q.ay);
    } else {
        F3 c = cosineHemisphere(u); if (x - q.pCoat - q.pSpec >= q.pDiff && q.pTrans > 0.f) c.z = -c.z;
        o.wi = unit(q.T * c.x + q.B * c.y + q.N * c.z); o.alpha = 1.f;
    }
    F3 f = evalBsdf(q, wo, o.wi, o.pdf);
    if (!(o.pdf > 1e-12f)) return false;
    o.weight = f * (1.f / o.pdf); return finite3(o.weight) && maxc(o.weight) > 0.f;
}

// ---------------------------------------------------------------- many-light selection (light BVH, Conty and Kulla 2018)
SH_FN float cosSub(float sa, float ca, float sb, float cb) { return ca > cb ? 1.f : ca * cb + sa * sb; }  // cos(max(0,a-b))
SH_FN float sinSub(float sa, float ca, float sb, float cb) { return ca > cb ? 0.f : sa * cb - ca * sb; }
SH_FN float importance(const LightNode& n, F3 P, F3 N, bool twoSided) {
    F3 c = (n.lo + n.hi) * 0.5f, e = n.hi - n.lo, d = c - P; float r2 = 0.25f * dot(e, e), d2 = dot(d, d);
    float inv = 1.f / sqrtf(fmax2(d2, 1e-12f)); F3 wi = d * inv;
    float sb, cb; if (d2 <= r2 * 1.0001f) { sb = 0.f; cb = -1.f; } else { float s2 = r2 / d2; sb = sqrtf(s2); cb = safeSqrt(1.f - s2); }
    float cw = clampf(-dot(n.w, wi), -1.f, 1.f), sw = safeSqrt(1.f - cw * cw), so = safeSqrt(1.f - n.cosO * n.cosO);
    float cx = cosSub(sw, cw, so, n.cosO), sx = sinSub(sw, cw, so, n.cosO), cp = cosSub(sx, cx, sb, cb);
    if (cp <= n.cosE) return 0.f;
    float ci = clampf(dot(N, wi), -1.f, 1.f); if (twoSided) ci = fabsf(ci);
    float cn = cosSub(safeSqrt(1.f - ci * ci), ci, sb, cb); if (cn <= 0.f) return 0.f;
    return n.phi * cp * cn / fmax2(d2, fmax2(r2, 1e-6f));
}
// Narrow reflection seen from the shading point. a2 = 0 keeps the plain estimate above.
struct Lobe { F3 N, wo; float a2, rho; };
SH_FN Lobe noLobe() { Lobe g; g.N = g.wo = F3(0, 0, 1); g.a2 = g.rho = 0.f; return g; }
// On water a lamp matters only if some wave can mirror it. Weighs each node by the whole reflectance toward it: the best
// Beckmann and Fresnel values anywhere inside its bounding sphere, plus the body colour, which keeps every lamp possible.
SH_FN float importance(const LightNode& n, F3 P, F3 N, bool twoSided, const Lobe& g) {
    if (!(g.a2 > 0.f)) return importance(n, P, N, twoSided);
    F3 c = (n.lo + n.hi) * 0.5f, e = n.hi - n.lo, d = c - P; float r2 = 0.25f * dot(e, e), d2 = dot(d, d);
    float inv = 1.f / sqrtf(fmax2(d2, 1e-12f)); F3 wi = d * inv;
    float sb, cb; if (d2 <= r2 * 1.0001f) { sb = 0.f; cb = -1.f; } else { float s2 = r2 / d2; sb = sqrtf(s2); cb = safeSqrt(1.f - s2); }
    float cw = clampf(-dot(n.w, wi), -1.f, 1.f), sw = safeSqrt(1.f - cw * cw), so = safeSqrt(1.f - n.cosO * n.cosO);
    float cx = cosSub(sw, cw, so, n.cosO), sx = sinSub(sw, cw, so, n.cosO), cp = cosSub(sx, cx, sb, cb);
    if (cp <= n.cosE) return 0.f;
    float ci = clampf(dot(N, wi), -1.f, 1.f), cn = cosSub(safeSqrt(1.f - ci * ci), ci, sb, cb); if (cn <= 0.f) return 0.f;
    float peak = 1.f, F = 0.25f;
    if (cb > 0.5f) {
        F3 v = g.wo + wi; float l = len(v), hn = dot(g.N, v) / fmax2(l, 1e-6f), woh = 0.5f * l, half = 0.61f * sb;  // half the cluster's angular radius, rounded up
        float th = fmax2(acosf(clampf(hn, -1.f, 1.f)) - half / fmax2(woh, 0.02f), 0.f);
        peak = expf(-th * th / g.a2); F = kWaterF0 + (1.f - kWaterF0) * pow5(1.f - sat(woh - half));
    }
    return n.phi * cp / fmax2(d2, fmax2(r2, 1e-6f)) * (F * peak / (4.f * g.a2 * fmax2(dot(g.N, g.wo), 0.02f)) + g.rho * cn);
}
SH_FN int pickLight(const World& w, F3 P, F3 N, bool twoSided, float u, float& pmf, const Lobe& g = noLobe()) {
    pmf = 0.f; if (w.nNodes <= 0) return -1;
    int i = 0; float p = 1.f;
    if (w.nodes[0].right < 0 && importance(w.nodes[0], P, N, twoSided, g) <= 0.f) return -1;
    for (int k = 0; k < 64; ++k) {
        const LightNode& n = w.nodes[i]; if (n.right < 0) { pmf = p; return n.light; }
        float a = importance(w.nodes[i + 1], P, N, twoSided, g), b = importance(w.nodes[n.right], P, N, twoSided, g), s = a + b;
        if (!(s > 0.f)) return -1;
        float pa = a / s;
        if (u < pa) { i = i + 1; p *= pa; u = fmin2(u / pa, 0.99999994f); }
        else { i = n.right; p *= 1.f - pa; u = fmin2((u - pa) / fmax2(1.f - pa, 1e-12f), 0.99999994f); }
    }
    return -1;
}
SH_FN float lightPmf(const World& w, int light, F3 P, F3 N, bool twoSided, const Lobe& g = noLobe()) {
    if (light < 0 || light >= w.nLights || w.nNodes <= 0) return 0.f;
    uint32_t bits = w.trails[light]; int i = 0; float p = 1.f;
    if (w.nodes[0].right < 0) return importance(w.nodes[0], P, N, twoSided, g) > 0.f ? 1.f : 0.f;
    for (int k = 0; k < 64; ++k) {
        const LightNode& n = w.nodes[i]; if (n.right < 0) return p;
        float a = importance(w.nodes[i + 1], P, N, twoSided, g), b = importance(w.nodes[n.right], P, N, twoSided, g), s = a + b;
        if (!(s > 0.f)) return 0.f;
        float pa = a / s; if (bits & 1u) { p *= 1.f - pa; i = n.right; } else { p *= pa; i = i + 1; }
        if (p <= 0.f) return 0.f;
        bits >>= 1;
    }
    return 0.f;
}
// Spherical rectangle (Urena et al. 2013) for large nearby panels, area sampling for the rest.
struct RectView { F3 X, Y, Z, d; float x0, y0, x1, y1, z0, S, k, b0, b1; bool spherical; };
SH_FN RectView viewRect(const AreaLight& l, F3 P) {
    RectView r; float lu = len(l.u), lv = len(l.v); r.X = l.u / fmax2(lu, 1e-9f); r.Y = l.v / fmax2(lv, 1e-9f); r.Z = cross(r.X, r.Y);
    r.d = l.p - l.u - l.v - P; r.S = 0.f; r.spherical = false;
    F3 c = l.p - P; if (dot(c, c) > 36.f * (lu * lu + lv * lv) || fabsf(dot(r.X, r.Y)) > 1e-3f) return r;
    r.x0 = dot(r.d, r.X); r.y0 = dot(r.d, r.Y); r.z0 = dot(r.d, r.Z); if (r.z0 > 0.f) { r.z0 = -r.z0; r.Z = -r.Z; }
    r.x1 = r.x0 + 2.f * lu; r.y1 = r.y0 + 2.f * lv; if (r.z0 > -1e-4f) return r;
    float z2 = r.z0 * r.z0;
    float n0 = -r.y0 / sqrtf(z2 + r.y0 * r.y0), n1 = r.x1 / sqrtf(z2 + r.x1 * r.x1), n2 = r.y1 / sqrtf(z2 + r.y1 * r.y1), n3 = -r.x0 / sqrtf(z2 + r.x0 * r.x0);
    float g0 = acosf(clampf(-n0 * n1, -1.f, 1.f)), g1 = acosf(clampf(-n1 * n2, -1.f, 1.f)), g2 = acosf(clampf(-n2 * n3, -1.f, 1.f)), g3 = acosf(clampf(-n3 * n0, -1.f, 1.f));
    r.b0 = n0; r.b1 = n2; r.k = 2.f * kPi - g2 - g3; r.S = g0 + g1 - r.k; r.spherical = r.S > 0.02f && r.S < 6.2f;
    return r;
}
SH_FN float rectPdf(const AreaLight& l, const RectView& r, float dist2, float cosL) {
    return r.spherical ? 1.f / r.S : dist2 / fmax2(cosL * 4.f * len(cross(l.u, l.v)), 1e-12f);
}
SH_FN F3 sampleRect(const AreaLight& l, const RectView& r, F2 u) {  // offset from P to the light point
    if (!r.spherical) return l.u * (2.f * u.x) + l.v * (2.f * u.y) + r.d;
    float au = u.x * r.S + r.k, sn = sinf(au), fu = (cosf(au) * r.b0 - r.b1) / (fabsf(sn) > 1e-7f ? sn : 1e-7f);
    float cu = clampf(copysignf(1.f / sqrtf(fu * fu + r.b0 * r.b0), fu), -1.f, 1.f);
    float xu = clampf(-(cu * r.z0) / fmax2(safeSqrt(1.f - cu * cu), 1e-7f), r.x0, r.x1), dd = sqrtf(xu * xu + r.z0 * r.z0);
    float h0 = r.y0 / sqrtf(dd * dd + r.y0 * r.y0), h1 = r.y1 / sqrtf(dd * dd + r.y1 * r.y1), hv = h0 + u.y * (h1 - h0), h2 = hv * hv;
    float yv = h2 < 1.f - 1e-6f ? clampf(hv * dd / sqrtf(1.f - h2), r.y0, r.y1) : r.y1;
    return r.X * xu + r.Y * yv + r.Z * r.z0;
}

// ---------------------------------------------------------------- environment and output
SH_FN F3 sky(const World& w, F3 d) {
    float t = sat(d.z); return mix(w.skyHorizon, w.skyZenith, 1.f - (1.f - t) * (1.f - t) * (1.f - t));
}
SH_FN F3 tonemap(F3 c, float exposure) {  // AgX fit by B. Wrensch; result is display-encoded 0-1
    c = vmax(c * exposure, f3(0.f));
    F3 a(0.842479062f * c.x + 0.0784336f * c.y + 0.0792237451f * c.z, 0.0423282423f * c.x + 0.878468636f * c.y + 0.0791661275f * c.z, 0.0423756549f * c.x + 0.0784336f * c.y + 0.879142974f * c.z);
    float v[3] = {a.x, a.y, a.z};
    for (int i = 0; i < 3; ++i) {
        float x = sat((log2f(fmax2(v[i], 1e-10f)) + 12.47393f) / 16.5f), x2 = x * x, x4 = x2 * x2;
        v[i] = 15.5f * x4 * x2 - 40.14f * x4 * x + 31.96f * x4 - 6.868f * x2 * x + 0.4298f * x2 + 0.1191f * x - 0.00232f;
    }
    float l = 0.2126f * v[0] + 0.7152f * v[1] + 0.0722f * v[2];
    for (int i = 0; i < 3; ++i) { v[i] = powf(fmax2(v[i], 0.f), 1.12f); v[i] = l + 1.12f * (v[i] - l); }  // mild contrast and chroma
    return F3(sat(1.19687900f * v[0] - 0.0980208811f * v[1] - 0.0990297441f * v[2]), sat(-0.0528968518f * v[0] + 1.15190313f * v[1] - 0.0989611768f * v[2]),
              sat(-0.0529716355f * v[0] - 0.0980434501f * v[1] + 1.15107367f * v[2]));
}
SH_FN float misWeight(float a, float b) { if (!(a > 0.f)) return 0.f; float r = b / a; return 1.f / (1.f + r * r); }
SH_FN F3 offsetRay(F3 P, F3 Ng, F3 d) {
    float e = 2e-4f + 4e-7f * fmax2(fabsf(P.x), fmax2(fabsf(P.y), fabsf(P.z))); return P + Ng * (dot(Ng, d) > 0.f ? e : -e);
}

// Photometric spread of the raceway floodlights, with residual side illumination
// from reflector scatter. Keep both light-sampling and BSDF-sampling paths consistent.
SH_FN float beam(const AreaLight& l, float cosine) {
    if(maxc(l.e)<700.f)return 1.f;
    const float q=sat(cosine),q2=q*q,q4=q2*q2;
    return .065f+1.40f*q4*q4;
}
// ---------------------------------------------------------------- path integrator
template <class Tr>
SH_FN PathOut tracePath(const World& w, Tr& tr, F3 o, F3 d, float spread, Sampler& s) {
    PathOut out; out.L = f3(0.f); out.albedo = f3(0.f); out.normal = f3(0.f); out.P = o; out.depth = 1e16f;
    F3 beta = f3(1.f), pP = o, pN = f3(0.f); float pPdf = 0.f, cone = 0.f, blur = 0.f, travelled = 0.f;
    bool camera = true, guide = false, sharp = true, pTwo = false; int bounce = 0; Lobe pLobe = noLobe();
    for (int seg = 0; seg < 32; ++seg) {
        Hit h; bool hit = tr.closest(o, d, 0.f, 1e16f, h), glint = false; F3 add = f3(0.f);
        if (camera) {
            // Path length is capped at the edge of the lit circuit, or at the
            // height of the light banks for a ray that leaves the bowl upwards.
            // Using the individual sample, including misses, avoids depth seams
            // on rail wires and car edges. Camera glass adds no second layer.
            float reach=fmin2(1140.f,29.f/fmax2(.005f,d.z));
            float a0=fmax2(fmin2(reach,travelled)-SH_AIR_START,0.f);
            float a1=fmax2((hit?fmin2(reach,travelled+h.t):reach)-SH_AIR_START,0.f);
            float T=expf(-SH_AIR_BETA*(a1-a0));
            if(T<1.f){
                // The lamp banks point down. Light scattered back from the
                // lit tarmac is much stronger than from the air above it.
                // Extinction remains path-based; a clear view into the sky does
                // not sample the irradiance at road level along its whole ray.
                float towardSky=smooth(-.026f,.033f,d.z);
                float altitude=o.z+d.z*(.5f*(a1+a0)+SH_AIR_START-travelled);
                float above=smooth(12.f,25.f,altitude);
                float fill=lerpf(1.f,.14f,towardSky*above)+.095f*above*smooth(.001f,.042f,d.z);
                out.L=out.L+beta*F3(.102f,.108f,.102f)*((1.f-T)*fill);beta=beta*T;
            }
        }
        if (!hit) add = beta * sky(w, d);
        else {
            const Material& m = w.mats[h.mat]; cone += spread * h.t;
            travelled += h.t;
            if (m.finish != WATER_ && maxc(m.emit) > 0.f && (h.light < 0 || dot(h.Ng, d) < 0.f)) {
                float wt = 1.f;
                if (!camera && h.light >= 0 && w.mode != MODE_BSDF_ONLY) {
                    const AreaLight& l = w.lights[h.light]; F3 e = h.P - pP; float d2 = dot(e, e);
                    float pl = lightPmf(w, h.light, pP, pN, pTwo, pLobe) * rectPdf(l, viewRect(l, pP), d2, fabsf(dot(h.Ng, d)));
                    wt = w.mode == MODE_LIGHT_ONLY ? (pl > 0.f ? 0.f : 1.f) : misWeight(pPdf, pl);
                }
                if(!camera&&h.light>=0)wt*=beam(w.lights[h.light],-dot(h.Ng,d));
                add = beta * m.emit * wt; glint = bounce == 1 && pLobe.a2 > 0.f && h.light >= 0;  // lamp mirrored by water
            }
        }
        if (bounce > 0 && !sharp && !glint && w.clampIndirect > 0.f) { float l = lum(add); if (l > w.clampIndirect) add = add * (w.clampIndirect / l); }
        if (finite3(add)) out.L = out.L + add;
        if (!hit) { if (!guide) { out.albedo = vmin(sky(w, d), f3(1.f)); out.normal = -d; } break; }

        const Material& m = w.mats[h.mat]; F3 wo = -d;
        Surface q = prepare(m, h, wo, cone, w.regularize * blur, tr, s, w.wetness);
        Lobe lobe = noLobe();
        if (q.water > 0.f) {
            lobe.N = q.N; lobe.wo = wo; lobe.a2 = q.ax * q.ax; lobe.rho = fmax2(lum(q.diff), 0.01f);
            F3 up = beta * q.glow; if (finite3(up)) out.L = out.L + up;
        } else if (q.film && q.coat > 0.02f) {  // same light choice as on water, with the ground's own scattering per unit of film
            lobe.N = q.Nc; lobe.wo = wo; lobe.a2 = q.ac * q.ac; lobe.rho = (lum(q.diff) + 0.02f) / q.coat;
        }
        BsdfSample b; float uL = s.next(); F2 uB = s.next2(); float uP = s.next(); F2 uR = s.next2(); float uRR = s.next();
        bool lastBounce = bounce >= w.maxDepth;
        if (!guide && !(q.pThrough > 0.5f)) {
            guide = true; out.P = h.P; out.depth = travelled; out.normal = q.N;
            F3 es = q.water > 0.f ? f3(1.f - q.water) : q.f0 * (q.Eo - q.Bo) + f3(q.Bo);
            if (q.film) { es = es * (1.f - q.Eco) + f3(q.Eco); }
            out.albedo = m.finish != WATER_ && maxc(m.emit) > 0.f ? vmin(m.emit, f3(1.f)) : vmin(q.diff + es + q.trans + q.through + q.glow, f3(1.f));
        }
        if (!lastBounce && w.nLights > 0 && w.mode != MODE_BSDF_ONLY && q.pThrough < 0.9999f) {
            bool two = q.pTrans > 0.f; float pmf; int li = pickLight(w, h.P, q.Ng, two, uP, pmf, lobe);
            if (li >= 0 && pmf > 0.f) {
                const AreaLight& l = w.lights[li]; RectView rv = viewRect(l, h.P); F3 e = sampleRect(l, rv, uR); float d2 = dot(e, e), dist = sqrtf(d2);
                F3 wi = e / fmax2(dist, 1e-9f); float cl = -dot(unit(cross(l.u, l.v)), wi);
                if (cl > 1e-6f && dist > 1e-4f) {
                    float pb, pl = pmf * rectPdf(l, rv, d2, cl); F3 f = evalBsdf(q, wo, wi, pb);
                    if (maxc(f) > 0.f && pl > 0.f) {
                        F3 vis = tr.visible(offsetRay(h.P, q.Ng, wi), wi, dist * 0.9995f - 5e-4f);
                        F3 c = beta * f * vis * l.e * (beam(l,cl)*(w.mode == MODE_LIGHT_ONLY ? 1.f : misWeight(pl, pb)) / pl);
                        if ((bounce > 0 || !sharp) && w.clampIndirect > 0.f) { float y = lum(c); if (y > w.clampIndirect) c = c * (w.clampIndirect / y); }
                        if (finite3(c)) out.L = out.L + c;
                    }
                }
            }
        }
        if (!sampleBsdf(q, wo, uL, uB, b)) break;
        beta = beta * b.weight; o = offsetRay(h.P, q.Ng, b.wi); d = b.wi;
        if (b.through) continue;  // direction unchanged: keep the previous vertex for light weighting
        if (lastBounce) break;
        camera = false; pP = h.P; pN = q.Ng; pPdf = b.pdf; pTwo = q.pTrans > 0.f; pLobe = lobe; ++bounce;
        if (b.alpha > 0.02f) sharp = false;
        blur = fmax2(blur, sqrtf(b.alpha)); spread = fmin2(spread + 0.5f * b.alpha, 0.5f);
        if (bounce > 2) { float p = clampf(maxc(beta), 0.05f, 0.95f); if (uRR >= p) break; beta = beta * (1.f / p); }
        if (!(maxc(beta) > 0.f)) break;
    }
    return out;
}
}  // namespace sh
