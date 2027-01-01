// OptiX 9 device programs: camera, tracing, hit reconstruction, film resolve and display transform.
// The path integrator, BSDFs and light sampling come from shading.cuh and are inlined into raygen.
#include <optix.h>
#include "optix_shared.h"

#ifndef APEX_SER
#define APEX_SER 0  // shader execution reordering, opt-in at build time
#endif

extern "C" {
__constant__ rt::Params params;
}

using sh::F2;
using sh::F3;
#define FN static __forceinline__ __device__

namespace {

FN F3 f3(float x, float y, float z) { F3 r; r.x = x; r.y = y; r.z = z; return r; }
FN F3 f3(const float* p) { return f3(p[0], p[1], p[2]); }
FN F2 f2(float x, float y) { F2 r; r.x = x; r.y = y; return r; }
FN F3 lerp3(const float a[2][3], float t) {
    return f3(a[0][0] + (a[1][0] - a[0][0]) * t, a[0][1] + (a[1][1] - a[0][1]) * t, a[0][2] + (a[1][2] - a[0][2]) * t);
}
FN F3 mad(F3 a, float s, F3 b) { return f3(a.x * s + b.x, a.y * s + b.y, a.z * s + b.z); }
FN F3 sub3(F3 a, F3 b) { return f3(a.x - b.x, a.y - b.y, a.z - b.z); }
FN float dot3(F3 a, F3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
FN F3 cross3(F3 a, F3 b) { return f3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x); }
FN F3 scale3(F3 a, float s) { return f3(a.x * s, a.y * s, a.z * s); }
FN F3 norm3(F3 a) {
    float l = dot3(a, a);
    return l > 0 ? scale3(a, 1.f / sqrtf(l)) : f3(0, 0, 1);
}

struct M34 { float m[12]; };
FN M34 instanceMatrix(const rt::InstData& in, float time) {
    M34 r;
    if (!in.moving) {
        for (int i = 0; i < 12; i++) r.m[i] = in.o2w[0][i];
    } else {
        for (int i = 0; i < 12; i++) r.m[i] = in.o2w[0][i] + (in.o2w[1][i] - in.o2w[0][i]) * time;
    }
    return r;
}
FN F3 xfPoint(const M34& a, F3 p) {
    return f3(a.m[0] * p.x + a.m[1] * p.y + a.m[2] * p.z + a.m[3], a.m[4] * p.x + a.m[5] * p.y + a.m[6] * p.z + a.m[7],
              a.m[8] * p.x + a.m[9] * p.y + a.m[10] * p.z + a.m[11]);
}
FN F3 xfVector(const M34& a, F3 p) {
    return f3(a.m[0] * p.x + a.m[1] * p.y + a.m[2] * p.z, a.m[4] * p.x + a.m[5] * p.y + a.m[6] * p.z,
              a.m[8] * p.x + a.m[9] * p.y + a.m[10] * p.z);
}
// Cofactor matrix: correct for any affine transform, including mirrored instances.
FN F3 xfNormal(const M34& a, F3 n) {
    F3 r0 = f3(a.m[0], a.m[1], a.m[2]), r1 = f3(a.m[4], a.m[5], a.m[6]), r2 = f3(a.m[8], a.m[9], a.m[10]);
    return norm3(f3(dot3(cross3(r1, r2), n), dot3(cross3(r2, r0), n), dot3(cross3(r0, r1), n)));
}

FN F3 octDecode(uint32_t v) {
    float x = float(int16_t(v & 0xffffu)) / 32767.f, y = float(int16_t(v >> 16)) / 32767.f;
    float z = 1.f - fabsf(x) - fabsf(y);
    float t = z < 0 ? -z : 0.f;
    x += x >= 0 ? -t : t;
    y += y >= 0 ? -t : t;
    return norm3(f3(x, y, z));
}

FN void triangleAt(const rt::GeomData& g, uint32_t prim, float time, F3 v[3]) {
    const float* p = g.pos + size_t(prim) * 9;
    if (g.nKeys < 2) {
        for (int i = 0; i < 3; i++) v[i] = f3(p + i * 3);
        return;
    }
    float k = fminf(fmaxf(time, 0.f), 1.f) * float(g.nKeys - 1);
    uint32_t k0 = uint32_t(k);
    if (k0 > g.nKeys - 2) k0 = g.nKeys - 2;
    float w = k - float(k0);
    const float* a = p + size_t(k0) * g.nTris * 9;
    const float* b = a + size_t(g.nTris) * 9;
    for (int i = 0; i < 3; i++)
        v[i] = f3(a[i * 3] + (b[i * 3] - a[i * 3]) * w, a[i * 3 + 1] + (b[i * 3 + 1] - a[i * 3 + 1]) * w,
                  a[i * 3 + 2] + (b[i * 3 + 2] - a[i * 3 + 2]) * w);
}

FN F3 vertexNormal(const rt::GeomData& g, uint32_t prim, int corner, float time, F3 fallback) {
    uint32_t e = g.attr[prim].n[corner];
    if (e == rt::kNoNormal) return fallback;
    if (g.nKeys < 2) return octDecode(e);
    float k = fminf(fmaxf(time, 0.f), 1.f) * float(g.nKeys - 1);
    uint32_t k0 = uint32_t(k);
    if (k0 > g.nKeys - 2) k0 = g.nKeys - 2;
    float w = k - float(k0);
    F3 a = octDecode(g.attr[size_t(k0) * g.nTris + prim].n[corner]);
    F3 b = octDecode(g.attr[size_t(k0 + 1) * g.nTris + prim].n[corner]);
    return norm3(mad(sub3(b, a), w, a));
}

struct Tracer {
    float time;  // position in the shutter, 0 = open, 1 = close
    // First surface seen from the camera, used for motion vectors.
    bool first = true;
    int firstInst = -1;
    F3 firstPo;

    // Absolute lap time of this sample in seconds, for animated materials. Same instant as the geometry it hits.
    __forceinline__ __device__ float lapTime() const { return params.timeOpen + (params.timeClose - params.timeOpen) * time; }

    FN F3 texture(int id, F2 uv, float footprint) {
        const rt::TexData& t = params.texs[id];
        float lod = log2f(fmaxf(footprint * t.maxDim, 1.f));
        float4 c = tex2DLod<float4>(cudaTextureObject_t(t.tex), uv.x, uv.y, lod);
        return f3(c.x, c.y, c.z);
    }

    __forceinline__ __device__ bool closest(F3 o, F3 d, float tmin, float tmax, sh::Hit& h) {
        unsigned a = 0, b = 0, c = 0;
        optixTraverse(params.scene, make_float3(o.x, o.y, o.z), make_float3(d.x, d.y, d.z), tmin, tmax, time, 255,
                      OPTIX_RAY_FLAG_DISABLE_ANYHIT | OPTIX_RAY_FLAG_DISABLE_CLOSESTHIT, rt::RAY_RADIANCE, rt::RAY_TYPES,
                      rt::RAY_RADIANCE, a, b, c);
#if APEX_SER
        optixReorder(optixHitObjectIsHit() ? 1u : 0u, 1);
#endif
        if (!optixHitObjectIsHit()) {
            first = false;
            return false;
        }
        const uint32_t inst = optixHitObjectGetInstanceId(), prim = optixHitObjectGetPrimitiveIndex();
        const float u = __uint_as_float(optixHitObjectGetAttribute_0()), v = __uint_as_float(optixHitObjectGetAttribute_1());
        const rt::InstData& in = params.insts[inst];
        const rt::GeomData& g = params.geoms[in.geom];
        const rt::TriAttr& at = g.attr[prim];
        const M34 xf = instanceMatrix(in, time);
        const float w = 1.f - u - v;

        F3 p[3];
        triangleAt(g, prim, time, p);
        h.Po = f3(p[0].x * w + p[1].x * u + p[2].x * v, p[0].y * w + p[1].y * u + p[2].y * v, p[0].z * w + p[1].z * u + p[2].z * v);
        h.P = xfPoint(xf, h.Po);

        const F3 e1 = sub3(p[1], p[0]), e2 = sub3(p[2], p[0]);
        const F3 no = cross3(e1, e2);
        const F3 ngo = norm3(no);
        h.Ng = xfNormal(xf, ngo);
        F3 n0 = vertexNormal(g, prim, 0, time, ngo), n1 = vertexNormal(g, prim, 1, time, ngo), n2 = vertexNormal(g, prim, 2, time, ngo);
        F3 ns = f3(n0.x * w + n1.x * u + n2.x * v, n0.y * w + n1.y * u + n2.y * v, n0.z * w + n1.z * u + n2.z * v);
        h.Ns = dot3(ns, ns) > 1e-8f ? xfNormal(xf, ns) : h.Ng;

        h.uv = f2(at.uv[0] * w + at.uv[2] * u + at.uv[4] * v, at.uv[1] * w + at.uv[3] * u + at.uv[5] * v);
        const float du1 = at.uv[2] - at.uv[0], dv1 = at.uv[3] - at.uv[1], du2 = at.uv[4] - at.uv[0], dv2 = at.uv[5] - at.uv[1];
        const float det = du1 * dv2 - dv1 * du2;
        if (fabsf(det) > 1e-16f) {
            const float inv = 1.f / det;
            F3 dpdu = f3((e1.x * dv2 - e2.x * dv1) * inv, (e1.y * dv2 - e2.y * dv1) * inv, (e1.z * dv2 - e2.z * dv1) * inv);
            h.dPdu = xfVector(xf, dpdu);
        } else {
            h.dPdu = f3(0, 0, 0);
        }
        F3 nw = cross3(xfVector(xf, e1), xfVector(xf, e2));
        h.uvPerMetre = sqrtf(fabsf(det) / fmaxf(sqrtf(dot3(nw, nw)), 1e-20f));
        h.t = optixHitObjectGetRayTmax();
        h.mat = g.matBase + at.mat;
        h.Ox = norm3(f3(xf.m[0], xf.m[4], xf.m[8]));
        h.Oy = norm3(f3(xf.m[1], xf.m[5], xf.m[9]));
        h.Oz = norm3(f3(xf.m[2], xf.m[6], xf.m[10]));
        h.light = (at.light >= 0 && in.lightBase >= 0) ? in.lightBase + at.light : -1;
        if (first) {
            first = false;
            firstInst = int(inst);
            firstPo = h.Po;
        }
        return true;
    }

    // Transmittance along a shadow segment: 0 when blocked, tinted by any glass crossed.
    __forceinline__ __device__ F3 visible(F3 o, F3 d, float tmax) {
        unsigned r = __float_as_uint(1.f), g = r, b = r;
        optixTraverse(params.scene, make_float3(o.x, o.y, o.z), make_float3(d.x, d.y, d.z), 0.f, tmax, time, 255,
                      OPTIX_RAY_FLAG_TERMINATE_ON_FIRST_HIT | OPTIX_RAY_FLAG_DISABLE_CLOSESTHIT, rt::RAY_SHADOW, rt::RAY_TYPES,
                      rt::RAY_SHADOW, r, g, b);
        if (optixHitObjectIsHit()) return f3(0, 0, 0);
        return f3(__uint_as_float(r), __uint_as_float(g), __uint_as_float(b));
    }
};

// Uniform point in a regular polygon from a uniform disk sample; blades < 3 keeps the disk.
FN F2 aperture(F2 d, int blades) {
    if (blades < 3) return d;
    const float tau = 6.28318530718f;
    float u = fminf(d.x * d.x + d.y * d.y, 1.f);
    float phi = atan2f(d.y, d.x) / tau;
    if (phi < 0) phi += 1.f;
    float s = phi * float(blades);
    int k = int(s);
    if (k >= blades) k = blades - 1;
    float v = s - float(k), r = sqrtf(u);
    float a = tau * float(k) / float(blades), b = tau * float(k + 1) / float(blades);
    return f2(r * (cosf(a) * (1 - v) + cosf(b) * v), r * (sinf(a) * (1 - v) + sinf(b) * v));
}

// Ideal image point whose distorted radius r(1 + k1 r^2 + k2 r^4) equals |d|. The host checks it is monotonic.
FN F2 undistort(F2 d, float k1, float k2) {
    if (k1 == 0 && k2 == 0) return d;
    float rd = sqrtf(d.x * d.x + d.y * d.y);
    if (rd < 1e-6f) return d;
    float r = rd;
    for (int i = 0; i < 6; i++) {
        float r2 = r * r;
        float f = r * (1 + r2 * (k1 + r2 * k2)) - rd, df = 1 + r2 * (3 * k1 + r2 * 5 * k2);
        r -= f / fmaxf(df, .05f);
        r = fmaxf(r, 0.f);
    }
    return f2(d.x * r / rd, d.y * r / rd);
}

// Pixel position of a world point, or of a direction when w = 0.
FN bool project(const rt::CamData& c, F3 p, float w, float time, F2& pixel) {
    F3 q = w > 0 ? sub3(p, lerp3(c.eye, time)) : p;
    float z = dot3(q, lerp3(c.fwd, time));
    if (z <= 1e-5f) return false;
    float x = dot3(q, lerp3(c.right, time)) / (z * c.tanHalf), y = dot3(q, lerp3(c.up, time)) / (z * c.tanHalf);
    float r2 = x * x + y * y, k = 1 + r2 * (c.k1 + r2 * c.k2);
    pixel = f2((x * k / c.aspect * .5f + .5f) * float(params.width), (.5f - y * k * .5f) * float(params.height));
    return true;
}

FN void add(float4& a, F3 v, float w) { a.x += v.x; a.y += v.y; a.z += v.z; a.w += w; }

}  // namespace

extern "C" __global__ void __raygen__path() {
    const uint3 id = optixGetLaunchIndex();
    const int px = int(id.x) + params.left, py = int(id.y) + params.top;  // film position; also seeds the sampler
    const size_t at = size_t(py) * params.width + px;
    const rt::CamData& c = params.cam;

    // One bend per pixel, taken on its central ray at mid-shutter. All samples share it, so the pixel shifts without blurring.
    F3 shimmer = f3(0, 0, 0);
    if (params.air.on) {
        const F2 mid = undistort(f2(((px + .5f) / params.width * 2 - 1) * c.aspect, 1 - (py + .5f) / params.height * 2), c.k1, c.k2);
        const F3 ray = mad(lerp3(c.right, .5f), mid.x * c.tanHalf, mad(lerp3(c.up, .5f), mid.y * c.tanHalf, lerp3(c.fwd, .5f)));
        const air::Shift b = air::bend(params.air, ray.x, ray.y, ray.z);
        shimmer = f3(params.air.side[0] * b.side, params.air.side[1] * b.side, b.up);
    }

    float4 sum = params.sum[at], alb = params.sumAlbedo[at], nrm = params.sumNormal[at];
    for (uint32_t i = 0; i < params.passSpp; i++) {
        const uint32_t sample = params.firstSample + i;
        sh::Sampler s(px, py, sample, params.frame);
        const F2 j = s.pixelFilter();
        const F2 lens = s.disk();
        Tracer tr;
        tr.time = s.next();

        F2 film = f2(((px + .5f + j.x) / params.width * 2 - 1) * c.aspect, 1 - (py + .5f + j.y) / params.height * 2);
        film = undistort(film, c.k1, c.k2);
        const F3 R = lerp3(c.right, tr.time), U = lerp3(c.up, tr.time), W = lerp3(c.fwd, tr.time);
        F3 o = lerp3(c.eye, tr.time);
        F3 d = mad(R, film.x * c.tanHalf, mad(U, film.y * c.tanHalf, W));  // unit depth along the axis
        if (c.lensRadius > 0) {
            const F2 a = aperture(lens, c.blades);
            const F3 shift = mad(R, a.x * c.lensRadius, scale3(U, a.y * c.lensRadius));
            d = mad(shift, -1.f / c.focus, d);
            o = mad(shift, 1.f, o);
        }
        if (params.air.on) d = mad(shimmer, 1.f, d);
        d = norm3(d);

        const sh::PathOut r = sh::tracePath(params.world, tr, o, d, c.spread, s);
        add(sum, r.L, 1.f);
        add(alb, r.albedo, 1.f);
        add(nrm, r.normal, r.depth);

        if (sample == 0 && params.flow) {
            // Motion of the primary surface point between the middle of the previous and current shutters.
            F2 now = f2(0, 0), before = f2(0, 0);
            bool ok = false;
            if (params.prevInsts) {
                if (tr.firstInst >= 0) {
                    ok = project(params.cam, xfPoint(instanceMatrix(params.insts[tr.firstInst], .5f), tr.firstPo), 1, .5f, now) &&
                         project(params.prevCam, xfPoint(instanceMatrix(params.prevInsts[tr.firstInst], .5f), tr.firstPo), 1, .5f, before);
                } else {
                    ok = project(params.cam, d, 0, .5f, now) && project(params.prevCam, d, 0, .5f, before);
                }
            }
            params.flow[at] = ok ? make_float2(now.x - before.x, now.y - before.y) : make_float2(0, 0);
        }
    }
    params.sum[at] = sum;
    params.sumAlbedo[at] = alb;
    params.sumNormal[at] = nrm;
}

extern "C" __global__ void __raygen__resolve() {
    const uint3 id = optixGetLaunchIndex();
    const size_t at = size_t(id.y) * params.width + id.x;
    const float4 s = params.sum[at], a = params.sumAlbedo[at], n = params.sumNormal[at];
    const float k = s.w > 0 ? 1.f / s.w : 0.f;
    params.color[at] = make_float4(s.x * k, s.y * k, s.z * k, 1.f);
    params.albedo[at] = make_float4(a.x * k, a.y * k, a.z * k, 1.f);
    params.normal[at] = make_float4(n.x * k, n.y * k, n.z * k, n.w * k);
}

extern "C" __global__ void __raygen__display() {
    const uint3 id = optixGetLaunchIndex();
    const size_t at = size_t(id.y) * params.width + id.x;
    const float4 v = params.final[at];
    F3 c = sh::tonemap(f3(v.x, v.y, v.z), params.exposure);
    // Triangular dither of one code value hides banding in the night sky.
    sh::Sampler s(int(id.x), int(id.y), 0x7fffu, params.frame);
    const float t = s.next() - s.next();
    const auto q = [t](float x) { return (unsigned char)(fminf(fmaxf(x * 255.f + .5f + t * .5f, 0.f), 255.f)); };
    params.ldr[at] = make_uchar4(q(c.x), q(c.y), q(c.z), 255);
}

extern "C" __global__ void __miss__none() {}

// Shadow rays only reach this on glass; opaque geometry has any-hit disabled.
extern "C" __global__ void __anyhit__shadow() {
    const rt::InstData& in = params.insts[optixGetInstanceId()];
    const rt::GeomData& g = params.geoms[in.geom];
    const uint32_t prim = optixGetPrimitiveIndex();
    const float time = optixGetRayTime();
    F3 p[3];
    triangleAt(g, prim, time, p);
    const F3 n = xfNormal(instanceMatrix(in, time), norm3(cross3(sub3(p[1], p[0]), sub3(p[2], p[0]))));
    const float3 d = optixGetWorldRayDirection();
    const F3 t = sh::glassTransmittance(params.world.mats[g.matBase + g.attr[prim].mat], fabsf(d.x * n.x + d.y * n.y + d.z * n.z));
    const float r = __uint_as_float(optixGetPayload_0()) * t.x, gg = __uint_as_float(optixGetPayload_1()) * t.y,
                b = __uint_as_float(optixGetPayload_2()) * t.z;
    if (fmaxf(r, fmaxf(gg, b)) < 1e-4f) return;  // accept the hit: fully blocked
    optixSetPayload_0(__float_as_uint(r));
    optixSetPayload_1(__float_as_uint(gg));
    optixSetPayload_2(__float_as_uint(b));
    optixIgnoreIntersection();
}
