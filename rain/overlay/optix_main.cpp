// OptiX 9 renderer host: acceleration structures, materials, textures, emitters, launches, denoising.
// libcuda and libnvoptix are both loaded at run time, so this links on a machine without a GPU.
#include "optix_api.h"
#include <cuda.h>
#include <vector_types.h>
#include <dlfcn.h>
#include <optix.h>
#include <optix_function_table_definition.h>
#include <optix_stubs.h>
#include <OpenImageDenoise/oidn.h>
#include "optix_shared.h"
#include "light_tree.h"
#include "texture_io.h"
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <memory>
#include <numeric>
#include <stdexcept>
#include <thread>
#include <unordered_map>

namespace {

[[noreturn]] void fail(const std::string& s) { throw std::runtime_error("optix renderer: " + s); }

// ---------------------------------------------------------------- CUDA driver API, resolved with dlsym
#define CUDA_FUNCTIONS(X)                                                                                              \
    X(cuInit) X(cuDriverGetVersion) X(cuDeviceGetCount) X(cuDeviceGet) X(cuDeviceGetName) X(cuDeviceGetAttribute)       \
    X(cuDevicePrimaryCtxRetain) X(cuDevicePrimaryCtxRelease) X(cuCtxSetCurrent) X(cuStreamCreate) X(cuStreamDestroy)    \
    X(cuStreamSynchronize) X(cuMemAlloc) X(cuMemFree) X(cuMemGetInfo) X(cuMemcpyHtoD) X(cuMemcpyDtoH) X(cuMemcpyDtoD)   \
    X(cuMemsetD8) X(cuMemcpy2D) X(cuMipmappedArrayCreate) X(cuMipmappedArrayGetLevel) X(cuMipmappedArrayDestroy)        \
    X(cuTexObjectCreate) X(cuTexObjectDestroy) X(cuGetErrorName)
#define STRING2(x) #x
#define STRING(x) STRING2(x)
struct CudaApi {
#define DECLARE(f) decltype(&::f) p_##f = nullptr;
    CUDA_FUNCTIONS(DECLARE)
#undef DECLARE
    void load() {
        if (p_cuInit) return;
        void* lib = dlopen("libcuda.so.1", RTLD_NOW);
        if (!lib) lib = dlopen("libcuda.so", RTLD_NOW);
        if (!lib) fail("libcuda.so.1 not found; this program needs an NVIDIA GPU and driver");
#define RESOLVE(f)                                                       \
    p_##f = reinterpret_cast<decltype(&::f)>(dlsym(lib, STRING(f)));      \
    if (!p_##f) fail(std::string("libcuda is missing ") + STRING(f));
        CUDA_FUNCTIONS(RESOLVE)
#undef RESOLVE
    }
} cuda;

#define CU(f, ...)                                                                              \
    do {                                                                                        \
        CUresult r_ = cuda.p_##f(__VA_ARGS__);                                                  \
        if (r_ != CUDA_SUCCESS) {                                                               \
            const char* n_ = nullptr;                                                           \
            cuda.p_cuGetErrorName(r_, &n_);                                                     \
            fail(std::string(#f) + " failed: " + (n_ ? n_ : "?") + " (line " + std::to_string(__LINE__) + ")"); \
        }                                                                                       \
    } while (0)
#define OX(call)                                                                                \
    do {                                                                                        \
        OptixResult r_ = call;                                                                  \
        if (r_ != OPTIX_SUCCESS)                                                                \
            fail(std::string(#call).substr(0, 60) + " failed: " + optixGetErrorName(r_) + " (line " + std::to_string(__LINE__) + ")"); \
    } while (0)

// ---------------------------------------------------------------- Intel Open Image Denoise, loaded only when OptiX has no weights
//   APEX_OIDN_DIR      directory holding libOpenImageDenoise.so.2; default ../oidn/lib, then the system search path
//   APEX_OIDN_DEVICE   cpu (default) or cuda
//   APEX_OIDN_THREADS  CPU threads; default all cores
#define OIDN_FUNCTIONS(X)                                                                                               \
    X(oidnNewDevice) X(oidnNewCUDADevice) X(oidnReleaseDevice) X(oidnSetDeviceBool) X(oidnSetDeviceInt)                  \
    X(oidnGetDeviceInt) X(oidnCommitDevice) X(oidnGetDeviceError) X(oidnNewBuffer) X(oidnReleaseBuffer)                  \
    X(oidnWriteBuffer) X(oidnReadBuffer) X(oidnNewFilter) X(oidnReleaseFilter) X(oidnSetFilterImage)                     \
    X(oidnSetFilterBool) X(oidnCommitFilter) X(oidnExecuteFilter)
class Oidn {
public:
    std::string error, name;  // why it is unusable, or a short description for the log

    Oidn() = default;
    Oidn(const Oidn&) = delete;
    Oidn& operator=(const Oidn&) = delete;
    ~Oidn() { close(); }

    // All images are width * height RGBA float; the fourth channel is ignored and comes back as 1.
    // Albedo and normal are denoised first, so motion blur and depth of field noise in them does not reach the colour.
    bool run(int width, int height, const float* color, const float* albedo, const float* normal, float* out, int gpu) {
        if (!error.empty() || !open(gpu) || !resize(width, height)) return false;
        const size_t bytes = size_t(width) * height * 16;
        api.p_oidnWriteBuffer(images[COLOR], 0, bytes, color);
        api.p_oidnWriteBuffer(images[ALBEDO], 0, bytes, albedo);
        api.p_oidnWriteBuffer(images[NORMAL], 0, bytes, normal);
        for (OIDNFilter f : filters) api.p_oidnExecuteFilter(f);
        api.p_oidnReadBuffer(images[OUTPUT], 0, bytes, out);
        if (!healthy("filter")) return false;
        for (size_t i = 3; i < bytes / 4; i += 4) out[i] = 1;
        return true;
    }

private:
    struct {
#define DECLARE(f) decltype(&::f) p_##f = nullptr;
        OIDN_FUNCTIONS(DECLARE)
#undef DECLARE
    } api;
    enum { COLOR, ALBEDO, NORMAL, OUTPUT };
    OIDNDevice device = nullptr;
    OIDNBuffer images[4] = {};
    OIDNFilter filters[3] = {};
    int w = 0, h = 0;

    bool healthy(const char* step) {
        const char* message = nullptr;
        if (api.p_oidnGetDeviceError(device, &message) == OIDN_ERROR_NONE) return true;
        error = std::string("OIDN ") + step + ": " + (message ? message : "unknown error");
        return false;
    }
    bool open(int gpu) {
        if (device) return true;
        const char* dir = std::getenv("APEX_OIDN_DIR");
        const std::string file = "libOpenImageDenoise.so.2";
        void* lib = dlopen(((dir ? std::string(dir) : "../oidn/lib") + "/" + file).c_str(), RTLD_NOW | RTLD_LOCAL);
        if (!lib) {
            const char* why = dlerror();
            error = why ? why : "cannot load " + file;
            if (!dir) lib = dlopen(file.c_str(), RTLD_NOW | RTLD_LOCAL);
            if (!lib) return false;
            error.clear();
        }
#define RESOLVE(f)                                                     \
    api.p_##f = reinterpret_cast<decltype(&::f)>(dlsym(lib, STRING(f))); \
    if (!api.p_##f) { error = "OIDN library lacks " STRING(f); return false; }
        OIDN_FUNCTIONS(RESOLVE)
#undef RESOLVE
        const char* kind = std::getenv("APEX_OIDN_DEVICE");
        const bool gpuDevice = kind && std::string(kind) == "cuda";
        if (kind && !gpuDevice && std::string(kind) != "cpu") {
            error = std::string("APEX_OIDN_DEVICE must be cpu or cuda, not ") + kind;
            return false;
        }
        if (gpuDevice) {
            const cudaStream_t stream = nullptr;
            device = api.p_oidnNewCUDADevice(&gpu, &stream, 1);
        } else {
            device = api.p_oidnNewDevice(OIDN_DEVICE_TYPE_CPU);
        }
        if (!device) {
            healthy("device");
            if (error.empty()) error = "OIDN could not create a device";
            return false;
        }
        if (!gpuDevice) {
            // Pinning would put two renderers on one machine, one per GPU, onto the same cores.
            api.p_oidnSetDeviceBool(device, "setAffinity", false);
            if (const char* threads = std::getenv("APEX_OIDN_THREADS")) api.p_oidnSetDeviceInt(device, "numThreads", std::atoi(threads));
        }
        api.p_oidnCommitDevice(device);
        if (!healthy("device")) return false;
        name = "OIDN " + std::to_string(api.p_oidnGetDeviceInt(device, "versionMajor")) + "." +
               std::to_string(api.p_oidnGetDeviceInt(device, "versionMinor")) + "." +
               std::to_string(api.p_oidnGetDeviceInt(device, "versionPatch")) + (gpuDevice ? " CUDA" : " CPU");
        return true;
    }
    bool resize(int width, int height) {
        if (width == w && height == h) return true;
        clear();
        for (OIDNBuffer& b : images) b = api.p_oidnNewBuffer(device, size_t(width) * height * 16);
        if (!healthy("memory")) return false;
        const auto image = [&](OIDNFilter f, const char* slot, int which) {
            api.p_oidnSetFilterImage(f, slot, images[which], OIDN_FORMAT_FLOAT3, size_t(width), size_t(height), 0, 16, size_t(width) * 16);
        };
        const char* guide[2] = {"albedo", "normal"};
        for (int i = 0; i < 2; i++) {
            filters[i] = api.p_oidnNewFilter(device, "RT");
            image(filters[i], guide[i], ALBEDO + i);
            image(filters[i], "output", ALBEDO + i);
        }
        OIDNFilter f = filters[2] = api.p_oidnNewFilter(device, "RT");
        image(f, "color", COLOR);
        image(f, "albedo", ALBEDO);
        image(f, "normal", NORMAL);
        image(f, "output", OUTPUT);
        api.p_oidnSetFilterBool(f, "hdr", true);
        api.p_oidnSetFilterBool(f, "cleanAux", true);
        for (OIDNFilter each : filters) api.p_oidnCommitFilter(each);
        if (!healthy("setup")) return false;
        w = width;
        h = height;
        return true;
    }
    void clear() {
        for (OIDNFilter& f : filters) if (f) { api.p_oidnReleaseFilter(f); f = nullptr; }
        for (OIDNBuffer& b : images) if (b) { api.p_oidnReleaseBuffer(b); b = nullptr; }
        w = h = 0;
    }
    void close() {
        clear();
        if (device) api.p_oidnReleaseDevice(device);
        device = nullptr;
    }
};

double now() {
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

struct Buffer {
    CUdeviceptr ptr = 0;
    size_t size = 0;
    Buffer() = default;
    Buffer(const Buffer&) = delete;
    Buffer& operator=(const Buffer&) = delete;
    Buffer(Buffer&& o) noexcept : ptr(o.ptr), size(o.size) { o.ptr = 0; o.size = 0; }
    Buffer& operator=(Buffer&& o) noexcept {
        std::swap(ptr, o.ptr);
        std::swap(size, o.size);
        return *this;
    }
    ~Buffer() { release(); }
    void release() {
        if (ptr) cuda.p_cuMemFree(ptr);
        ptr = 0;
        size = 0;
    }
    void reserve(size_t bytes) {
        bytes = std::max<size_t>(bytes, 16);
        if (size >= bytes) return;
        release();
        CU(cuMemAlloc, &ptr, bytes);
        size = bytes;
    }
    void upload(const void* data, size_t bytes) {
        reserve(bytes);
        if (bytes) CU(cuMemcpyHtoD, ptr, data, bytes);
    }
    template <class T> void upload(const std::vector<T>& v) { upload(v.data(), v.size() * sizeof(T)); }
    template <class T> T* as() const { return reinterpret_cast<T*>(ptr); }
};

// ---------------------------------------------------------------- small maths on the host
struct D3 { double x, y, z; };
D3 toD(V v) { return {v.x, v.y, v.z}; }
D3 xfPoint(const Xform& a, D3 p) {
    return {a.m[0] * p.x + a.m[1] * p.y + a.m[2] * p.z + a.m[3], a.m[4] * p.x + a.m[5] * p.y + a.m[6] * p.z + a.m[7],
            a.m[8] * p.x + a.m[9] * p.y + a.m[10] * p.z + a.m[11]};
}
D3 xfVector(const Xform& a, D3 p) {
    return {a.m[0] * p.x + a.m[1] * p.y + a.m[2] * p.z, a.m[4] * p.x + a.m[5] * p.y + a.m[6] * p.z,
            a.m[8] * p.x + a.m[9] * p.y + a.m[10] * p.z};
}
bool finite(V v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); }
float luminance(V c) { return .2126f * c.x + .7152f * c.y + .0722f * c.z; }
sh::F3 toF3(V v) { sh::F3 r; r.x = v.x; r.y = v.y; r.z = v.z; return r; }
sh::F3 toF3(D3 v) { sh::F3 r; r.x = float(v.x); r.y = float(v.y); r.z = float(v.z); return r; }

uint32_t octEncode(V n) {
    float l = std::abs(n.x) + std::abs(n.y) + std::abs(n.z);
    if (!(l > 1e-12f) || !std::isfinite(l)) return rt::kNoNormal;
    float x = n.x / l, y = n.y / l;
    if (n.z < 0) {
        float ox = x;
        x = (1 - std::abs(y)) * (ox >= 0 ? 1.f : -1.f);
        y = (1 - std::abs(ox)) * (y >= 0 ? 1.f : -1.f);
    }
    auto q = [](float v) { return uint32_t(uint16_t(int16_t(std::lround(std::clamp(v, -1.f, 1.f) * 32767.f)))); };
    return q(x) | (q(y) << 16);
}

// Host memory for packing geometry. Kept between builds, because clearing and faulting in a gigabyte per car costs
// about as much as filling it. Very large one-off scenes give theirs back.
struct Staging {
    std::unique_ptr<char[]> data;
    size_t size = 0;
    template <class T> T* get(size_t count) {
        const size_t bytes = count * sizeof(T);
        if (bytes > size) { data.reset(); size = 0; data.reset(new char[bytes]); size = bytes; }
        return reinterpret_cast<T*>(data.get());
    }
    void trim(size_t keep) { if (size > keep) { data.reset(); size = 0; } }
};
// Runs work(from, to) over [0, total) in blocks. APEX_PACK_THREADS sets the thread count, 1 is the old serial order.
template <class Work> void inBlocks(size_t total, const Work& work) {
    const size_t block = 65536;
    static const int most = [] { const char* v = std::getenv("APEX_PACK_THREADS"); return v ? std::atoi(v) : int(std::min(10u, std::thread::hardware_concurrency())); }();
    const int n = int(std::min(size_t(std::max(1, most)), (total + block - 1) / block));
    std::atomic<size_t> next{0};
    const auto run = [&] { for (size_t a; (a = next.fetch_add(block)) < total;) work(a, std::min(total, a + block)); };
    std::vector<std::thread> pool;
    try { for (int i = 1; i < n; i++) pool.emplace_back(run); } catch (const std::system_error&) {}   // fewer threads, same result
    run();
    for (std::thread& t : pool) t.join();
}

// ---------------------------------------------------------------- emitters
struct Emitters {
    std::vector<Light> lights;     // object space, one-sided along cross(u, v)
    std::vector<int> ofTri;        // light index per triangle, or -1
    size_t declared = 0, promoted = 0, hitOnly = 0;
    double kept = 1;               // share of the candidate quads' power that was promoted
};

bool sameP(V a, V b, float eps) { return std::abs(a.x - b.x) <= eps && std::abs(a.y - b.y) <= eps && std::abs(a.z - b.z) <= eps; }

// Recognise the two triangles of a parallelogram as Scene::quad writes them, in either winding.
bool parallelogram(const Tri& s, const Tri& t, Light& out) {
    V a, b, c, d;
    const float size = std::max(len(s.b.p - s.a.p), len(s.c.p - s.a.p));
    const float eps = std::max(1e-6f, size * 1e-4f);
    if (s.mat != t.mat || !sameP(s.a.p, t.a.p, 0)) return false;
    a = s.a.p;
    if (sameP(s.c.p, t.b.p, 0)) { b = s.b.p; c = s.c.p; d = t.c.p; }
    else if (sameP(s.b.p, t.c.p, 0)) { b = t.b.p; c = s.b.p; d = s.c.p; }
    else return false;
    if (!sameP(b + d - a, c, eps)) return false;
    out.u = (b - a) * .5f;
    out.v = (d - a) * .5f;
    out.p = (a + c) * .5f;
    return len(cross(out.u, out.v)) > 1e-10f;
}

// Declared rect lights keep their identity. Untextured emissive quads carrying nearly all remaining power become
// sampled lights too. Everything else still glows, and is found by BSDF sampling alone.
Emitters collectEmitters(Scene& s) {
    Emitters e;
    e.lights = s.lights;
    e.declared = s.lights.size();
    std::unordered_map<int, int> byMat;
    for (size_t i = 0; i < s.lights.size(); i++)
        if (s.lights[i].mat >= 0) byMat[s.lights[i].mat] = int(i);
    std::vector<char> hasMesh(s.lights.size(), 0);
    e.ofTri.assign(s.tris.size(), -1);
    auto onLight = [&](const Tri& t, const Light& l) {
        const V n = unit(cross(l.u, l.v));
        const float size = len(l.u) + len(l.v), tol = 1e-3f * size + 1e-4f;
        for (V p : {t.a.p, t.b.p, t.c.p}) {
            V q = p - l.p;
            if (std::abs(dot(q, n)) > tol || len(q) > size + tol) return false;
        }
        return dot(cross(t.b.p - t.a.p, t.c.p - t.a.p), n) > 0;
    };
    struct Candidate { float power; size_t tri; Light light; };
    std::vector<Candidate> quads;
    double total = 0;
    for (size_t i = 0; i < s.tris.size(); i++) {
        const Tri& t = s.tris[i];
        const Mat& m = s.mats[t.mat];
        if (!(luminance(m.emit) > 0)) continue;
        if (m.finish == WATER) {  // the shader adds water's glow without a light-sampling weight
            e.hitOnly++;
            continue;
        }
        auto it = byMat.find(t.mat);
        if (it != byMat.end() && onLight(t, s.lights[it->second])) {
            e.ofTri[i] = it->second;
            hasMesh[it->second] = 1;
            continue;
        }
        Light l;
        if (m.tex < 0 && i + 1 < s.tris.size() && parallelogram(t, s.tris[i + 1], l)) {
            l.emission = m.emit;
            float power = luminance(m.emit) * 4 * len(cross(l.u, l.v));
            total += power;
            quads.push_back({power, i, l});
            i++;
        } else {
            e.hitOnly++;
        }
    }
    std::sort(quads.begin(), quads.end(), [](const Candidate& a, const Candidate& b) { return a.power != b.power ? a.power > b.power : a.tri < b.tri; });
    double kept = 0;
    constexpr size_t kMaxPromoted = 200000;
    for (const Candidate& q : quads) {
        if (kept >= .9999 * total || e.promoted >= kMaxPromoted) {
            e.hitOnly += 2;
            continue;
        }
        kept += q.power;
        e.ofTri[q.tri] = e.ofTri[q.tri + 1] = int(e.lights.size());
        e.lights.push_back(q.light);
        e.promoted++;
    }
    if (total > 0) e.kept = kept / total;
    // A light without geometry would lose the energy that MIS assigns to BSDF hits, so give it a mesh.
    for (size_t i = 0; i < s.lights.size(); i++) {
        if (hasMesh[i]) continue;
        const Light l = s.lights[i];
        const int m = s.mat({.9f, .9f, .9f}, .45f, 0, PLAIN, 0, l.emission);
        s.quad(l.p - l.u - l.v, l.p + l.u - l.v, l.p + l.u + l.v, l.p - l.u + l.v, m);
        e.ofTri.resize(s.tris.size(), int(i));
    }
    return e;
}

struct Accel {
    Buffer gas, pos, attr;
    OptixTraversableHandle handle = 0;
    uint32_t nTris = 0, nKeys = 0;
    std::vector<Mat> mats;
    std::vector<int> tex;  // scene texture index to renderer texture index
    std::vector<Light> lights;
};

struct Texture {
    CUmipmappedArray array = nullptr;
    CUtexObject object = 0;
    float maxDim = 1;
};

struct alignas(OPTIX_SBT_RECORD_ALIGNMENT) Record { char header[OPTIX_SBT_RECORD_HEADER_SIZE]; };

void logCallback(unsigned level, const char* tag, const char* message, void*) {
    std::fprintf(stderr, "[optix %u][%s] %s\n", level, tag, message);
}

// Emitters that are sampled directly, relative to origin. Those on moving or deforming instances are found by hitting them.
std::vector<sh::AreaLight> gatherLights(const std::vector<Instance>& instances, const std::vector<Accel>& scenes, const double origin[3],
                                        std::vector<int>& lightBase) {
    std::vector<sh::AreaLight> lights;
    lightBase.assign(instances.size(), -1);
    for (size_t i = 0; i < instances.size(); i++) {
        const Instance& in = instances[i];
        const Accel& a = scenes[in.scene];
        if (in.moving || a.nKeys > 1 || a.lights.empty()) continue;
        lightBase[i] = int(lights.size());
        for (const Light& l : a.lights) {
            const D3 p = xfPoint(in.open, toD(l.p));
            sh::AreaLight d = {};
            d.p = toF3(D3{p.x - origin[0], p.y - origin[1], p.z - origin[2]});
            d.u = toF3(xfVector(in.open, toD(l.u)));
            d.v = toF3(xfVector(in.open, toD(l.v)));
            d.e = toF3(l.emission);
            lights.push_back(d);
        }
    }
    return lights;
}
bool sameLights(const std::vector<sh::AreaLight>& a, const std::vector<sh::AreaLight>& b) {
    static_assert(sizeof(sh::AreaLight) == 12 * sizeof(float), "padding would make the byte comparison unreliable");
    return a.size() == b.size() && (a.empty() || !std::memcmp(a.data(), b.data(), a.size() * sizeof a[0]));
}

}  // namespace

// ================================================================ transforms
Xform Xform::rigid(double x, double y, double z, double yaw, double pitch, double roll) {
    const double cy = std::cos(yaw), sy = std::sin(yaw), cp = std::cos(pitch), sp = std::sin(pitch), cr = std::cos(roll), sr = std::sin(roll);
    Xform r;
    const double m[12] = {cy * cp, -sy * cr - cy * sp * sr, sy * sr - cy * sp * cr, x,
                          sy * cp, cy * cr - sy * sp * sr,  -cy * sr - sy * sp * cr, y,
                          sp,      cp * sr,                 cp * cr,                 z};
    std::copy(m, m + 12, r.m);
    return r;
}
Xform Xform::car(const Pose& p) { return rigid(p.pos.x, p.pos.y, double(p.pos.z) + p.heave, p.yaw, p.pitch, p.roll); }

// ================================================================ film
bool Film::save(const std::string& path) const {
    std::ofstream f(path, std::ios::binary);
    if (!f) return false;
    const bool pfm = path.size() > 4 && path.substr(path.size() - 4) == ".pfm";
    if (pfm) {
        if (hdr.size() != size_t(width) * height * 3) return false;
        f << "PF\n" << width << " " << height << "\n-1.0\n";
        for (int y = height - 1; y >= 0; y--)
            f.write(reinterpret_cast<const char*>(&hdr[size_t(y) * width * 3]), std::streamsize(width) * 12);
    } else {
        if (rgb.size() != size_t(width) * height * 3) return false;
        f << "P6\n" << width << " " << height << "\n255\n";
        f.write(reinterpret_cast<const char*>(rgb.data()), std::streamsize(rgb.size()));
    }
    return bool(f);
}

// ================================================================ renderer
struct OptixRenderer::Impl {
    Config cfg;
    CUdevice device = 0;
    CUcontext context = nullptr;
    CUstream stream = nullptr;
    OptixDeviceContext optix = nullptr;
    OptixModule module = nullptr;
    OptixPipeline pipeline = nullptr;
    OptixProgramGroup pgPath = nullptr, pgResolve = nullptr, pgDisplay = nullptr, pgMiss = nullptr, pgRadiance = nullptr, pgShadow = nullptr;
    Buffer sbtBuffer, paramsBuffer;
    OptixShaderBindingTable sbt[3] = {};

    std::vector<Accel> scenes;
    std::vector<Instance> instances;
    std::map<std::string, int> textureIds;
    std::vector<Texture> textures;
    bool tablesDirty = true, lightsDirty = true, lightsBuilt = false;
    std::vector<sh::AreaLight> builtLights;  // what the tables on the GPU were built from

    Buffer geomTable, matTable, texTable, instTable, lightTable, nodeTable, trailTable;
    Buffer iasInstances, iasMotion, ias, iasTemp;
    std::vector<rt::InstData> instData, prevInstData;
    Buffer prevInstTable;
    std::vector<int> lightBase;
    size_t nLights = 0, nNodes = 0;
    double origin[3] = {0, 0, 0};

    int width = 0, height = 0;
    Buffer sum, sumAlbedo, sumNormal, color, albedo, normal, flow, ldr;
    Buffer outputs[2], guides[2], denoiserState, denoiserScratch;
    OptixDenoiser denoiser = nullptr;
    int denoiserKind = -1;  // -1 none, 0 still, 1 temporal
    bool denoiserBroken = false;
    Oidn oidn;
    int denoiserSlot = 0;
    size_t guidePixel = 0, stateBytes = 0, scratchBytes = 0;
    bool historyValid = false;
    rt::CamData prevCam = {};

    void say(const std::string& s) const {
        if (cfg.verbose) std::fprintf(stderr, "[render] %s\n", s.c_str());
    }

    explicit Impl(const Config& c) : cfg(c) {
        cuda.load();
        CU(cuInit, 0);
        int version = 0, count = 0;
        CU(cuDriverGetVersion, &version);
        CU(cuDeviceGetCount, &count);
        if (cfg.device >= count) fail("GPU " + std::to_string(cfg.device) + " not present, found " + std::to_string(count));
        CU(cuDeviceGet, &device, cfg.device);
        char name[128] = {};
        CU(cuDeviceGetName, name, int(sizeof name) - 1, device);
        CU(cuDevicePrimaryCtxRetain, &context, device);
        CU(cuCtxSetCurrent, context);
        CU(cuStreamCreate, &stream, CU_STREAM_DEFAULT);

        OptixResult r = optixInit();
        if (r == OPTIX_ERROR_UNSUPPORTED_ABI_VERSION)
            fail("the driver is too old for OptiX " + std::to_string(OPTIX_VERSION) + " headers; 9.1 needs R590 or newer");
        if (r != OPTIX_SUCCESS)
            fail("optixInit returned " + std::to_string(int(r)) +
                 "; libnvoptix.so.1 is probably not mounted (container needs NVIDIA_DRIVER_CAPABILITIES=all)");
        OptixDeviceContextOptions options = {};
        options.logCallbackFunction = logCallback;
        options.logCallbackLevel = cfg.validate ? 4 : 2;
        options.validationMode = cfg.validate ? OPTIX_DEVICE_CONTEXT_VALIDATION_MODE_ALL : OPTIX_DEVICE_CONTEXT_VALIDATION_MODE_OFF;
        OX(optixDeviceContextCreate(context, &options, &optix));
        unsigned rtcore = 0;
        OX(optixDeviceContextGetProperty(optix, OPTIX_DEVICE_PROPERTY_RTCORE_VERSION, &rtcore, sizeof rtcore));
        say(std::string(name) + ", CUDA driver API " + std::to_string(version) + ", OptiX " + std::to_string(OPTIX_VERSION) +
            ", RT core version " + std::to_string(rtcore) + (rtcore ? "" : " (no RT cores: tracing will be slow)"));
        createPipeline();
    }

    ~Impl() {
        if (stream) cuda.p_cuStreamSynchronize(stream);
        for (Texture& t : textures) {
            if (t.object) cuda.p_cuTexObjectDestroy(t.object);
            if (t.array) cuda.p_cuMipmappedArrayDestroy(t.array);
        }
        if (denoiser) optixDenoiserDestroy(denoiser);
        if (pipeline) optixPipelineDestroy(pipeline);
        for (OptixProgramGroup g : {pgPath, pgResolve, pgDisplay, pgMiss, pgRadiance, pgShadow})
            if (g) optixProgramGroupDestroy(g);
        if (module) optixModuleDestroy(module);
        if (optix) optixDeviceContextDestroy(optix);
        if (stream) cuda.p_cuStreamDestroy(stream);
        // The primary context stays retained: device buffers are released by member destructors after this body.
    }

    void sync() { CU(cuStreamSynchronize, stream); }

    void createPipeline() {
        std::ifstream f(cfg.deviceIR, std::ios::binary);
        if (!f) fail("cannot open device code " + cfg.deviceIR + "; run optix_build.sh");
        const std::string ir((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
        const double t0 = now();
        char log[8192];
        size_t logSize = sizeof log;

        OptixModuleCompileOptions module_ = {};
        module_.maxRegisterCount = OPTIX_COMPILE_DEFAULT_MAX_REGISTER_COUNT;
        module_.optLevel = OPTIX_COMPILE_OPTIMIZATION_DEFAULT;
        module_.debugLevel = OPTIX_COMPILE_DEBUG_LEVEL_NONE;
        OptixPipelineCompileOptions compile = {};
        compile.usesMotionBlur = 1;
        compile.traversableGraphFlags = OPTIX_TRAVERSABLE_GRAPH_FLAG_ALLOW_ANY;
        compile.numPayloadValues = 3;
        compile.numAttributeValues = 2;
        compile.exceptionFlags = cfg.validate ? OPTIX_EXCEPTION_FLAG_STACK_OVERFLOW | OPTIX_EXCEPTION_FLAG_TRACE_DEPTH : OPTIX_EXCEPTION_FLAG_NONE;
        compile.pipelineLaunchParamsVariableName = "params";
        compile.pipelineLaunchParamsSizeInBytes = sizeof(rt::Params);
        compile.usesPrimitiveTypeFlags = OPTIX_PRIMITIVE_TYPE_FLAGS_TRIANGLE;

        OptixResult r = optixModuleCreate(optix, &module_, &compile, ir.data(), ir.size(), log, &logSize, &module);
        if (r != OPTIX_SUCCESS) fail(std::string("optixModuleCreate: ") + optixGetErrorName(r) + "\n" + std::string(log, std::min(logSize, sizeof log)));

        auto group = [&](OptixProgramGroupKind kind, const char* entry, OptixProgramGroup* out) {
            OptixProgramGroupDesc d = {};
            d.kind = kind;
            if (kind == OPTIX_PROGRAM_GROUP_KIND_RAYGEN) { d.raygen.module = module; d.raygen.entryFunctionName = entry; }
            if (kind == OPTIX_PROGRAM_GROUP_KIND_MISS) { d.miss.module = module; d.miss.entryFunctionName = entry; }
            if (kind == OPTIX_PROGRAM_GROUP_KIND_HITGROUP && entry) { d.hitgroup.moduleAH = module; d.hitgroup.entryFunctionNameAH = entry; }
            OptixProgramGroupOptions o = {};
            size_t n = sizeof log;
            OptixResult e = optixProgramGroupCreate(optix, &d, 1, &o, log, &n, out);
            if (e != OPTIX_SUCCESS) fail(std::string("program group ") + (entry ? entry : "radiance") + ": " + optixGetErrorName(e) + "\n" + std::string(log, std::min(n, sizeof log)));
        };
        group(OPTIX_PROGRAM_GROUP_KIND_RAYGEN, "__raygen__path", &pgPath);
        group(OPTIX_PROGRAM_GROUP_KIND_RAYGEN, "__raygen__resolve", &pgResolve);
        group(OPTIX_PROGRAM_GROUP_KIND_RAYGEN, "__raygen__display", &pgDisplay);
        group(OPTIX_PROGRAM_GROUP_KIND_MISS, "__miss__none", &pgMiss);
        group(OPTIX_PROGRAM_GROUP_KIND_HITGROUP, nullptr, &pgRadiance);
        group(OPTIX_PROGRAM_GROUP_KIND_HITGROUP, "__anyhit__shadow", &pgShadow);

        const OptixProgramGroup groups[] = {pgPath, pgResolve, pgDisplay, pgMiss, pgRadiance, pgShadow};
        OptixPipelineLinkOptions link = {};
        link.maxTraceDepth = 1;
#if OPTIX_VERSION >= 90100
        link.maxTraversableGraphDepth = 3;  // instance level, motion transform, geometry
#endif
        logSize = sizeof log;
        r = optixPipelineCreate(optix, &compile, &link, groups, 6, log, &logSize, &pipeline);
        if (r != OPTIX_SUCCESS) fail(std::string("optixPipelineCreate: ") + optixGetErrorName(r) + "\n" + std::string(log, std::min(logSize, sizeof log)));
#if OPTIX_VERSION < 90100
        {
            unsigned continuation = 0;
            for (OptixProgramGroup g : groups) {
                OptixStackSizes z = {};
                OX(optixProgramGroupGetStackSize(g, &z, pipeline));
                continuation = std::max(continuation, z.cssRG + std::max({z.cssMS, z.cssCH, z.cssAH + z.cssIS}));
            }
            OX(optixPipelineSetStackSize(pipeline, 0, 0, continuation + 512, 3));
        }
#endif
        // Records: 3 raygen, 2 miss, 4 hit (opaque and glass geometry, times radiance and shadow rays).
        Record rec[9];
        const OptixProgramGroup order[9] = {pgPath, pgResolve, pgDisplay, pgMiss, pgMiss, pgRadiance, pgShadow, pgRadiance, pgShadow};
        for (int i = 0; i < 9; i++) OX(optixSbtRecordPackHeader(order[i], &rec[i]));
        sbtBuffer.upload(rec, sizeof rec);
        for (int i = 0; i < 3; i++) {
            sbt[i].raygenRecord = sbtBuffer.ptr + i * sizeof(Record);
            sbt[i].missRecordBase = sbtBuffer.ptr + 3 * sizeof(Record);
            sbt[i].missRecordStrideInBytes = sizeof(Record);
            sbt[i].missRecordCount = 2;
            sbt[i].hitgroupRecordBase = sbtBuffer.ptr + 5 * sizeof(Record);
            sbt[i].hitgroupRecordStrideInBytes = sizeof(Record);
            sbt[i].hitgroupRecordCount = 4;
        }
        char line[128];
        std::snprintf(line, sizeof line, "pipeline ready in %.1f s", now() - t0);
        say(line);
    }

    // ------------------------------------------------------------ textures
    int texture(const std::string& name) {
        auto it = textureIds.find(name);
        if (it != textureIds.end()) return it->second;
        const std::string path = name.empty() || name[0] == '/' ? name : cfg.assetRoot + "/" + name;
        sh::Image base = sh::loadPPM(path);
        if (!base.ok()) fail("texture " + (base.error.empty() ? path : base.error));
        const std::vector<sh::Image> mips = sh::buildMips(std::move(base));
        Texture t;
        CUDA_ARRAY3D_DESCRIPTOR a = {};
        a.Width = mips[0].w;
        a.Height = mips[0].h;
        a.Format = CU_AD_FORMAT_UNSIGNED_INT8;
        a.NumChannels = 4;
        CU(cuMipmappedArrayCreate, &t.array, &a, unsigned(mips.size()));
        for (size_t i = 0; i < mips.size(); i++) {
            CUarray level;
            CU(cuMipmappedArrayGetLevel, &level, t.array, unsigned(i));
            CUDA_MEMCPY2D c = {};
            c.srcMemoryType = CU_MEMORYTYPE_HOST;
            c.srcHost = mips[i].px.data();
            c.srcPitch = size_t(mips[i].w) * 4;
            c.dstMemoryType = CU_MEMORYTYPE_ARRAY;
            c.dstArray = level;
            c.WidthInBytes = size_t(mips[i].w) * 4;
            c.Height = mips[i].h;
            CU(cuMemcpy2D, &c);
        }
        CUDA_RESOURCE_DESC res = {};
        res.resType = CU_RESOURCE_TYPE_MIPMAPPED_ARRAY;
        res.res.mipmap.hMipmappedArray = t.array;
        CUDA_TEXTURE_DESC d = {};
        d.addressMode[0] = d.addressMode[1] = d.addressMode[2] = CU_TR_ADDRESS_MODE_WRAP;
        d.filterMode = CU_TR_FILTER_MODE_LINEAR;
        d.mipmapFilterMode = CU_TR_FILTER_MODE_LINEAR;
        d.flags = CU_TRSF_NORMALIZED_COORDINATES | CU_TRSF_SRGB;
        d.maxMipmapLevelClamp = float(mips.size() - 1);
        d.maxAnisotropy = 1;
        CU(cuTexObjectCreate, &t.object, &res, &d, nullptr);
        t.maxDim = float(std::max(mips[0].w, mips[0].h));
        textures.push_back(t);
        tablesDirty = true;
        say("texture " + name + " " + std::to_string(mips[0].w) + "x" + std::to_string(mips[0].h));
        return textureIds[name] = int(textures.size()) - 1;
    }

    // ------------------------------------------------------------ geometry
    Staging stagePos, stageAttr;
    Accel build(const Scene* const* keys, size_t nKeys) {
        const double t0 = now();
        Scene base = *keys[0];
        const size_t declared = base.tris.size();
        if (!declared) fail("scene has no triangles");
        for (size_t k = 1; k < nKeys; k++) {
            if (keys[k]->tris.size() != declared)
                fail("motion key " + std::to_string(k) + " has " + std::to_string(keys[k]->tris.size()) + " triangles, key 0 has " + std::to_string(declared));
        }
        for (const Tri& t : base.tris)
            if (t.mat < 0 || t.mat >= int(base.mats.size())) fail("triangle with material " + std::to_string(t.mat) + " of " + std::to_string(base.mats.size()));
        const Emitters em = collectEmitters(base);
        const size_t n = base.tris.size();
        if (nKeys > 1 && n != declared) fail("rect lights without geometry are not supported in motion-key scenes");

        // Opaque triangles first; only glass runs any-hit.
        std::vector<uint32_t> order(n);
        std::iota(order.begin(), order.end(), 0u);
        const auto split = std::stable_partition(order.begin(), order.end(), [&](uint32_t i) { return base.mats[base.tris[i].mat].finish != GLASS; });
        const size_t nOpaque = size_t(split - order.begin());

        const size_t total = n * nKeys;
        float* const pos = stagePos.get<float>(total * 9);
        rt::TriAttr* const attr = stageAttr.get<rt::TriAttr>(total);
        std::atomic<size_t> bad{0};
        std::atomic<bool> mixed{false};
        inBlocks(total, [&](size_t from, size_t to) {
            size_t lost = 0;
            for (size_t s = from; s < to; s++) {
                const size_t k = s / n, i = s % n;
                const Tri& t = (k ? keys[k]->tris : base.tris)[order[i]];
                const Vert* v[3] = {&t.a, &t.b, &t.c};
                float* p = pos + s * 9;
                rt::TriAttr& a = attr[s];
                if (k && t.mat != base.tris[order[i]].mat) mixed = true;
                const bool ok = finite(v[0]->p) && finite(v[1]->p) && finite(v[2]->p);
                lost += !ok;
                for (int c = 0; c < 3; c++) {
                    const V q = ok ? v[c]->p : V{};
                    p[c * 3] = q.x; p[c * 3 + 1] = q.y; p[c * 3 + 2] = q.z;
                    a.n[c] = octEncode(v[c]->n);
                    a.uv[c * 2] = v[c]->uv.u;
                    a.uv[c * 2 + 1] = v[c]->uv.v;
                }
                a.mat = t.mat;
                a.light = em.ofTri[order[i]];
            }
            bad += lost;
        });
        if (mixed) fail("motion keys disagree on triangle order; keep the topology identical");
        if (bad) say("WARNING: " + std::to_string(bad.load()) + " triangles with non-finite vertices were collapsed");

        Accel out;
        out.nTris = uint32_t(n);
        out.nKeys = uint32_t(nKeys);
        out.mats = base.mats;
        out.lights = em.lights;
        for (const std::string& name : base.textures) out.tex.push_back(texture(name));
        for (Mat& m : out.mats) {
            if (m.tex >= int(out.tex.size())) fail("material refers to texture " + std::to_string(m.tex) + " of " + std::to_string(out.tex.size()));
            if (m.tex >= 0) m.tex = out.tex[m.tex];
        }
        out.pos.upload(pos, total * 9 * sizeof(float));
        out.attr.upload(attr, total * sizeof(rt::TriAttr));
        stagePos.trim(size_t(1) << 30);
        stageAttr.trim(size_t(1) << 30);

        std::vector<CUdeviceptr> ptr[2];
        const size_t start[2] = {0, nOpaque}, count[2] = {nOpaque, n - nOpaque};
        const unsigned flags[2] = {OPTIX_GEOMETRY_FLAG_DISABLE_ANYHIT, OPTIX_GEOMETRY_FLAG_REQUIRE_SINGLE_ANYHIT_CALL};
        OptixBuildInput in[2] = {};
        int nIn = 0;
        for (int g = 0; g < 2; g++) {
            if (!count[g]) continue;
            for (size_t k = 0; k < nKeys; k++) ptr[g].push_back(out.pos.ptr + (k * n + start[g]) * 36);
            OptixBuildInput& b = in[nIn++];
            b.type = OPTIX_BUILD_INPUT_TYPE_TRIANGLES;
            b.triangleArray.vertexBuffers = ptr[g].data();
            b.triangleArray.numVertices = unsigned(count[g] * 3);
            b.triangleArray.vertexFormat = OPTIX_VERTEX_FORMAT_FLOAT3;
            b.triangleArray.vertexStrideInBytes = 12;
            b.triangleArray.flags = &flags[g];
            b.triangleArray.numSbtRecords = 1;
            b.triangleArray.primitiveIndexOffset = unsigned(start[g]);
        }
        OptixAccelBuildOptions o = {};
        o.buildFlags = OPTIX_BUILD_FLAG_PREFER_FAST_TRACE | OPTIX_BUILD_FLAG_ALLOW_COMPACTION;
        o.operation = OPTIX_BUILD_OPERATION_BUILD;
        if (nKeys > 1) {
            o.motionOptions.numKeys = (unsigned short)nKeys;
            o.motionOptions.timeBegin = 0;
            o.motionOptions.timeEnd = 1;
        }
        OptixAccelBufferSizes sizes = {};
        OX(optixAccelComputeMemoryUsage(optix, &o, in, nIn, &sizes));
        Buffer temp, full, compacted;
        temp.reserve(sizes.tempSizeInBytes);
        full.reserve(sizes.outputSizeInBytes);
        compacted.reserve(8);
        OptixAccelEmitDesc emit = {};
        emit.type = OPTIX_PROPERTY_TYPE_COMPACTED_SIZE;
        emit.result = compacted.ptr;
        OX(optixAccelBuild(optix, stream, &o, in, nIn, temp.ptr, sizes.tempSizeInBytes, full.ptr, sizes.outputSizeInBytes, &out.handle, &emit, 1));
        sync();
        uint64_t small = 0;
        CU(cuMemcpyDtoH, &small, compacted.ptr, 8);
        if (small && small < sizes.outputSizeInBytes) {
            out.gas.reserve(small);
            OX(optixAccelCompact(optix, stream, out.handle, out.gas.ptr, small, &out.handle));
            sync();
        } else {
            out.gas = std::move(full);
        }
        char line[320];
        std::snprintf(line, sizeof line, "scene: %zu triangles (%zu glass), %zu key(s), %zu materials, lights: %zu declared, %zu quads promoted (%.2f%% of candidate power), %zu triangles hit-only; %.0f MB, %.2f s",
                      n, n - nOpaque, nKeys, out.mats.size(), em.declared, em.promoted, em.kept * 100, em.hitOnly,
                      double(out.gas.size + out.pos.size + out.attr.size) / 1e6, now() - t0);
        say(line);
        tablesDirty = lightsDirty = true;
        return out;
    }

    void uploadTables() {
        if (!tablesDirty) return;
        std::vector<sh::Material> mats;
        std::vector<rt::GeomData> geoms;
        for (const Accel& a : scenes) {
            rt::GeomData g = {};
            g.pos = a.pos.as<const float>();
            g.attr = a.attr.as<const rt::TriAttr>();
            g.nTris = a.nTris;
            g.nKeys = a.nKeys;
            g.matBase = int(mats.size());
            geoms.push_back(g);
            for (const Mat& m : a.mats) {
                sh::Material d = {};
                d.color = toF3(m.color);
                d.rough = m.rough;
                d.emit = toF3(m.emit);
                d.metal = m.metal;
                d.coat = m.coat;
                d.finish = m.finish;
                d.tex = m.tex;
                d.light = -1;
                mats.push_back(d);
            }
        }
        std::vector<rt::TexData> tex;
        for (const Texture& t : textures) tex.push_back({t.object, t.maxDim, 0});
        geomTable.upload(geoms);
        matTable.upload(mats);
        texTable.upload(tex);
        tablesDirty = false;
    }

    // ------------------------------------------------------------ per-frame scene graph
    void buildFrame(const Camera& cam) {
        for (const Instance& i : instances)
            if (i.scene < 0 || i.scene >= int(scenes.size())) fail("instance refers to unknown scene " + std::to_string(i.scene));
        if (instances.empty()) fail("no instances set");
        if (cam.parent >= int(instances.size())) fail("camera parent " + std::to_string(cam.parent) + " is not an instance");
        const bool noParent = cam.parent < 0;
        const D3 eye = xfPoint(noParent ? Xform() : instances[cam.parent].open, toD(cam.eye));
        // Snap to a coarse grid so the static light tree survives small camera moves.
        const double grid = 64, e[3] = {eye.x, eye.y, eye.z};
        double snapped[3];
        for (int i = 0; i < 3; i++) snapped[i] = std::round(e[i] / grid) * grid;
        if (std::memcmp(snapped, origin, sizeof origin)) {
            std::copy(snapped, snapped + 3, origin);
            lightsDirty = true;
        }

        if (lightsDirty) {
            // Rebuilding the car or wheels lands here every frame, usually with the very same lights. The tree depends on
            // nothing else, so an identical list keeps the tables that are already on the GPU.
            std::vector<sh::AreaLight> lights = gatherLights(instances, scenes, origin, lightBase);
            lightsDirty = !lightsBuilt || !sameLights(lights, builtLights);
            if (lightsDirty) builtLights = std::move(lights);
        }
        if (lightsDirty) {
            const std::vector<sh::AreaLight>& lights = builtLights;
            lightsBuilt = false;  // stays false if anything below throws
            const double t0 = now();
            const sh::LightTree tree = sh::buildLightTree(lights);
            if (tree.depth > 32) fail("light tree is " + std::to_string(tree.depth) + " levels deep; its 32-bit trails would overflow");
            lightTable.upload(lights);
            nodeTable.upload(tree.nodes);
            trailTable.upload(tree.trails);
            nLights = lights.size();
            nNodes = tree.nodes.size();
            lightsDirty = false;
            lightsBuilt = true;
            char line[128];
            std::snprintf(line, sizeof line, "light tree: %zu sampled emitters, %zu nodes, %.0f ms", nLights, nNodes, (now() - t0) * 1e3);
            say(line);
        }

        instData.assign(instances.size(), {});
        std::vector<OptixInstance> ox(instances.size());
        std::vector<OptixMatrixMotionTransform> motion;
        std::vector<size_t> motionOf;
        for (size_t i = 0; i < instances.size(); i++) {
            const Instance& in = instances[i];
            rt::InstData& d = instData[i];
            for (int j = 0; j < 12; j++) {
                const double shift = j % 4 == 3 ? origin[j / 4] : 0;
                d.o2w[0][j] = float(in.open.m[j] - shift);
                d.o2w[1][j] = in.moving ? float(in.close.m[j] - shift) : d.o2w[0][j];
            }
            d.geom = uint32_t(in.scene);
            d.lightBase = lightBase[i];
            d.moving = in.moving;
            OptixInstance& o = ox[i];
            o = {};
            o.instanceId = unsigned(i);
            o.visibilityMask = 255;
            o.flags = OPTIX_INSTANCE_FLAG_NONE;
            if (in.moving) {
                OptixMatrixMotionTransform m = {};
                m.child = scenes[in.scene].handle;
                m.motionOptions.numKeys = 2;
                m.motionOptions.timeBegin = 0;
                m.motionOptions.timeEnd = 1;
                std::memcpy(m.transform, d.o2w, sizeof d.o2w);
                motion.push_back(m);
                motionOf.push_back(i);
                const float identity[12] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0};
                std::copy(identity, identity + 12, o.transform);
            } else {
                std::copy(d.o2w[0], d.o2w[0] + 12, o.transform);
                o.traversableHandle = scenes[in.scene].handle;
            }
        }
        if (!motion.empty()) {
            constexpr size_t stride = (sizeof(OptixMatrixMotionTransform) + OPTIX_TRANSFORM_BYTE_ALIGNMENT - 1) / OPTIX_TRANSFORM_BYTE_ALIGNMENT * OPTIX_TRANSFORM_BYTE_ALIGNMENT;
            std::vector<char> bytes(stride * motion.size());
            for (size_t i = 0; i < motion.size(); i++) std::memcpy(&bytes[i * stride], &motion[i], sizeof motion[i]);
            iasMotion.upload(bytes);
            for (size_t i = 0; i < motion.size(); i++)
                OX(optixConvertPointerToTraversableHandle(optix, iasMotion.ptr + i * stride, OPTIX_TRAVERSABLE_TYPE_MATRIX_MOTION_TRANSFORM, &ox[motionOf[i]].traversableHandle));
        }
        iasInstances.upload(ox);
        instTable.upload(instData);

        OptixBuildInput in = {};
        in.type = OPTIX_BUILD_INPUT_TYPE_INSTANCES;
        in.instanceArray.instances = iasInstances.ptr;
        in.instanceArray.numInstances = unsigned(ox.size());
        OptixAccelBuildOptions o = {};
        o.buildFlags = OPTIX_BUILD_FLAG_PREFER_FAST_TRACE;
        o.operation = OPTIX_BUILD_OPERATION_BUILD;
        OptixAccelBufferSizes sizes = {};
        OX(optixAccelComputeMemoryUsage(optix, &o, &in, 1, &sizes));
        iasTemp.reserve(sizes.tempSizeInBytes);
        ias.reserve(sizes.outputSizeInBytes);
        OX(optixAccelBuild(optix, stream, &o, &in, 1, iasTemp.ptr, iasTemp.size, ias.ptr, ias.size, &iasHandle, nullptr, 0));
    }
    OptixTraversableHandle iasHandle = 0;

    rt::CamData cameraData(const Camera& c, int width, int height) const {
        if (!(c.vfov > 0 && c.vfov < PI)) fail("camera vfov must be in radians, between 0 and pi");
        if (c.lensRadius > 0 && !(c.focus > 0)) fail("camera focus distance must be positive");
        rt::CamData d = {};
        d.aspect = float(width) / height;
        d.tanHalf = std::tan(c.vfov * .5f);
        d.lensRadius = std::max(0.f, c.lensRadius);
        d.focus = c.focus;
        d.blades = c.blades;
        d.k1 = c.k1;
        d.k2 = c.k2;
        d.spread = 2 * d.tanHalf / height;
        // The distortion must stay invertible out to the image corner.
        const float corner = std::sqrt(1 + d.aspect * d.aspect) * 1.01f;
        float reached = 0;
        for (float r = 0; r < 4 * corner && reached < corner; r += .01f) {
            const float r2 = r * r;
            if (1 + r2 * (3 * c.k1 + r2 * 5 * c.k2) < .05f) break;
            reached = r * (1 + r2 * (c.k1 + r2 * c.k2));
        }
        if (reached < corner) fail("lens distortion k1/k2 folds over before the image corner; reduce |k1| or add positive k2");
        for (int k = 0; k < 2; k++) {
            const bool late = k == 1;
            const V eye = late && c.moving ? c.eyeClose : c.eye, target = late && c.moving ? c.targetClose : c.target;
            const V f = unit(target - eye), r = unit(cross(f, c.up)), u = cross(r, f);
            if (len(f) < .5f || len(r) < .5f) fail("camera eye, target and up are degenerate");
            Xform x;
            if (c.parent >= 0) {
                const Instance& in = instances[c.parent];
                x = late && in.moving ? in.close : in.open;
            }
            const D3 p = xfPoint(x, toD(eye)), R = xfVector(x, toD(r)), U = xfVector(x, toD(u)), F = xfVector(x, toD(f));
            const double e[3] = {p.x - origin[0], p.y - origin[1], p.z - origin[2]}, rr[3] = {R.x, R.y, R.z}, uu[3] = {U.x, U.y, U.z}, ff[3] = {F.x, F.y, F.z};
            for (int i = 0; i < 3; i++) {
                d.eye[k][i] = float(e[i]);
                d.right[k][i] = float(rr[i]);
                d.up[k][i] = float(uu[i]);
                d.fwd[k][i] = float(ff[i]);
            }
        }
        return d;
    }

    // ------------------------------------------------------------ film buffers and denoiser
    void resize(int w, int h) {
        if (w == width && h == height) return;
        if (w < 16 || h < 16) fail("image is too small");
        const size_t n = size_t(w) * h;
        for (Buffer* b : {&sum, &sumAlbedo, &sumNormal, &color, &albedo, &normal, &outputs[0], &outputs[1]}) {
            b->release();
            b->reserve(n * 16);
        }
        flow.release();
        flow.reserve(n * 8);
        ldr.release();
        ldr.reserve(n * 4);
        width = w;
        height = h;
        dropDenoiser();
    }
    void dropDenoiser() {
        if (denoiser) optixDenoiserDestroy(denoiser);
        denoiser = nullptr;
        denoiserKind = -1;
        historyValid = false;
    }
    bool prepareDenoiser(bool temporal) {
        if (denoiserBroken) return false;
        if (denoiserKind == int(temporal)) return true;
        dropDenoiser();
        OptixDenoiserOptions o = {};
        o.guideAlbedo = o.guideNormal = 1;
        o.denoiseAlpha = OPTIX_DENOISER_ALPHA_MODE_COPY;
        OptixDenoiserSizes z = {};
        OptixResult r = optixDenoiserCreate(optix, temporal ? OPTIX_DENOISER_MODEL_KIND_TEMPORAL_AOV : OPTIX_DENOISER_MODEL_KIND_AOV, &o, &denoiser);
        if (r == OPTIX_SUCCESS) r = optixDenoiserComputeMemoryResources(denoiser, width, height, &z);
        if (r == OPTIX_SUCCESS) {
            stateBytes = z.stateSizeInBytes;
            scratchBytes = z.withoutOverlapScratchSizeInBytes;
            denoiserState.reserve(stateBytes);
            denoiserScratch.reserve(scratchBytes);
            r = optixDenoiserSetup(denoiser, stream, width, height, denoiserState.ptr, stateBytes, denoiserScratch.ptr, scratchBytes);
        }
        if (r != OPTIX_SUCCESS) {
            say(std::string("WARNING: denoiser unavailable (") + optixGetErrorName(r) + "), probably because nvoptix.bin is not mounted. Trying Open Image Denoise.");
            dropDenoiser();
            denoiserBroken = true;
            return false;
        }
        if (temporal) {
            guidePixel = z.internalGuideLayerPixelSizeInBytes;
            for (Buffer& b : guides) {
                b.release();
                b.reserve(size_t(width) * height * guidePixel);
                CU(cuMemsetD8, b.ptr, 0, b.size);
            }
        }
        denoiserKind = int(temporal);
        return true;
    }
    OptixImage2D image(const Buffer& b, OptixPixelFormat format, size_t pixel) const {
        OptixImage2D i = {};
        i.data = b.ptr;
        i.width = unsigned(width);
        i.height = unsigned(height);
        i.pixelStrideInBytes = unsigned(pixel);
        i.rowStrideInBytes = unsigned(pixel * width);
        i.format = format;
        return i;
    }
    // Returns the buffer holding the denoised image.
    Buffer& denoise(bool temporal, bool usePrevious, float blend) {
        const int cur = denoiserSlot ^= 1, old = cur ^ 1;
        OptixDenoiserGuideLayer g = {};
        g.albedo = image(albedo, OPTIX_PIXEL_FORMAT_FLOAT4, 16);
        g.normal = image(normal, OPTIX_PIXEL_FORMAT_FLOAT4, 16);
        OptixDenoiserLayer l = {};
        l.input = image(color, OPTIX_PIXEL_FORMAT_FLOAT4, 16);
        l.output = image(outputs[cur], OPTIX_PIXEL_FORMAT_FLOAT4, 16);
        OptixDenoiserParams p = {};
        p.blendFactor = blend;
        if (temporal) {
            g.flow = image(flow, OPTIX_PIXEL_FORMAT_FLOAT2, 8);
            g.previousOutputInternalGuideLayer = image(guides[old], OPTIX_PIXEL_FORMAT_INTERNAL_GUIDE_LAYER, guidePixel);
            g.outputInternalGuideLayer = image(guides[cur], OPTIX_PIXEL_FORMAT_INTERNAL_GUIDE_LAYER, guidePixel);
            l.previousOutput = usePrevious ? image(outputs[old], OPTIX_PIXEL_FORMAT_FLOAT4, 16) : l.input;
            p.temporalModeUsePreviousLayers = usePrevious;
        }
        OX(optixDenoiserInvoke(denoiser, stream, &p, denoiserState.ptr, stateBytes, &g, &l, 1, 0, 0, denoiserScratch.ptr, scratchBytes));
        return outputs[cur];
    }

    // Same job on the host with Open Image Denoise. The result goes to outputs[0].
    bool denoiseFallback(float blend) {
        if (!oidn.error.empty()) return false;  // already reported
        const size_t n = size_t(width) * height * 4;
        std::vector<float> c(n), a(n), nrm(n), out(n);
        CU(cuMemcpyDtoH, c.data(), color.ptr, n * 4);
        CU(cuMemcpyDtoH, a.data(), albedo.ptr, n * 4);
        CU(cuMemcpyDtoH, nrm.data(), normal.ptr, n * 4);
        const bool ok = oidn.run(width, height, c.data(), a.data(), nrm.data(), out.data(), cfg.device);
        CU(cuCtxSetCurrent, context);
        if (!ok) {
            say("WARNING: Open Image Denoise unavailable (" + oidn.error + "); images are raw");
            return false;
        }
        if (blend > 0)
            for (size_t i = 0; i < n; i++) out[i] += (c[i] - out[i]) * blend;
        CU(cuMemcpyHtoD, outputs[0].ptr, out.data(), n * 4);
        return true;
    }

    // The default size is the whole film. A smaller launch starts at p.left, p.top.
    void launch(int program, const rt::Params& p, int w = 0, int h = 0) {
        // The previous launch reads the same buffer, so wait for it before overwriting.
        sync();
        paramsBuffer.upload(&p, sizeof p);
        OX(optixLaunch(pipeline, stream, paramsBuffer.ptr, sizeof p, &sbt[program], unsigned(w ? w : width), unsigned(h ? h : height), 1));
    }

    void render(const Camera& cam, const RenderSettings& s, Film& film) {
        CU(cuCtxSetCurrent, context);
        if (s.spp < 1 || s.passSpp < 1) fail("spp and passSpp must be at least 1");
        if (!std::isfinite(s.timeOpen) || !std::isfinite(s.timeClose) || s.timeClose < s.timeOpen)
            fail("timeOpen and timeClose must be finite, with timeClose not before timeOpen");
        if (!(s.wetness >= 0 && s.wetness <= 1)) fail("wetness must be between 0 and 1");
        const PixelRect& roi = s.roi;
        const bool partial = !roi.empty();
        if (partial && (roi.left < 0 || roi.top < 0 || roi.right > s.width || roi.bottom > s.height)) fail("roi is outside the image");
        if (partial && s.roiBaseSpp < 1) fail("roiBaseSpp must be at least 1");
        const double t0 = now();
        resize(s.width, s.height);
        uploadTables();
        buildFrame(cam);
        const bool wantDenoise = s.denoise && prepareDenoiser(s.temporal);
        const bool reuse = wantDenoise && s.temporal && historyValid && prevInstData.size() == instData.size();
        if (reuse) prevInstTable.upload(prevInstData);

        for (Buffer* b : {&sum, &sumAlbedo, &sumNormal}) CU(cuMemsetD8, b->ptr, 0, b->size);

        rt::Params p = {};
        p.scene = iasHandle;
        p.world.mats = matTable.as<const sh::Material>();
        p.world.lights = lightTable.as<const sh::AreaLight>();
        p.world.nodes = nodeTable.as<const sh::LightNode>();
        p.world.trails = trailTable.as<const uint32_t>();
        p.world.nLights = int(nLights);
        p.world.nNodes = int(nNodes);
        p.world.skyZenith = toF3(s.skyZenith);
        p.world.skyHorizon = toF3(s.skyHorizon);
        p.world.maxDepth = s.maxDepth;
        p.world.clampIndirect = s.clampIndirect;
        p.world.regularize = s.regularize;
        p.world.mode = sh::MODE_MIS;
        p.world.wetness = s.wetness;
        p.geoms = geomTable.as<const rt::GeomData>();
        p.insts = instTable.as<const rt::InstData>();
        p.prevInsts = reuse ? prevInstTable.as<const rt::InstData>() : nullptr;
        p.texs = texTable.as<const rt::TexData>();
        p.cam = cameraData(cam, width, height);
        if (s.refraction.bend != 0) {
            if (cam.parent >= 0) fail("refraction needs a camera that is fixed in the world");
            const V e = cam.moving ? (cam.eye + cam.eyeClose) * .5f : cam.eye;
            const double eye[3] = {e.x, e.y, e.z};
            if (!air::settle(s.refraction, eye, .5 * (s.timeOpen + s.timeClose), p.air)) fail("refraction settings are out of range");
        }
        p.prevCam = prevCam;
        p.sum = sum.as<float4>();
        p.sumAlbedo = sumAlbedo.as<float4>();
        p.sumNormal = sumNormal.as<float4>();
        p.color = color.as<float4>();
        p.albedo = albedo.as<float4>();
        p.normal = normal.as<float4>();
        p.flow = flow.as<float2>();
        p.ldr = ldr.as<uchar4>();
        p.width = width;
        p.height = height;
        p.frame = s.frame;
        p.timeOpen = float(s.timeOpen);
        p.timeClose = float(s.timeClose);
        // Sample numbers are absolute and sums are kept per pixel, so splitting the passes differently changes nothing.
        const int everywhere = partial ? std::min(s.spp, s.roiBaseSpp) : s.spp;
        for (int done = 0; done < s.spp;) {
            const bool full = done < everywhere;
            const int n = std::min(s.passSpp, (full ? everywhere : s.spp) - done);
            p.firstSample = uint32_t(done);
            p.passSpp = uint32_t(n);
            p.left = full ? 0 : roi.left;
            p.top = full ? 0 : roi.top;
            if (full) launch(0, p);
            else launch(0, p, roi.right - roi.left, roi.bottom - roi.top);
            done += n;
        }
        p.left = p.top = 0;
        launch(1, p);
        sync();
        film.traceSec = now() - t0;

        const double t1 = now();
        const Buffer* final = &color;
        const char* method = "none";
        if (wantDenoise) {
            final = &denoise(s.temporal, reuse, s.denoiseBlend);
            method = reuse ? "OptiX temporal" : "OptiX";
        } else if (s.denoise && denoiseFallback(s.denoiseBlend)) {
            final = &outputs[0];
            method = oidn.name.c_str();
        }
        film.denoised = final != &color;
        sync();
        film.denoiseSec = now() - t1;

        const size_t n = size_t(width) * height;
        film.width = width;
        film.height = height;
        std::vector<float> host;
        auto fetch = [&](const Buffer& b, std::vector<float>& rgb, std::vector<float>* w) {
            host.resize(n * 4);
            CU(cuMemcpyDtoH, host.data(), b.ptr, n * 16);
            rgb.resize(n * 3);
            if (w) w->resize(n);
            for (size_t i = 0; i < n; i++) {
                for (int c = 0; c < 3; c++) rgb[i * 3 + c] = host[i * 4 + c];
                if (w) (*w)[i] = host[i * 4 + 3];
            }
        };
        if (s.keepHdr || s.exposure <= 0) fetch(*final, film.hdr, nullptr);
        if (s.keepHdr) {
            if (std::getenv("BH_SURFACE_AUDIT")) fetch(color, film.unsmoothed, nullptr);
            fetch(albedo, film.albedo, nullptr);
            fetch(normal, film.normal, &film.depth);
        }
        film.exposure = s.exposure;
        if (s.exposure <= 0) {
            double sumLog = 0;
            for (size_t i = 0; i < n; i++) sumLog += std::log(1e-4 + std::max(0.f, luminance({film.hdr[i * 3], film.hdr[i * 3 + 1], film.hdr[i * 3 + 2]})));
            film.exposure = float(.13 / std::exp(sumLog / double(n)));
            if (!s.keepHdr) film.hdr.clear();
        }
        p.final = final->as<float4>();
        p.exposure = film.exposure;
        launch(2, p);
        sync();
        std::vector<uint8_t> rgba(n * 4);
        CU(cuMemcpyDtoH, rgba.data(), ldr.ptr, rgba.size());
        film.rgb.resize(n * 3);
        for (size_t i = 0; i < n; i++)
            for (int c = 0; c < 3; c++) film.rgb[i * 3 + c] = rgba[i * 4 + c];

        prevCam = p.cam;
        prevInstData = instData;
        historyValid = wantDenoise && s.temporal;
        const double samples = double(n) * everywhere + (partial ? double(roi.right - roi.left) * (roi.bottom - roi.top) * (s.spp - everywhere) : 0.);
        char line[200];
        std::snprintf(line, sizeof line, "%dx%d %d spp: trace %.2f s (%.0f Msamples/s), denoise %.3f s (%s)", width, height, s.spp, film.traceSec,
                      samples / 1e6 / film.traceSec, film.denoiseSec, method);
        say(line);
        if (partial) {
            std::snprintf(line, sizeof line, "partial retake: %d spp inside x %d-%d, y %d-%d, %d spp elsewhere", s.spp, roi.left, roi.right, roi.top, roi.bottom, everywhere);
            say(line);
        }
    }
};

OptixRenderer::OptixRenderer(const Config& c) : impl(new Impl(c)) {}
OptixRenderer::~OptixRenderer() = default;
int OptixRenderer::addScene(const Scene& s) {
    const Scene* k = &s;
    impl->scenes.push_back(impl->build(&k, 1));
    return int(impl->scenes.size()) - 1;
}
int OptixRenderer::addScene(const std::vector<Scene>& keys) {
    impl->scenes.emplace_back();
    try {
        updateScene(int(impl->scenes.size()) - 1, keys);
    } catch (...) {
        impl->scenes.pop_back();
        throw;
    }
    return int(impl->scenes.size()) - 1;
}
void OptixRenderer::updateScene(int id, const Scene& s) {
    if (id < 0 || id >= int(impl->scenes.size())) fail("updateScene: unknown scene id");
    impl->sync();
    const Scene* k = &s;
    impl->scenes[id] = impl->build(&k, 1);
}
void OptixRenderer::updateScene(int id, const std::vector<Scene>& keys) {
    if (id < 0 || id >= int(impl->scenes.size())) fail("updateScene: unknown scene id");
    if (keys.empty()) fail("updateScene: no motion keys");
    impl->sync();
    std::vector<const Scene*> k;
    for (const Scene& s : keys) k.push_back(&s);
    impl->scenes[id] = impl->build(k.data(), k.size());
}
void OptixRenderer::setInstances(const std::vector<Instance>& v) {
    // Only static emitters are sampled, so moving the car does not touch the light tree.
    auto sampled = [](const Instance& i) { return !i.moving; };
    bool same = v.size() == impl->instances.size();
    for (size_t i = 0; same && i < v.size(); i++) {
        const Instance &a = v[i], &b = impl->instances[i];
        same = a.scene == b.scene && a.moving == b.moving && (!sampled(a) || !std::memcmp(a.open.m, b.open.m, sizeof a.open.m));
    }
    if (!same) impl->lightsDirty = true;
    impl->instances = v;
}
void OptixRenderer::render(const Camera& c, const RenderSettings& s, Film& f) { impl->render(c, s, f); }
void OptixRenderer::resetHistory() { impl->historyValid = false; }

void renderStill(const Scene& world, const Scene& car, const Pose& pose, const Camera& cam, const RenderSettings& settings,
                 const std::string& outPath, const OptixRenderer::Config& config) {
    OptixRenderer r(config);
    std::vector<Instance> in;
    in.push_back({r.addScene(world)});
    if (!car.tris.empty()) in.push_back({r.addScene(car), Xform::car(pose)});
    r.setInstances(in);
    Film film;
    r.render(cam, settings, film);
    if (!film.save(outPath)) fail("could not write " + outPath);
}
