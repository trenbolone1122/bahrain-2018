#pragma once
// Host API of the OptiX 9 renderer. Depends only on scene.h, so callers need no CUDA headers.
//
//   OptixRenderer r({"build/optix_device.optixir", "."});
//   int w = r.addScene(world), c = r.addScene(car);
//   r.setInstances({{w}, {c, Xform::car(poseOpen), Xform::car(poseClose)}});
//   Camera cam; cam.parent = 1; ...            // camera rides on instance 1 (the car)
//   Film film; r.render(cam, settings, film);  // film.hdr linear, film.rgb display sRGB
//
// All failures throw std::runtime_error. There is no CPU fallback.
#include "scene.h"
#include <memory>

// Row-major 3x4 affine, object to world. Double precision: the renderer rebases the world around
// the camera before converting to float, so a car kilometres from the origin keeps sub-micron detail.
struct Xform {
    double m[12] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0};
    // Rz(yaw) * Ry(-pitch) * Rx(roll): pitch positive nose up, roll about +X, yaw about +Z.
    static Xform rigid(double x, double y, double z, double yaw = 0, double pitch = 0, double roll = 0);
    static Xform car(const Pose& p);  // pos + heave on z, yaw, pitch, roll. The pivot is the front axle on the ground.
};

struct Instance {
    int scene = 0;       // id returned by addScene
    Xform open, close;   // transform at shutter open and close; the renderer interpolates matrices linearly
    bool moving = false; // set true when open != close (static instances trace faster)
    Instance() {}
    Instance(int s) : scene(s) {}
    Instance(int s, Xform a) : scene(s), open(a), close(a) {}
    Instance(int s, Xform a, Xform b) : scene(s), open(a), close(b), moving(true) {}
};

struct Camera {
    V eye{4.2f, 3.4f, 1.6f}, target{-1.6f, 0, .45f}, up{0, 0, 1};  // at shutter open, in the parent's frame
    V eyeClose, targetClose;  // at shutter close, only read when `moving`
    bool moving = false;      // camera motion relative to its parent (pans, trackside tracking)
    int parent = -1;          // instance index to ride on (its motion is applied exactly), or -1 for world
    float vfov = .6f;         // vertical field of view, radians
    float lensRadius = 0;     // metres; 0 = pinhole
    float focus = 5;          // focus distance along the optical axis, metres
    int blades = 0;           // aperture polygon sides; below 3 = round
    float k1 = 0, k2 = 0;     // radial distortion, r = undistorted radius / half height; k1 < 0 = barrel
};

struct PixelRect {
    int left = 0, top = 0, right = 0, bottom = 0;  // right and bottom are exclusive
    bool empty() const { return right <= left || bottom <= top; }
};

// Heat shimmer over warm asphalt for very long lenses: camera rays are bent before they are traced. See optix_refract.h.
struct Refraction {
    float bend = 0;               // radians, rms on each axis for an object `typical` metres away; 0 = off, all rays straight
    V along{1, 0, 0};             // level unit view direction the air is laid out along; keep it fixed through a shot
    float typical = 600;          // metres
    float farthest = 900;         // distance assumed for rays that meet the road beyond it or never
    struct Road { float height, fall; } road[2] = {{0, 0}, {0, 0}};  // planes under the view, the upper one counts:
                                  // world z below the camera, and metres lost per metre along the view
    unsigned seed = 1;
};

struct RenderSettings {
    int width = 1920, height = 1080;
    int spp = 256;          // samples per pixel, all taken across the full shutter
    int passSpp = 16;       // samples per GPU launch
    int maxDepth = 6;       // scattering bounces
    float clampIndirect = 20; // luminance cap on each indirect contribution; 0 = unclamped and unbiased
    float regularize = .3f;   // roughens reflections seen after a rough bounce, fewer fireflies; 0 = off
    float exposure = 1;     // linear multiplier before tonemapping; 0 = automatic (for stills only: it can flicker)
    unsigned frame = 0;     // decorrelates noise between frames
    double timeOpen = 0, timeClose = 0;  // absolute lap time in seconds at shutter open and close; moves animated materials
                            // (water), nothing else. Equal values freeze them within the frame.
    V skyZenith{.0016f, .0020f, .0034f}, skyHorizon{.012f, .010f, .010f};  // linear radiance of the night sky
    bool denoise = true;    // OptiX AOV denoiser, or Open Image Denoise when its weights are missing
    bool temporal = false;  // OptiX denoiser only: reuse the previous frame; render frames in order and call resetHistory() at cuts
    float denoiseBlend = 0; // 0 = fully denoised, 1 = raw
    bool keepHdr = true;    // fill Film::hdr (skip for speed when only 8-bit output is needed)
    // Partial retake: when `roi` is not empty, only its pixels get all `spp` samples and the rest of the frame stops at
    // `roiBaseSpp`. Pixels inside take the same samples as in a full render. The whole frame is still denoised at once,
    // because the denoiser takes its exposure from the full image. Use only pixels well inside the rectangle.
    PixelRect roi;
    int roiBaseSpp = 4;
    float wetness = 0;      // rain on the ground and tyres, 0 = dry (the dry shading, unchanged) to 1 = soaked, with standing water. See wet_road.cuh.
    Refraction refraction;  // off unless bend is above 0
};

struct Film {
    int width = 0, height = 0;
    std::vector<float> hdr;       // RGB linear, exposure NOT applied, row 0 = top
    std::vector<float> unsmoothed; // Optional paired sensor measurement; taken before denoising
    std::vector<uint8_t> rgb;     // RGB display sRGB after exposure and tonemap, row 0 = top
    std::vector<float> albedo, normal, depth;  // filled when keepHdr; RGB, RGB world, 1 channel (metres, 0 = sky)
    float exposure = 1;           // multiplier actually used
    double traceSec = 0, denoiseSec = 0;
    bool denoised = false;
    bool save(const std::string& path) const;  // .ppm (rgb) or .pfm (hdr)
};

class OptixRenderer {
public:
    struct Config {
        std::string deviceIR = "build/optix_device.optixir";
        std::string assetRoot = ".";  // Scene::textures are relative to this
        int device = 0;
        bool validate = false;        // OptiX validation mode: slow, use on first bring-up
        bool verbose = true;
    };
    explicit OptixRenderer(const Config&);
    ~OptixRenderer();

    // Build an acceleration structure. The Scene can be freed afterwards.
    int addScene(const Scene& s);
    // Deforming or spinning geometry: 2+ copies with identical topology, evenly spaced over the shutter.
    // Use this for the wheels: at 300 km/h they turn about 2 rad in 1/120 s, so pass 9 keys.
    int addScene(const std::vector<Scene>& keys);
    // Rebuild a slot in place for the next frame.
    void updateScene(int id, const Scene& s);
    void updateScene(int id, const std::vector<Scene>& keys);

    void setInstances(const std::vector<Instance>&);
    void render(const Camera&, const RenderSettings&, Film&);
    void resetHistory();

private:
    struct Impl;
    std::unique_ptr<Impl> impl;
};

// One-call still: world plus car at `pose`, one build each.
void renderStill(const Scene& world, const Scene& car, const Pose& pose, const Camera& cam,
                 const RenderSettings& settings, const std::string& outPath,
                 const OptixRenderer::Config& config = OptixRenderer::Config());
