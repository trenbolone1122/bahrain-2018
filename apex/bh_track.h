#pragma once
// Bahrain road frame. Owner: track_artist (bh_track.cpp). Header only: road(), pit(), geo(), ground().
//
// World: metres, (0,0,0) is the timing line on the road centre, +X down the main straight in the
// direction of travel, +Y driver's left (main grandstand), -Y driver's right (pits), +Z up.
// s is metres along the road centre from the timing line. Negative s is before the line, no wrap.
// road(s) is exact for S0 <= s <= S1 and runs on in a straight line outside that.
// For -214 < s < 520 the road is exactly p = (s,0,0), wl = wr = 7.5. From s = -214 back to -352 the left edge stays on y = 7.5,
// read from the clip at 6.1 and 6.7 s.
//
// Sources: centreline shape, TUM racetrack-database Sakhir.csv (LGPL-3.0), fitted to OpenStreetMap
// (ODbL) at 0.7 m median. That file's widths gave 12 m on the straight; 1.45 m is added each side so the straight
// is the 15 m read from the clip. From s 600 to 782 (left) and 794 (right) the widths are measured from the clip on
// reference_renderer's camera, good to about +-0.3 m; s 520 to 600 eases onto them, as that camera reads the straight 0.6 m
// farther left than its axis here. From s 728 to 800 the readings are laid on ground(), not on a level plane, good to about
// +-1 m; the right edge at s 725 to 738 is 1.2 m farther out, from motion_analyst's car positions. From s 850 on they are the
// file's own widths, about 13.4 m: the clip reads 13.2 to 13.5 m on the climb.
// The timing line position is good to about +-12 m along the road.
// Climb to Turn 4: see ground().
#include "scene.h"
#include <algorithm>
#include <cmath>
namespace bh {
struct Road { V p, forward, left; float wl, wr; };   // wl, wr: centre to the OUTER edge of the white edge line

constexpr double S0 = -640, S1 = 1800, STEP = .5;    // road mesh rows sit at s = k * STEP
constexpr double LAP = 5412;
constexpr float S_START = 249;                       // start line, surface_artist's reading of the clip (248 to 250); published offset 0.246 km
constexpr float S_T14 = -484, S_T15 = -401, S_T1 = 722, S_T2 = 820, S_T3 = 935, S_T4 = 1503;   // tightest point
constexpr float S_PIT_IN = -208, S_PIT_OUT = 562;    // where the pit lane leaves and joins the road
constexpr float PIT_WALL_Y = -9.65f;                 // track-side face of the pit wall, clip at 3.3 and 4.8 s, for a 1.1 m high wall, +/- 0.1
constexpr float PIT_LANE_R = -16.2f, PIT_LANE_L = -12.1f;   // pit lane asphalt, measured by pitlane_artist
constexpr float GROUND_X0 = -640, GROUND_X1 = 860, GROUND_Y0 = -900, GROUND_Y1 = 70;   // outer rectangle of my ground mesh
constexpr float ROAD_TILE = 8.f;                     // road.ppm repeats every 8 m: uv = world (x, y) / ROAD_TILE
constexpr V RUNOFF_TINT{.89f, .94f, .38f};           // green mat at Turn 1: Mat colour with verge_grass.ppm, finish RUNOFF, rough .84. Use this one value everywhere
constexpr V ASPHALT_TINT{.92f, .905f, .88f};         // Mat colour multiplied into road.ppm
// Soft patches in the road: brightness factor at s, d metres left of the centreline, .86 to 1.14, mean 1. The road mesh
// uses it cell by cell, so anything that covers the asphalt with its own colour should multiply by it too.
float roadTone(double s, float d);

// Ground height at any x, y, in metres above the main straight at the timing line. The road surface lies exactly on it; grass is
// 4 mm lower, run-off asphalt 7 to 8 mm and bare ground 12 mm, so sheets laid on ground() never sink. No camber.
//
// Source: height column of the 2018 Practice 2 and Qualifying laps (data/tele_reference_laps.csv, z_m, 0.1 m steps, 16 laps, raw
// position samples only) laid on this road. The feed's own zero is -15.9 m at the timing line. All 16 laps agree within 0.05 m on
// Turn 1 above the straight, so what error there is would be common to them all; it is not a survey.
// EAST   level to s 310, then a 0.9 % climb to Turn 1, 3.0 m up. The clip agrees: seen against a straight line from s 250 to 600 the
//        start of this climb is the "dip" of 0.5 m that motion_analyst measured near s 392.
// HILL   from Turn 1 on, added to its 3.0 m where x > 460 (full from x = 620): Turns 2 and 3 lie 1.4 m lower, then a steady 3.2 %
//        climb to a crest at y = -305 and 1.93 % from there to Turn 4 at 16.6 m. Turn 3 to the crest is up to about 1 m below the
//        recorded heights, because the clip hides the road behind the crest and they would not. The crest is placed by car 10's
//        loop times, good to about +-25 m.
// WEST   the last corner lies 5.2 m up and runs down to the straight, which it reaches at s -195. The recorded heights are laid 38 m
//        later along the lap: that puts the left line at 6.1 and 6.7 s on one straight line to within 0.15 m from s -320 to the
//        grid, which it is not without the shift.
// VERGE  authored: shallow swale and low waves in the grass left of the straight, at most 9 cm deep, fading out behind the rail.
//        The clip shows bands in that grass but not its height.
// These are the only tables; correct them here and everything laid on ground() follows.
namespace detail {
struct Knot { float t, z, k; };                      // metres along, height, slope
struct Height { float z, k; };
constexpr float T1_Z = 3.f, WEST_Z = 5.15f;
constexpr Knot EAST[] = {{310, 0, 0}, {360, .17f, .0062f}, {400, .44f, .0078f}, {440, .79f, .0091f}, {480, 1.17f, .0093f}, {520, 1.53f, .0091f},
                         {560, 1.90f, .0092f}, {600, 2.26f, .0085f}, {640, 2.59f, .0080f}, {680, 2.89f, .0055f}, {706, T1_Z, 0}};   // t = x
constexpr Knot WEST[] = {{195, 0, 0}, {225, .15f, .0073f}, {250, .38f, .0112f}, {280, .79f, .0145f}, {320, 1.42f, .0196f}, {360, 2.36f, .0214f},
                         {400, 3.13f, .0206f}, {440, 4.0f, .021f}, {480, 4.8f, .0142f}, {525, WEST_Z, 0}};   // t = -x
constexpr Knot HILL[] = {{12, 0, 0}, {31, -.40f, -.033f}, {51, -1.08f, -.028f}, {74, -1.42f, 0}, {135, -.45f, .0323f},
                         {298, 4.815f, .0323f}, {322, 5.43f, .0193f}, {590, 10.602f, .0193f}, {700, 12.60f, .0190f},
                         {752, 13.58f, .0185f}, {790, 13.93f, 0}};                   // t = -y
inline float ease(float u) { return u <= 0 ? 0 : u >= 1 ? 1 : u * u * (3 - 2 * u); }
inline float easeK(float u) { return u <= 0 || u >= 1 ? 0 : 6 * u * (1 - u); }
template <int N> inline Height height(const Knot (&q)[N], float t) {
    if (t <= q[0].t) return {q[0].z, 0};
    if (t >= q[N - 1].t) return {q[N - 1].z, 0};
    int i = 0;
    while (t > q[i + 1].t) i++;
    const Knot &a = q[i], &b = q[i + 1];
    const float h = b.t - a.t, u = (t - a.t) / h, v = 1 - u;
    return {a.z * v * v * (1 + 2 * u) + b.z * u * u * (3 - 2 * u) + h * u * v * (a.k * v - b.k * u),
            6 * u * v * (b.z - a.z) / h + a.k * v * (1 - 3 * u) + b.k * u * (3 * u - 2)};
}
struct Slope { float z, x, y; };                     // height and its two gradients
inline Slope slope(float x, float y) {
    Slope r{0, 0, 0};
    if (x > 310) {
        const Height e = height(EAST, x);
        r = {e.z, e.k, 0};
        if (y < -12 && x > 460) {   // level with Turn 1 inside the circuit, where the hill takes over
            const float a = ease((x - 460) / 160), ak = easeK((x - 460) / 160) / 160, b = ease((-y - 12) / 60), bk = -easeK((-y - 12) / 60) / 60, d = T1_Z - e.z;
            r.z += d * a * b; r.x += d * ak * b - e.k * a * b; r.y += d * a * bk;
        }
    } else if (x < -195) {
        const Height e = height(WEST, -x);
        const float a = ease((-x - 200) / 200), ak = -easeK((-x - 200) / 200) / 200, b = ease((-y - 35) / 75), bk = -easeK((-y - 35) / 75) / 75, d = WEST_Z - e.z;
        r = {e.z + d * a * b, -e.k * (1 - a * b) + d * ak * b, d * a * bk};
    }
    if (y < -12 && x > 460) {
        const Height h = height(HILL, -y);
        const float w = ease((x - 460) / 160), k = easeK((x - 460) / 160) / 160;
        r.z += h.z * w; r.x += h.z * k; r.y -= h.k * w;
    }
    if (y < -190 && x < 620) {   // away from the circuit's east side: one smooth rise to the same height
        const float t = std::min((-y - 190.f) / 585.f, 1.f), z = 14.f * t * t * (3 - 2 * t), q = 84.f * t * (1 - t) / 585.f;
        const float w = 1 - ease((x - 460) / 160), k = -easeK((x - 460) / 160) / 160;
        r.z += z * w; r.x += z * k; r.y -= q * w;
    }
    if (y > 7.7f && y < 17.8f && x > -232 && x < 584) {
        const float ends = ease((x + 232) / 20) * ease((584 - x) / 16), ex = easeK((x + 232) / 20) / 20 * ease((584 - x) / 16) - ease((x + 232) / 20) * easeK((584 - x) / 16) / 16;
        const float in = ease((y - 7.7f) / 1.6f), out = 1 - .7f * ease((y - 10.8f) / 1.5f), far = ease((17.8f - y) / 3.f);   // a third of the height is left under the rail
        const float w = in * out * far, wy = easeK((y - 7.7f) / 1.6f) / 1.6f * out * far - in * .7f * easeK((y - 10.8f) / 1.5f) / 1.5f * far - in * out * easeK((17.8f - y) / 3.f) / 3.f;
        // amplitude, waves per metre along and across, phase
        constexpr float WAVE[][4] = {{.020f, .213f, .11f, .4f}, {.015f, .367f, -.29f, 2.1f}, {.013f, .571f, .23f, 4.4f}, {.008f, .853f, -.61f, 1.2f}, {.005f, 1.29f, .83f, 5.3f}};
        float z = -.030f, zx = 0, zy = 0;
        for (auto& q : WAVE) { const float a = q[1] * x + q[2] * y + q[3], c = q[0] * std::cos(a); z += q[0] * std::sin(a); zx += q[1] * c; zy += q[2] * c; }
        r.z += z * w * ends; r.x += zx * w * ends + z * w * ex; r.y += zy * w * ends + z * wy * ends;
    }
    return r;
}
}  // namespace detail
inline float ground(float x, float y) { return detail::slope(x, y).z; }
inline V groundNormal(float x, float y) {
    const detail::Slope g = detail::slope(x, y);
    const float k = 1 / std::sqrt(1 + g.x * g.x + g.y * g.y);
    return {-g.x * k, -g.y * k, k};
}
// For geometry drawn with its foot at z = 0: moves it onto the ground, each point straight up by ground(x, y). Verticals stay vertical.
// Call once, at the end of a module, on what was placed at a fixed height. Leave out whatever already reads ground().
inline V lift(V p) { p.z += ground(p.x, p.y); return p; }
inline void lift(Scene& S, size_t firstTri = 0, size_t firstLight = 0) {
    auto up = [](Vert& v) {
        const detail::Slope g = detail::slope(v.p.x, v.p.y); v.p.z += g.z;
        const V n{v.n.x - g.x * v.n.z, v.n.y - g.y * v.n.z, v.n.z}; const float l = std::sqrt(n.x * n.x + n.y * n.y + n.z * n.z); if (l > 0) v.n = n / l;
    };
    for (size_t i = firstTri; i < S.tris.size(); i++) { up(S.tris[i].a); up(S.tris[i].b); up(S.tris[i].c); }
    for (size_t i = firstLight; i < S.lights.size(); i++) S.lights[i].p = lift(S.lights[i].p);
}
template <class X> inline void liftInstance(X& x) {   // the same for a placed copy: 3 x 4 matrix m, rows first
    const detail::Slope g = detail::slope(float(x.m[3]), float(x.m[7]));
    for (int c = 0; c < 3; c++) x.m[8 + c] += g.x * x.m[c] + g.y * x.m[4 + c];
    x.m[11] += g.z;
}

inline UV roadUV(float x, float y) { return {x / ROAD_TILE, y / ROAD_TILE}; }

// Latitude and longitude to world, z from ground().
inline V geo(double lat, double lon) {
    double e = (lon - 50.51054) * 100092. - (-14.3456), n = (lat - 26.0317) * 110788. - (-149.0000);
    float x = float(e * 0.040897390 + n * 0.999163352), y = float(-e * 0.999163352 + n * 0.040897390);
    return {x, y, ground(x, y)};
}

namespace detail {
struct C { float x, y, wl, wr; };
constexpr int N = 613;
constexpr double H = 4, U0 = S0 - H;
inline constexpr C ctrl[N] = {   // cubic B-spline control points, one every 4 m of s
    {-395.430f,-185.953f,7.99f,7.90f},{-397.562f,-182.569f,8.03f,7.91f},{-399.693f,-179.183f,8.07f,7.92f},{-401.821f,-175.797f,8.12f,7.93f},
    {-403.946f,-172.408f,8.16f,7.94f},{-406.069f,-169.017f,8.20f,7.95f},{-408.187f,-165.624f,8.24f,7.96f},{-410.301f,-162.229f,8.29f,7.98f},
    {-412.410f,-158.830f,8.33f,7.99f},{-414.513f,-155.427f,8.37f,8.00f},{-416.609f,-152.021f,8.41f,8.01f},{-418.700f,-148.610f,8.45f,8.02f},
    {-420.782f,-145.195f,8.49f,8.04f},{-422.858f,-141.776f,8.52f,8.07f},{-424.925f,-138.351f,8.55f,8.10f},{-426.985f,-134.923f,8.57f,8.15f},
    {-429.037f,-131.489f,8.58f,8.20f},{-431.082f,-128.051f,8.60f,8.25f},{-433.120f,-124.610f,8.61f,8.31f},{-435.152f,-121.164f,8.62f,8.37f},
    {-437.178f,-117.715f,8.63f,8.43f},{-439.199f,-114.263f,8.63f,8.49f},{-441.215f,-110.808f,8.64f,8.55f},{-443.227f,-107.351f,8.65f,8.61f},
    {-445.234f,-103.891f,8.66f,8.66f},{-447.237f,-100.429f,8.68f,8.72f},{-449.235f,-96.964f,8.69f,8.78f},{-451.229f,-93.496f,8.69f,8.84f},
    {-453.220f,-90.027f,8.70f,8.90f},{-455.209f,-86.556f,8.70f,8.97f},{-457.200f,-83.087f,8.70f,9.04f},{-459.197f,-79.621f,8.71f,9.10f},
    {-461.197f,-76.157f,8.74f,9.12f},{-463.190f,-72.689f,8.83f,9.05f},{-465.145f,-69.199f,9.00f,8.82f},{-467.008f,-65.659f,9.29f,8.44f},
    {-468.690f,-62.027f,9.70f,7.97f},{-470.063f,-58.265f,10.21f,7.56f},{-470.967f,-54.358f,10.76f,7.36f},{-471.224f,-50.349f,11.29f,7.41f},
    {-470.694f,-46.363f,11.84f,7.68f},{-469.338f,-42.576f,12.39f,8.06f},{-467.242f,-39.147f,12.79f,8.49f},{-464.573f,-36.150f,12.85f,8.93f},
    {-461.511f,-33.564f,12.62f,9.36f},{-458.203f,-31.310f,12.26f,9.73f},{-454.747f,-29.292f,11.90f,9.99f},{-451.207f,-27.429f,11.60f,10.12f},
    {-447.621f,-25.657f,11.34f,10.14f},{-444.010f,-23.936f,11.12f,10.10f},{-440.388f,-22.239f,10.93f,10.02f},{-436.761f,-20.552f,10.74f,9.93f},
    {-433.133f,-18.866f,10.56f,9.84f},{-429.508f,-17.177f,10.40f,9.72f},{-425.883f,-15.486f,10.26f,9.58f},{-422.254f,-13.804f,10.17f,9.40f},
    {-418.612f,-12.149f,10.13f,9.19f},{-414.945f,-10.551f,10.13f,8.95f},{-411.238f,-9.046f,10.17f,8.73f},{-407.481f,-7.672f,10.23f,8.54f},
    {-403.666f,-6.465f,10.30f,8.40f},{-399.796f,-5.450f,10.34f,8.33f},{-395.879f,-4.633f,10.35f,8.33f},{-391.927f,-4.005f,10.33f,8.37f},
    {-387.953f,-3.542f,10.27f,8.44f},{-383.967f,-3.212f,10.21f,8.51f},{-379.973f,-2.979f,10.14f,8.57f},{-375.976f,-2.815f,10.08f,8.60f},
    {-371.978f,-2.696f,10.05f,8.61f},{-367.979f,-2.605f,10.01f,8.60f},{-363.980f,-2.532f,9.98f,8.57f},{-359.980f,-2.468f,9.95f,8.55f},
    {-355.981f,-2.411f,9.91f,8.51f},{-351.981f,-2.357f,9.86f,8.48f},{-347.981f,-2.305f,9.81f,8.45f},{-343.982f,-2.252f,9.75f,8.41f},
    {-339.982f,-2.197f,9.70f,8.38f},{-335.983f,-2.137f,9.64f,8.35f},{-331.983f,-2.072f,9.57f,8.31f},{-327.984f,-1.999f,9.50f,8.27f},
    {-323.985f,-1.917f,9.42f,8.23f},{-319.986f,-1.826f,9.33f,8.18f},{-315.987f,-1.726f,9.23f,8.13f},{-311.988f,-1.618f,9.12f,8.07f},
    {-307.990f,-1.503f,9.01f,8.01f},{-303.992f,-1.384f,8.89f,7.95f},{-299.994f,-1.263f,8.77f,7.90f},{-295.995f,-1.141f,8.64f,7.84f},
    {-291.997f,-1.021f,8.52f,7.79f},{-287.999f,-0.904f,8.41f,7.74f},{-284.000f,-0.792f,8.30f,7.69f},{-280.002f,-0.686f,8.19f,7.65f},
    {-276.003f,-0.587f,8.09f,7.61f},{-272.004f,-0.496f,8.00f,7.58f},{-268.005f,-0.413f,7.91f,7.55f},{-264.006f,-0.339f,7.84f,7.53f},
    {-260.006f,-0.273f,7.77f,7.51f},{-256.007f,-0.216f,7.72f,7.49f},{-252.007f,-0.167f,7.67f,7.48f},{-248.007f,-0.126f,7.63f,7.48f},
    {-244.007f,-0.093f,7.59f,7.48f},{-240.007f,-0.066f,7.57f,7.48f},{-236.007f,-0.045f,7.55f,7.48f},{-232.007f,-0.030f,7.53f,7.48f},
    {-228.007f,-0.019f,7.52f,7.49f},{-224.007f,-0.011f,7.51f,7.49f},{-220.007f,-0.006f,7.51f,7.49f},{-216.007f,-0.003f,7.50f,7.50f},
    {-212.007f,-0.001f,7.50f,7.50f},{-208.007f,-0.001f,7.50f,7.50f},{-204.007f,-0.000f,7.50f,7.50f},{-200.007f,-0.000f,7.50f,7.50f},
    {-196.007f,-0.000f,7.50f,7.50f},{-192.007f,-0.000f,7.50f,7.50f},{-188.007f,-0.000f,7.50f,7.50f},{-184.007f,-0.000f,7.50f,7.50f},
    {-180.007f,0.000f,7.50f,7.50f},{-176.007f,0.000f,7.50f,7.50f},{-172.007f,-0.000f,7.50f,7.50f},{-168.007f,0.000f,7.50f,7.50f},
    {-164.007f,-0.000f,7.50f,7.50f},{-160.007f,-0.000f,7.50f,7.50f},{-156.007f,0.000f,7.50f,7.50f},{-152.007f,-0.000f,7.50f,7.50f},
    {-148.007f,0.000f,7.50f,7.50f},{-144.007f,-0.000f,7.50f,7.50f},{-140.007f,-0.000f,7.50f,7.50f},{-136.007f,0.000f,7.50f,7.50f},
    {-132.007f,-0.000f,7.50f,7.50f},{-128.007f,0.000f,7.50f,7.50f},{-124.007f,-0.000f,7.50f,7.50f},{-120.007f,-0.000f,7.50f,7.50f},
    {-116.007f,0.000f,7.50f,7.50f},{-112.007f,-0.000f,7.50f,7.50f},{-108.007f,0.000f,7.50f,7.50f},{-104.007f,-0.000f,7.50f,7.50f},
    {-100.007f,0.000f,7.50f,7.50f},{-96.007f,0.000f,7.50f,7.50f},{-92.007f,-0.000f,7.50f,7.50f},{-88.007f,0.000f,7.50f,7.50f},
    {-84.007f,-0.000f,7.50f,7.50f},{-80.007f,0.000f,7.50f,7.50f},{-76.007f,0.000f,7.50f,7.50f},{-72.007f,-0.000f,7.50f,7.50f},
    {-68.007f,0.000f,7.50f,7.50f},{-64.007f,-0.000f,7.50f,7.50f},{-60.007f,0.000f,7.50f,7.50f},{-56.007f,0.000f,7.50f,7.50f},
    {-52.007f,-0.000f,7.50f,7.50f},{-48.007f,0.000f,7.50f,7.50f},{-44.007f,-0.000f,7.50f,7.50f},{-40.007f,0.000f,7.50f,7.50f},
    {-36.007f,0.000f,7.50f,7.50f},{-32.007f,-0.000f,7.50f,7.50f},{-28.007f,0.000f,7.50f,7.50f},{-24.007f,-0.000f,7.50f,7.50f},
    {-20.007f,0.000f,7.50f,7.50f},{-16.007f,0.000f,7.50f,7.50f},{-12.007f,-0.000f,7.50f,7.50f},{-8.007f,0.000f,7.50f,7.50f},
    {-4.007f,-0.000f,7.50f,7.50f},{-0.007f,0.000f,7.50f,7.50f},{3.993f,0.000f,7.50f,7.50f},{7.993f,-0.000f,7.50f,7.50f},
    {11.993f,0.000f,7.50f,7.50f},{15.993f,-0.000f,7.50f,7.50f},{19.993f,0.000f,7.50f,7.50f},{23.993f,0.000f,7.50f,7.50f},
    {27.993f,-0.000f,7.50f,7.50f},{31.993f,0.000f,7.50f,7.50f},{35.993f,-0.000f,7.50f,7.50f},{39.993f,0.000f,7.50f,7.50f},
    {43.993f,0.000f,7.50f,7.50f},{47.993f,-0.000f,7.50f,7.50f},{51.993f,0.000f,7.50f,7.50f},{55.993f,-0.000f,7.50f,7.50f},
    {59.993f,0.000f,7.50f,7.50f},{63.993f,0.000f,7.50f,7.50f},{67.993f,-0.000f,7.50f,7.50f},{71.993f,0.000f,7.50f,7.50f},
    {75.993f,-0.000f,7.50f,7.50f},{79.993f,0.000f,7.50f,7.50f},{83.993f,0.000f,7.50f,7.50f},{87.993f,-0.000f,7.50f,7.50f},
    {91.993f,0.000f,7.50f,7.50f},{95.993f,-0.000f,7.50f,7.50f},{99.993f,0.000f,7.50f,7.50f},{103.993f,0.000f,7.50f,7.50f},
    {107.993f,-0.000f,7.50f,7.50f},{111.993f,0.000f,7.50f,7.50f},{115.993f,-0.000f,7.50f,7.50f},{119.993f,0.000f,7.50f,7.50f},
    {123.993f,0.000f,7.50f,7.50f},{127.993f,-0.000f,7.50f,7.50f},{131.993f,0.000f,7.50f,7.50f},{135.993f,-0.000f,7.50f,7.50f},
    {139.993f,0.000f,7.50f,7.50f},{143.993f,0.000f,7.50f,7.50f},{147.993f,-0.000f,7.50f,7.50f},{151.993f,0.000f,7.50f,7.50f},
    {155.993f,-0.000f,7.50f,7.50f},{159.993f,0.000f,7.50f,7.50f},{163.993f,0.000f,7.50f,7.50f},{167.993f,0.000f,7.50f,7.50f},
    {171.993f,-0.000f,7.50f,7.50f},{175.993f,0.000f,7.50f,7.50f},{179.993f,-0.000f,7.50f,7.50f},{183.993f,0.000f,7.50f,7.50f},
    {187.993f,0.000f,7.50f,7.50f},{191.993f,-0.000f,7.50f,7.50f},{195.993f,0.000f,7.50f,7.50f},{199.993f,-0.000f,7.50f,7.50f},
    {203.993f,0.000f,7.50f,7.50f},{207.993f,0.000f,7.50f,7.50f},{211.993f,-0.000f,7.50f,7.50f},{215.993f,0.000f,7.50f,7.50f},
    {219.993f,-0.000f,7.50f,7.50f},{223.993f,0.000f,7.50f,7.50f},{227.993f,0.000f,7.50f,7.50f},{231.993f,-0.000f,7.50f,7.50f},
    {235.993f,0.000f,7.50f,7.50f},{239.993f,-0.000f,7.50f,7.50f},{243.993f,0.000f,7.50f,7.50f},{247.993f,0.000f,7.50f,7.50f},
    {251.993f,-0.000f,7.50f,7.50f},{255.993f,0.000f,7.50f,7.50f},{259.993f,-0.000f,7.50f,7.50f},{263.993f,0.000f,7.50f,7.50f},
    {267.993f,0.000f,7.50f,7.50f},{271.993f,-0.000f,7.50f,7.50f},{275.993f,0.000f,7.50f,7.50f},{279.993f,-0.000f,7.50f,7.50f},
    {283.993f,0.000f,7.50f,7.50f},{287.993f,0.000f,7.50f,7.50f},{291.993f,-0.000f,7.50f,7.50f},{295.993f,0.000f,7.50f,7.50f},
    {299.993f,-0.000f,7.50f,7.50f},{303.993f,0.000f,7.50f,7.50f},{307.993f,0.000f,7.50f,7.50f},{311.993f,-0.000f,7.50f,7.50f},
    {315.993f,0.000f,7.50f,7.50f},{319.993f,-0.000f,7.50f,7.50f},{323.993f,0.000f,7.50f,7.50f},{327.993f,-0.000f,7.50f,7.50f},
    {331.993f,-0.000f,7.50f,7.50f},{335.993f,0.000f,7.50f,7.50f},{339.993f,-0.000f,7.50f,7.50f},{343.993f,0.000f,7.50f,7.50f},
    {347.993f,-0.000f,7.50f,7.50f},{351.993f,-0.000f,7.50f,7.50f},{355.993f,0.000f,7.50f,7.50f},{359.993f,-0.000f,7.50f,7.50f},
    {363.993f,0.000f,7.50f,7.50f},{367.993f,-0.000f,7.50f,7.50f},{371.993f,-0.000f,7.50f,7.50f},{375.993f,0.000f,7.50f,7.50f},
    {379.993f,-0.000f,7.50f,7.50f},{383.993f,0.000f,7.50f,7.50f},{387.993f,-0.000f,7.50f,7.50f},{391.993f,-0.000f,7.50f,7.50f},
    {395.993f,0.000f,7.50f,7.50f},{399.993f,-0.000f,7.50f,7.50f},{403.993f,0.000f,7.50f,7.50f},{407.993f,-0.000f,7.50f,7.50f},
    {411.993f,-0.000f,7.50f,7.50f},{415.993f,0.000f,7.50f,7.50f},{419.993f,-0.000f,7.50f,7.50f},{423.993f,0.000f,7.50f,7.50f},
    {427.993f,-0.000f,7.50f,7.50f},{431.993f,-0.000f,7.50f,7.50f},{435.993f,0.000f,7.50f,7.50f},{439.993f,-0.000f,7.50f,7.50f},
    {443.993f,0.000f,7.50f,7.50f},{447.993f,-0.000f,7.50f,7.50f},{451.993f,0.000f,7.50f,7.50f},{455.993f,0.000f,7.50f,7.50f},
    {459.993f,-0.000f,7.50f,7.50f},{463.993f,-0.000f,7.50f,7.50f},{467.993f,0.000f,7.50f,7.50f},{471.993f,-0.000f,7.50f,7.50f},
    {475.993f,0.000f,7.50f,7.50f},{479.993f,-0.000f,7.50f,7.50f},{483.993f,-0.000f,7.50f,7.50f},{487.993f,-0.000f,7.50f,7.50f},
    {491.993f,-0.000f,7.50f,7.50f},{495.993f,-0.000f,7.50f,7.50f},{499.993f,-0.000f,7.50f,7.50f},{503.993f,-0.000f,7.50f,7.50f},
    {507.993f,-0.000f,7.50f,7.50f},{511.993f,-0.000f,7.50f,7.50f},{515.993f,-0.000f,7.50f,7.50f},{519.993f,0.000f,7.50f,7.50f},
    {523.993f,0.000f,7.50f,7.50f},{527.993f,0.001f,7.52f,7.48f},{531.993f,0.001f,7.53f,7.46f},{535.993f,0.002f,7.56f,7.44f},
    {539.993f,0.004f,7.59f,7.41f},{543.993f,0.007f,7.62f,7.37f},{547.993f,0.011f,7.66f,7.34f},{551.993f,0.016f,7.69f,7.30f},
    {555.993f,0.023f,7.73f,7.26f},{559.992f,0.032f,7.77f,7.22f},{563.992f,0.043f,7.80f,7.19f},{567.992f,0.056f,7.83f,7.15f},
    {571.992f,0.072f,7.86f,7.13f},{575.992f,0.091f,7.88f,7.10f},{579.992f,0.112f,7.90f,7.09f},{583.992f,0.137f,7.90f,7.08f},
    {587.992f,0.164f,7.90f,7.08f},{591.992f,0.194f,7.89f,7.09f},{595.992f,0.227f,7.87f,7.11f},{599.992f,0.262f,7.84f,7.13f},
    {603.992f,0.298f,7.80f,7.25f},{607.991f,0.337f,7.76f,7.35f},{611.991f,0.376f,7.72f,7.45f},{615.991f,0.415f,7.69f,7.56f},
    {619.991f,0.454f,7.65f,7.63f},{623.991f,0.492f,7.61f,7.71f},{627.990f,0.529f,7.57f,7.78f},{631.990f,0.565f,7.53f,7.85f},
    {635.990f,0.600f,7.50f,7.96f},{639.990f,0.634f,7.46f,8.06f},{643.990f,0.667f,7.44f,8.16f},{647.990f,0.699f,7.40f,8.27f},
    {651.990f,0.731f,7.34f,8.41f},{655.990f,0.762f,7.29f,8.48f},{659.989f,0.792f,7.28f,8.63f},{663.989f,0.823f,7.23f,8.71f},
    {667.989f,0.855f,7.15f,8.79f},{671.989f,0.890f,7.07f,8.84f},{675.989f,0.928f,6.98f,8.91f},{679.989f,0.972f,6.91f,8.99f},
    {683.988f,1.019f,6.86f,9.10f},{687.988f,1.063f,6.84f,9.21f},{691.988f,1.088f,6.87f,9.28f},{695.988f,1.066f,6.95f,9.25f},
    {699.987f,0.947f,7.06f,9.04f},{703.978f,0.655f,7.51f,8.70f},{707.940f,0.078f,8.49f,8.32f},{711.816f,-0.949f,9.77f,8.25f},
    {715.463f,-2.649f,10.59f,8.87f},{718.555f,-5.265f,10.28f,9.30f},{720.548f,-8.815f,8.99f,9.37f},{721.122f,-12.833f,7.46f,9.35f},
    {720.504f,-16.817f,6.29f,9.18f},{719.071f,-20.567f,5.59f,9.19f},{717.112f,-24.063f,5.19f,9.32f},{714.826f,-27.349f,4.92f,9.40f},
    {712.346f,-30.489f,4.73f,9.40f},{709.759f,-33.540f,4.61f,9.26f},{707.123f,-36.549f,4.58f,9.25f},{704.472f,-39.544f,4.63f,9.37f},
    {701.823f,-42.541f,4.75f,9.54f},{699.179f,-45.543f,4.91f,9.70f},{696.539f,-48.548f,5.10f,9.83f},{693.897f,-51.551f,5.30f,9.95f},
    {691.250f,-54.550f,5.51f,10.07f},{688.595f,-57.542f,5.70f,10.19f},{685.938f,-60.532f,5.86f,10.32f},{683.294f,-63.534f,5.96f,10.48f},
    {680.691f,-66.571f,6.01f,10.63f},{678.169f,-69.676f,6.03f,10.71f},{675.786f,-72.891f,6.04f,10.65f},{673.621f,-76.258f,6.08f,10.45f},
    {671.772f,-79.811f,6.14f,10.16f},{670.348f,-83.558f,6.18f,9.86f},{669.450f,-87.466f,6.21f,9.59f},{669.118f,-91.462f,6.24f,9.35f},
    {669.312f,-95.465f,6.29f,9.10f},{669.931f,-99.421f,6.38f,8.81f},{670.855f,-103.315f,6.52f,8.51f},{671.984f,-107.153f,6.67f,8.21f},
    {673.240f,-110.951f,6.81f,7.97f},{674.571f,-114.723f,6.91f,7.80f},{675.943f,-118.481f,6.97f,7.68f},{677.336f,-122.230f,6.99f,7.60f},
    {678.739f,-125.976f,6.99f,7.53f},{680.142f,-129.722f,6.99f,7.47f},{681.542f,-133.469f,6.98f,7.41f},{682.936f,-137.218f,6.97f,7.36f},
    {684.324f,-140.970f,6.95f,7.32f},{685.708f,-144.723f,6.93f,7.29f},{687.092f,-148.476f,6.90f,7.26f},{688.480f,-152.227f,6.88f,7.22f},
    {689.876f,-155.976f,6.87f,7.18f},{691.277f,-159.722f,6.87f,7.11f},{692.679f,-163.468f,6.89f,7.03f},{694.071f,-167.219f,6.93f,6.92f},
    {695.436f,-170.979f,6.99f,6.79f},{696.753f,-174.755f,7.07f,6.63f},{697.999f,-178.557f,7.17f,6.45f},{699.145f,-182.390f,7.27f,6.26f},
    {700.164f,-186.258f,7.34f,6.08f},{701.028f,-190.165f,7.36f,5.94f},{701.716f,-194.106f,7.32f,5.84f},{702.212f,-198.077f,7.22f,5.80f},
    {702.513f,-202.066f,7.08f,5.81f},{702.629f,-206.066f,6.95f,5.84f},{702.579f,-210.066f,6.83f,5.89f},{702.391f,-214.062f,6.74f,5.93f},
    {702.093f,-218.051f,6.67f,5.98f},{701.713f,-222.033f,6.60f,6.02f},{701.271f,-226.009f,6.53f,6.07f},{700.786f,-229.980f,6.47f,6.13f},
    {700.269f,-233.946f,6.43f,6.20f},{699.728f,-237.909f,6.40f,6.27f},{699.169f,-241.870f,6.40f,6.33f},{698.596f,-245.829f,6.41f,6.39f},
    {698.012f,-249.786f,6.42f,6.43f},{697.421f,-253.742f,6.43f,6.47f},{696.824f,-257.697f,6.45f,6.49f},{696.223f,-261.652f,6.46f,6.51f},
    {695.622f,-265.606f,6.47f,6.52f},{695.019f,-269.561f,6.49f,6.54f},{694.417f,-273.515f,6.50f,6.55f},{693.815f,-277.470f,6.52f,6.56f},
    {693.214f,-281.424f,6.54f,6.57f},{692.614f,-285.379f,6.55f,6.59f},{692.015f,-289.334f,6.57f,6.60f},{691.416f,-293.289f,6.58f,6.61f},
    {690.819f,-297.244f,6.60f,6.62f},{690.222f,-301.199f,6.62f,6.63f},{689.625f,-305.154f,6.63f,6.64f},{689.029f,-309.110f,6.65f,6.66f},
    {688.434f,-313.065f,6.67f,6.67f},{687.838f,-317.021f,6.68f,6.68f},{687.244f,-320.976f,6.70f,6.69f},{686.649f,-324.932f,6.72f,6.70f},
    {686.055f,-328.887f,6.73f,6.71f},{685.461f,-332.843f,6.75f,6.73f},{684.867f,-336.799f,6.76f,6.74f},{684.273f,-340.754f,6.78f,6.75f},
    {683.679f,-344.710f,6.80f,6.76f},{683.085f,-348.665f,6.81f,6.77f},{682.491f,-352.621f,6.83f,6.78f},{681.896f,-356.577f,6.85f,6.80f},
    {681.302f,-360.532f,6.86f,6.81f},{680.708f,-364.488f,6.88f,6.82f},{680.114f,-368.444f,6.90f,6.83f},{679.519f,-372.399f,6.91f,6.84f},
    {678.925f,-376.355f,6.93f,6.86f},{678.330f,-380.310f,6.94f,6.87f},{677.736f,-384.266f,6.96f,6.88f},{677.141f,-388.221f,6.98f,6.89f},
    {676.546f,-392.177f,6.99f,6.90f},{675.952f,-396.133f,7.01f,6.92f},{675.357f,-400.088f,7.03f,6.93f},{674.762f,-404.044f,7.04f,6.94f},
    {674.167f,-407.999f,7.06f,6.95f},{673.572f,-411.955f,7.07f,6.96f},{672.977f,-415.910f,7.09f,6.97f},{672.382f,-419.866f,7.11f,6.99f},
    {671.787f,-423.821f,7.12f,7.00f},{671.192f,-427.777f,7.14f,7.01f},{670.597f,-431.732f,7.16f,7.02f},{670.002f,-435.687f,7.17f,7.03f},
    {669.406f,-439.643f,7.19f,7.05f},{668.811f,-443.598f,7.20f,7.06f},{668.216f,-447.554f,7.22f,7.07f},{667.620f,-451.509f,7.24f,7.08f},
    {667.025f,-455.465f,7.25f,7.09f},{666.429f,-459.420f,7.27f,7.11f},{665.834f,-463.376f,7.28f,7.12f},{665.238f,-467.331f,7.30f,7.13f},
    {664.643f,-471.286f,7.32f,7.14f},{664.047f,-475.242f,7.33f,7.15f},{663.452f,-479.197f,7.35f,7.17f},{662.856f,-483.153f,7.37f,7.18f},
    {662.261f,-487.108f,7.38f,7.19f},{661.665f,-491.064f,7.40f,7.20f},{661.069f,-495.019f,7.41f,7.21f},{660.474f,-498.974f,7.43f,7.22f},
    {659.878f,-502.930f,7.45f,7.24f},{659.282f,-506.885f,7.46f,7.25f},{658.687f,-510.840f,7.48f,7.26f},{658.091f,-514.796f,7.50f,7.27f},
    {657.495f,-518.751f,7.51f,7.28f},{656.900f,-522.707f,7.53f,7.30f},{656.304f,-526.662f,7.54f,7.31f},{655.708f,-530.617f,7.56f,7.32f},
    {655.112f,-534.573f,7.58f,7.33f},{654.517f,-538.528f,7.59f,7.34f},{653.921f,-542.484f,7.61f,7.36f},{653.325f,-546.439f,7.63f,7.37f},
    {652.730f,-550.394f,7.64f,7.38f},{652.134f,-554.350f,7.66f,7.39f},{651.538f,-558.305f,7.67f,7.40f},{650.943f,-562.261f,7.69f,7.41f},
    {650.347f,-566.216f,7.71f,7.43f},{649.751f,-570.171f,7.72f,7.44f},{649.156f,-574.127f,7.74f,7.45f},{648.560f,-578.082f,7.76f,7.46f},
    {647.964f,-582.038f,7.77f,7.47f},{647.369f,-585.993f,7.79f,7.49f},{646.773f,-589.948f,7.80f,7.50f},{646.178f,-593.904f,7.82f,7.51f},
    {645.582f,-597.859f,7.84f,7.52f},{644.987f,-601.815f,7.85f,7.53f},{644.391f,-605.770f,7.87f,7.55f},{643.796f,-609.726f,7.89f,7.56f},
    {643.201f,-613.681f,7.90f,7.57f},{642.605f,-617.637f,7.92f,7.58f},{642.010f,-621.592f,7.93f,7.59f},{641.415f,-625.547f,7.95f,7.60f},
    {640.820f,-629.503f,7.97f,7.62f},{640.224f,-633.458f,7.98f,7.63f},{639.629f,-637.414f,8.00f,7.64f},{639.034f,-641.369f,8.02f,7.65f},
    {638.439f,-645.325f,8.03f,7.66f},{637.844f,-649.280f,8.05f,7.68f},{637.249f,-653.236f,8.06f,7.69f},{636.654f,-657.191f,8.08f,7.70f},
    {636.060f,-661.147f,8.10f,7.71f},{635.465f,-665.102f,8.11f,7.72f},{634.870f,-669.058f,8.13f,7.74f},{634.275f,-673.014f,8.15f,7.75f},
    {633.681f,-676.969f,8.16f,7.76f},{633.086f,-680.925f,8.18f,7.77f},{632.491f,-684.880f,8.19f,7.78f},{631.897f,-688.836f,8.21f,7.79f},
    {631.302f,-692.791f,8.23f,7.81f},{630.707f,-696.747f,8.24f,7.82f},{630.112f,-700.702f,8.26f,7.83f},{629.517f,-704.658f,8.28f,7.84f},
    {628.922f,-708.613f,8.29f,7.85f},{628.326f,-712.569f,8.31f,7.86f},{627.729f,-716.524f,8.33f,7.87f},{627.131f,-720.479f,8.35f,7.88f},
    {626.530f,-724.433f,8.38f,7.89f},{625.919f,-728.386f,8.43f,7.87f},{625.285f,-732.336f,8.50f,7.81f},{624.602f,-736.277f,8.64f,7.68f},
    {623.820f,-740.201f,8.90f,7.48f},{622.866f,-744.087f,9.32f,7.25f},{621.634f,-747.897f,9.94f,7.07f},{619.996f,-751.555f,10.71f,7.02f},
    {617.825f,-754.932f,11.48f,7.14f},{615.066f,-757.855f,12.09f,7.42f},{611.790f,-760.182f,12.39f,7.83f},{608.159f,-761.889f,12.37f,8.28f},
    {604.325f,-763.057f,12.07f,8.71f},{600.389f,-763.794f,11.63f,9.04f},{596.407f,-764.199f,11.13f,9.18f},{592.407f,-764.342f,10.68f,9.14f},
    {588.407f,-764.263f,10.33f,8.93f},{584.416f,-763.977f,10.16f,8.63f},{580.446f,-763.470f,10.21f,8.31f},{576.518f,-762.701f,10.45f,8.04f},
    {572.664f,-761.615f,10.78f,7.86f},{568.934f,-760.154f,11.06f,7.80f},{565.386f,-758.295f,11.16f,7.86f},{562.057f,-756.069f,11.04f,8.03f},
    {558.945f,-753.550f,10.75f,8.27f},{556.012f,-750.828f,10.42f,8.52f},{553.202f,-747.980f,10.14f,8.72f},{550.467f,-745.061f,9.93f,8.84f},
    {547.770f,-742.107f,9.79f,8.89f},{545.091f,-739.137f,9.69f,8.89f},{542.418f,-736.161f,9.61f,8.87f},{539.748f,-733.183f,9.53f,8.84f},
    {537.079f,-730.203f,9.45f,8.81f},{534.412f,-727.222f,9.37f,8.79f},{531.746f,-724.240f,9.29f,8.76f},{529.082f,-721.257f,9.22f,8.73f},
    {526.418f,-718.273f,9.14f,8.71f},{523.755f,-715.288f,9.06f,8.68f},{521.092f,-712.303f,8.98f,8.66f},{518.429f,-709.318f,8.90f,8.63f},
    {515.766f,-706.334f,8.82f,8.60f},{513.102f,-703.350f,8.74f,8.58f},{510.437f,-700.367f,8.66f,8.55f},{507.770f,-697.386f,8.58f,8.53f},
    {505.101f,-694.407f,8.51f,8.50f},{502.430f,-691.429f,8.43f,8.47f},{499.756f,-688.454f,8.35f,8.45f},{497.079f,-685.482f,8.27f,8.42f},
    {494.397f,-682.514f,8.19f,8.40f},{491.711f,-679.550f,8.10f,8.38f},{489.019f,-676.592f,8.01f,8.35f},{486.319f,-673.641f,7.92f,8.32f},
    {483.608f,-670.699f,7.81f,8.29f},{480.886f,-667.769f,7.69f,8.24f},{478.148f,-664.852f,7.55f,8.17f},{475.393f,-661.952f,7.40f,8.09f},
    {472.617f,-659.072f,7.23f,7.99f},{469.818f,-656.215f,7.06f,7.88f},{466.994f,-653.382f,6.88f,7.77f},{464.142f,-650.577f,6.71f,7.65f},
    {461.262f,-647.801f,6.54f,7.52f},{458.354f,-645.055f,6.39f,7.40f},{455.418f,-642.338f,6.26f,7.27f},{452.456f,-639.649f,6.17f,7.14f},
    {449.471f,-636.987f,6.12f,7.01f},{446.465f,-634.348f,6.12f,6.89f},{443.440f,-631.730f,6.16f,6.79f},{440.401f,-629.130f,6.22f,6.70f},
    {437.348f,-626.546f,6.28f,6.64f},{434.282f,-623.977f,6.30f,6.62f},{431.201f,-621.425f,6.28f,6.64f},{428.103f,-618.896f,6.22f,6.71f},
    {424.979f,-616.397f,6.12f,6.81f},{421.822f,-613.940f,6.00f,6.93f},{418.622f,-611.540f,5.88f,7.06f},{415.369f,-609.212f,5.78f,7.16f},
    {412.057f,-606.968f,5.71f,7.22f},{408.682f,-604.820f,5.69f,7.23f},{405.245f,-602.774f,5.71f,7.18f},{401.748f,-600.830f,5.77f,7.09f},
    {398.199f,-598.985f,5.85f,6.97f},{394.604f,-597.231f,5.94f,6.85f},{390.970f,-595.559f,6.02f,6.73f},{387.305f,-593.954f,6.10f,6.62f},
    {383.611f,-592.420f,6.18f,6.51f},
};
}

inline Road road(double s) {
    using namespace detail;
    double q = std::clamp(s, S0, S1), u = (q - U0) / H;
    int i = std::clamp(int(u), 1, N - 3);
    double t = u - i, a = 1 - t;
    double b[4] = {a * a * a / 6, (3 * t * t * t - 6 * t * t + 4) / 6, (-3 * t * t * t + 3 * t * t + 3 * t + 1) / 6, t * t * t / 6};
    double d[4] = {-a * a / 2, (3 * t * t - 4 * t) / 2, (-3 * t * t + 2 * t + 1) / 2, t * t / 2};
    double x = 0, y = 0, dx = 0, dy = 0, l = 0, r = 0;
    for (int k = 0; k < 4; k++) {
        const C& c = ctrl[i - 1 + k];
        x += b[k] * c.x; y += b[k] * c.y; l += b[k] * c.wl; r += b[k] * c.wr;
        dx += d[k] * c.x; dy += d[k] * c.y;
    }
    double m = 1 / std::sqrt(dx * dx + dy * dy); dx *= m; dy *= m;
    x += dx * (s - q); y += dy * (s - q);
    float X = float(x), Y = float(y); V n = groundNormal(X, Y);
    float fz = -(n.y * float(dy)) / n.z, k = 1 / std::sqrt(1 + fz * fz);
    V f{float(dx) * k, float(dy) * k, fz * k};
    V L{n.y * f.z - n.z * f.y, n.z * f.x - n.x * f.z, n.x * f.y - n.y * f.x};   // n x f
    return {{X, Y, ground(X, Y)}, f, L, float(l), float(r)};
}

// Pit lane centre. pit(x) is keyed to world x, not to s, for -208 <= x <= 562. The entry from x = -135 is read from the
// clip at 0.4 s, 1.8 m left of the lane's right line; its first metres and the exit follow OpenStreetMap; for -62 < x < 428 it is midway between the white lines at y = -12.6 and -16.2, 1.8 m from each.
constexpr float PIT_AXIS[][2] = {{-207.8f, -.7f}, {-195.f, -6.2f}, {-180.f, -9.2f}, {-160.f, -11.f}, {-135.f, -11.8f}, {-112.f, -11.95f},
    {-96.f, -13.2f}, {-80.f, -14.4f}, {-62.f, -14.4f}, {428.f, -14.4f}, {438.6f, -13.9f}, {450.8f, -12.9f}, {468.6f, -11.2f}, {518.f, -4.8f}, {561.8f, .4f}};
inline Road pit(double x) {
    constexpr int n = int(sizeof PIT_AXIS / sizeof *PIT_AXIS);
    float q = std::clamp(float(x), PIT_AXIS[0][0], PIT_AXIS[n - 1][0]); int i = 0;
    while (i < n - 2 && q > PIT_AXIS[i + 1][0]) i++;
    auto m = [&](int j) { j = std::clamp(j, 0, n - 2); return (PIT_AXIS[j + 1][1] - PIT_AXIS[j][1]) / (PIT_AXIS[j + 1][0] - PIT_AXIS[j][0]); };
    auto g = [&](int j) { if (j == 0 || j == n - 1) return m(j); float a = m(j - 1), b = m(j); return a * b <= 0 ? 0.f : 2 * a * b / (a + b); };
    float h = PIT_AXIS[i + 1][0] - PIT_AXIS[i][0], t = (q - PIT_AXIS[i][0]) / h, a = 1 - t, y0 = PIT_AXIS[i][1], y1 = PIT_AXIS[i + 1][1], g0 = g(i) * h, g1 = g(i + 1) * h;
    float y = (1 + 2 * t) * a * a * y0 + t * a * a * g0 + t * t * (3 - 2 * t) * y1 - t * t * a * g1;
    float dy = (6 * t * t - 6 * t) * (y0 - y1) + (3 * t * t - 4 * t + 1) * g0 + (3 * t * t - 2 * t) * g1; dy /= h;
    float k = 1 / std::sqrt(1 + dy * dy);
    return {{q, y, 0}, {k, dy * k, 0}, {-dy * k, k, 0}, 2.3f, 1.8f};
}

// Outer white line of the pit entry, world y at world x, read from the clip at 0.4 s: about 4 m along at the far end, 0.3 m
// across. Grass lies between it and the rail for -200 < x < -42. From x = -50 on it is the line right of the lettered strip.
constexpr float PIT_ENTRY_EDGE[][2] = {{-201.f, -13.75f}, {-104.f, -13.75f}, {-93.f, -14.9f}, {-78.f, -16.55f}, {-62.f, -17.75f}, {-50.f, -18.1f}, {-42.f, -18.1f}};
// Foot of the rail outside it, same reading.
constexpr float PIT_ENTRY_RAIL[][2] = {{-200.f, -16.35f}, {-137.f, -16.45f}, {-113.5f, -16.7f}, {-97.3f, -18.6f}, {-75.5f, -21.1f}, {-45.f, -25.8f}, {-42.f, -25.9f}};

void track(Scene& S);
}
