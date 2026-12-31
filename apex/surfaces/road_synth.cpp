// road_synth: builds a 4096x4096, 5 m, toroidally seamless dry asphalt albedo from one CC0 scan.
// C++17, no dependencies.
//   g++ -O3 -march=native -std=c++17 surfaces/road_synth.cpp -o /tmp/road_synth
//   /tmp/road_synth scan16.ppm assets/road.ppm
// Input: P6, maxval 65535, sRGB encoded, square, seamless, covering SCAN_M metres.
// Output: P6, maxval 255, sRGB encoded absolute albedo (use with Mat.color = V{1,1,1}).
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
constexpr int   N = 4096;            // output texels per side
constexpr float TILE_M = 5.f;        // output metres per side
constexpr float SCAN_M = 2.f;        // scan metres per side
constexpr int   STEP = 512;          // quilting lattice, 0.625 m
constexpr int   LAP = 112;           // overlap in which a cut may wander, 0.137 m
constexpr int   PATCH = STEP + LAP;
constexpr int   CELLS = N / STEP;
constexpr int   CANDIDATES = 900;
constexpr int   OVER = 2;            // scan oversampling, keeps rotated patches sharp
constexpr float LEVEL = .40f;        // share of hand-sized blotching removed from the scan
constexpr int   LEVEL_R = 24;        // box radius for that, about 5 cm sigma after three passes
// Grade: grey granite aggregate with a trace of warmth.
constexpr float MEAN_ALBEDO = .090f; // linear luminance
constexpr float CONTRAST = .90f;     // exponent on luminance about its mean
constexpr float CHROMA = .55f;       // retained stone-to-stone colour variation
constexpr float TINT[3] = {1.030f, 1.000f, .955f};
constexpr float MACRO = .022f;       // amplitude of periodic 0.4-1.7 m tone drift

struct C { float r = 0, g = 0, b = 0; };
C operator+(C a, C b) { return {a.r + b.r, a.g + b.g, a.b + b.b}; }
C operator*(C a, float s) { return {a.r * s, a.g * s, a.b * s}; }
float lum(C c) { return .2126f * c.r + .7152f * c.g + .0722f * c.b; }
int wrap(int i, int n) { i %= n; return i < 0 ? i + n : i; }

struct Image {
    int n = 0;
    std::vector<C> px;
    explicit Image(int n = 0) : n(n), px(size_t(n) * n) {}
    C& at(int x, int y) { return px[size_t(y) * n + x]; }
    C at(int x, int y) const { return px[size_t(y) * n + x]; }
};

float toLinear(float s) { return s <= .04045f ? s / 12.92f : std::pow((s + .055f) / 1.055f, 2.4f); }
float toSRGB(float l) { return l <= .0031308f ? l * 12.92f : 1.055f * std::pow(l, 1.f / 2.4f) - .055f; }

Image readScan(const std::string& name) {
    FILE* f = std::fopen(name.c_str(), "rb");
    if (!f) throw std::runtime_error("cannot open " + name);
    int w = 0, h = 0, m = 0;
    if (std::fscanf(f, "P6 %d %d %d", &w, &h, &m) != 3 || w != h || m != 65535)
        throw std::runtime_error("scan must be a square 16-bit P6 file");
    std::fgetc(f);
    std::vector<float> lut(65536);
    for (int i = 0; i < 65536; ++i) lut[i] = toLinear(i / 65535.f);
    Image im(w);
    std::vector<uint8_t> row(size_t(w) * 6);
    for (int y = 0; y < h; ++y) {
        if (std::fread(row.data(), 1, row.size(), f) != row.size()) throw std::runtime_error("short scan");
        auto v = [&](int i) { return lut[row[2 * i] << 8 | row[2 * i + 1]]; };
        for (int x = 0; x < w; ++x) im.at(x, y) = {v(3 * x), v(3 * x + 1), v(3 * x + 2)};
    }
    std::fclose(f);
    return im;
}

// Separable toroidal Lanczos-3 resampling in linear light, band-limited to `band` texels across the scan.
Image resample(const Image& src, int n, int band) {
    const float ratio = float(src.n) / n, cutoff = std::max(1.f, float(src.n) / band), support = 3.f * cutoff;
    struct Tap { int i; float w; };
    std::vector<std::vector<Tap>> taps(n);
    for (int o = 0; o < n; ++o) {
        const float c = (o + .5f) * ratio - .5f;
        float sum = 0;
        for (int i = int(std::ceil(c - support)); i <= int(std::floor(c + support)); ++i) {
            const float t = (i - c) / cutoff, p = 3.14159265f * t;
            const float w = std::fabs(t) < 1e-5f ? 1.f : 3.f * std::sin(p) * std::sin(p / 3.f) / (p * p);
            taps[o].push_back({wrap(i, src.n), w});
            sum += w;
        }
        for (auto& t : taps[o]) t.w /= sum;
    }
    std::vector<C> mid(size_t(n) * src.n);
    for (int y = 0; y < src.n; ++y)
        for (int x = 0; x < n; ++x) {
            C a;
            for (auto t : taps[x]) a = a + src.at(t.i, y) * t.w;
            mid[size_t(y) * n + x] = a;
        }
    Image out(n);
    for (int y = 0; y < n; ++y)
        for (auto t : taps[y])
            for (int x = 0; x < n; ++x) out.at(x, y) = out.at(x, y) + mid[size_t(t.i) * n + x] * t.w;
    for (auto& c : out.px) c = {std::max(c.r, 1e-4f), std::max(c.g, 1e-4f), std::max(c.b, 1e-4f)};
    return out;
}

// Toroidal box blur, three passes, about Gaussian.
std::vector<float> blur(std::vector<float> v, int n, int R) {
    std::vector<float> o(v.size());
    for (int pass = 0; pass < 6; ++pass) {          // alternate axes by transposing
        for (int y = 0; y < n; ++y) {
            const float* p = &v[size_t(y) * n];
            double s = 0;
            for (int i = -R; i <= R; ++i) s += p[wrap(i, n)];
            for (int x = 0; x < n; ++x) {
                o[size_t(x) * n + y] = float(s / (2 * R + 1));
                s += p[wrap(x + R + 1, n)] - p[wrap(x - R, n)];
            }
        }
        v.swap(o);
    }
    return v;
}

// Prepared scan: `fine` is oversampled for the final lookup, `fast` is at output scale for searching.
struct Source {
    Image fine, fast;
    std::vector<uint8_t> scar;       // coarse grid, SC texels per cell
    int cells = 0;
    static constexpr int SC = 16;
};

Source prepare(const Image& raw, int n) {
    Source s;
    s.fine = resample(raw, n * OVER, n);
    const int m = s.fine.n;
    std::vector<float> l(s.fine.px.size());
    double mean = 0;
    for (size_t i = 0; i < l.size(); ++i) mean += l[i] = lum(s.fine.px[i]);
    mean /= l.size();
    // Gouges in the scan are compact outliers at about 2 cm. They are too recognisable to repeat.
    const auto spot = blur(l, m, 7 * OVER);
    double var = 0;
    for (float v : spot) var += (v - mean) * (v - mean);
    const double sd = std::sqrt(var / spot.size());
    s.cells = (n + Source::SC - 1) / Source::SC;
    s.scar.assign(size_t(s.cells) * s.cells, 0);
    int hits = 0;
    for (int y = 0; y < m; ++y)
        for (int x = 0; x < m; ++x)
            if (std::fabs(spot[size_t(y) * m + x] - mean) > 4.2 * sd)
                s.scar[size_t(y / OVER / Source::SC) * s.cells + x / OVER / Source::SC] = 1;
    for (auto c : s.scar) hits += c;
    const auto low = blur(l, m, LEVEL_R * OVER);
    for (size_t i = 0; i < l.size(); ++i) s.fine.px[i] = s.fine.px[i] * std::pow(float(mean) / low[i], LEVEL);
    s.fast = Image(n);
    for (int y = 0; y < n; ++y)
        for (int x = 0; x < n; ++x) s.fast.at(x, y) = s.fine.at(x * OVER, y * OVER);
    std::printf("scan: %d scarred cells of %zu excluded\n", hits, s.scar.size());
    return s;
}

// A patch is a toroidal window on the scan, rotated by any angle and optionally mirrored.
struct Window {
    float ox = 0, oy = 0, c = 1, s = 0;
    bool flip = false;
    std::array<float, 2> map(float x, float y) const {
        x -= PATCH * .5f; y -= PATCH * .5f;
        if (flip) x = -x;
        return {ox + c * x - s * y, oy + s * x + c * y};
    }
};
C lookFast(const Source& s, const Window& w, int x, int y) {
    const auto p = w.map(x, y);
    return s.fast.at(wrap(int(std::floor(p[0] + .5f)), s.fast.n), wrap(int(std::floor(p[1] + .5f)), s.fast.n));
}
C lookFine(const Source& s, const Window& w, int x, int y) {  // Catmull-Rom on the oversampled scan
    const auto p = w.map(x, y);
    const float u = p[0] * OVER, v = p[1] * OVER;
    const int iu = int(std::floor(u)), iv = int(std::floor(v));
    auto weights = [](float t) {
        return std::array<float, 4>{t * (-.5f + t * (1 - .5f * t)), 1 + t * t * (-2.5f + 1.5f * t),
                                    t * (.5f + t * (2 - 1.5f * t)), t * t * (-.5f + .5f * t)};
    };
    const auto a = weights(u - iu), b = weights(v - iv);
    C out;
    for (int j = 0; j < 4; ++j)
        for (int i = 0; i < 4; ++i)
            out = out + s.fine.at(wrap(iu + i - 1, s.fine.n), wrap(iv + j - 1, s.fine.n)) * (a[i] * b[j]);
    return {std::max(out.r, 1e-4f), std::max(out.g, 1e-4f), std::max(out.b, 1e-4f)};
}

// Mismatch in an approximately perceptual space. Bright pixels cost extra so cuts follow bitumen, not stones.
float mismatch(C a, C b, float stone) {
    auto q = [](float v) { return std::sqrt(v); };
    const float r = q(a.r) - q(b.r), g = q(a.g) - q(b.g), u = q(a.b) - q(b.b);
    return r * r + 1.5f * g * g + .5f * u * u + stone * (lum(a) + lum(b));
}

// Minimum-cost 8-connected path along a LAP-wide band; returns the crossing position for each step.
std::vector<int> cut(const std::vector<float>& cost) {
    std::vector<float> d = cost;
    for (int s = 1; s < PATCH; ++s)
        for (int k = 0; k < LAP; ++k) {
            const float* p = &d[size_t(s - 1) * LAP];
            float best = p[k];
            if (k) best = std::min(best, p[k - 1] + 2e-4f);
            if (k + 1 < LAP) best = std::min(best, p[k + 1] + 2e-4f);
            d[size_t(s) * LAP + k] += best;
        }
    std::vector<int> path(PATCH);
    const float* last = &d[size_t(PATCH - 1) * LAP];
    int k = int(std::min_element(last, last + LAP) - last);
    for (int s = PATCH - 1; s >= 0; --s) {
        path[s] = k;
        if (!s) break;
        const float* p = &d[size_t(s - 1) * LAP];
        int b = k;
        if (k && p[k - 1] + 2e-4f < p[b]) b = k - 1;
        if (k + 1 < LAP && p[k + 1] + 2e-4f < p[b]) b = k + 1;
        k = b;
    }
    return path;
}

Image quilt(const Source& scan, std::mt19937& rng) {
    Image out(N);
    std::vector<uint8_t> filled(size_t(N) * N, 0);
    const int sc = Source::SC, sn = scan.fast.n;
    std::vector<float> used(scan.scar.size(), 0.f);
    auto cell = [&](const Window& w, int x, int y) {
        const auto p = w.map(x, y);
        return size_t(wrap(int(std::floor(p[1])), sn) / sc) * scan.cells + wrap(int(std::floor(p[0])), sn) / sc;
    };
    std::uniform_real_distribution<float> off(0, float(sn)), turn(0, 6.2831853f);
    double seamCost = 0;
    for (int cy = 0; cy < CELLS; ++cy)
        for (int cx = 0; cx < CELLS; ++cx) {
            const int X = cx * STEP, Y = cy * STEP;
            struct Probe { int x, y; C c; };
            std::vector<Probe> probes;
            for (int y = 0; y < PATCH; y += 3)
                for (int x = (y / 3) % 3; x < PATCH; x += 3) {
                    const bool band = x < LAP || y < LAP || x >= STEP || y >= STEP;
                    const int gx = wrap(X + x, N), gy = wrap(Y + y, N);
                    if (band && filled[size_t(gy) * N + gx]) probes.push_back({x, y, out.at(gx, gy)});
                }
            Window best;
            std::vector<C> patch(size_t(PATCH) * PATCH);
            float bestScore = 1e30f;
            for (int k = 0; k < CANDIDATES; ++k) {
                const float a = turn(rng);
                const Window w{off(rng), off(rng), std::cos(a), std::sin(a), (rng() & 1) != 0};
                float reuse = 0;
                int count = 0, scars = 0;
                for (int y = 4; y < PATCH; y += 12)
                    for (int x = 4; x < PATCH; x += 12, ++count) {
                        const size_t i = cell(w, x, y);
                        reuse += used[i];
                        scars += scan.scar[i];
                    }
                if (scars) continue;
                float score = .004f * reuse / count;
                if (!probes.empty()) {
                    float e = 0;
                    for (auto& p : probes) e += mismatch(p.c, lookFast(scan, w, p.x, p.y), 0);
                    score += e / probes.size();
                }
                if (score < bestScore) { bestScore = score; best = w; }
            }
            if (bestScore > 1e29f) throw std::runtime_error("no clean window found");
            for (int y = 0; y < PATCH; ++y)
                for (int x = 0; x < PATCH; ++x) {
                    used[cell(best, x, y)] += 1.f / (sc * sc);
                    patch[size_t(y) * PATCH + x] = lookFine(scan, best, x, y);
                }

            // One cut per side: 0 left, 1 right, 2 top, 3 bottom.
            std::array<std::vector<int>, 4> path;
            for (int side = 0; side < 4; ++side) {
                std::vector<float> cost(size_t(PATCH) * LAP, 0.f);
                bool any = false;
                for (int s = 0; s < PATCH; ++s)
                    for (int k = 0; k < LAP; ++k) {
                        const int a = (side & 1) ? STEP + k : k;
                        const int x = side < 2 ? a : s, y = side < 2 ? s : a;
                        const int gx = wrap(X + x, N), gy = wrap(Y + y, N);
                        if (!filled[size_t(gy) * N + gx]) continue;
                        any = true;
                        cost[size_t(s) * LAP + k] = mismatch(out.at(gx, gy), patch[size_t(y) * PATCH + x], .02f);
                    }
                if (any) path[side] = cut(cost);
            }
            std::vector<float> take(size_t(PATCH) * PATCH, 1.f);
            for (int y = 0; y < PATCH; ++y)
                for (int x = 0; x < PATCH; ++x) {
                    const int gx = wrap(X + x, N), gy = wrap(Y + y, N);
                    if (!filled[size_t(gy) * N + gx]) continue;
                    const bool keep = (!path[0].empty() && x < path[0][y]) ||
                                      (!path[1].empty() && x - STEP > path[1][y]) ||
                                      (!path[2].empty() && y < path[2][x]) ||
                                      (!path[3].empty() && y - STEP > path[3][x]);
                    if (keep) take[size_t(y) * PATCH + x] = 0;
                }
            // Soften each cut by one texel, which matches the scan's own edge sharpness.
            for (int y = 0; y < PATCH; ++y)
                for (int x = 0; x < PATCH; ++x) {
                    const int gx = wrap(X + x, N), gy = wrap(Y + y, N);
                    const size_t g = size_t(gy) * N + gx;
                    const C fresh = patch[size_t(y) * PATCH + x];
                    if (!filled[g]) { out.px[g] = fresh; continue; }
                    float a = 0, wsum = 0;
                    for (int j = -1; j <= 1; ++j)
                        for (int i = -1; i <= 1; ++i) {
                            const int u = x + i, v = y + j;
                            const float w = (i ? 1.f : 2.f) * (j ? 1.f : 2.f);
                            // The patch border always belongs to the old canvas.
                            const bool in = u >= 0 && v >= 0 && u < PATCH && v < PATCH;
                            a += w * (in ? take[size_t(v) * PATCH + u] : 0.f);
                            wsum += w;
                        }
                    a /= wsum;
                    if (a > 0 && a < 1) seamCost += mismatch(out.px[g], fresh, 0);
                    out.px[g] = out.px[g] * (1 - a) + fresh * a;
                }
            for (int y = 0; y < PATCH; ++y)
                for (int x = 0; x < PATCH; ++x)
                    filled[size_t(wrap(Y + y, N)) * N + wrap(X + x, N)] = 1;
        }
    std::printf("quilt: %d patches, seam cost %.1f\n", CELLS * CELLS, seamCost);
    return out;
}

// Periodic gradient noise with an integer number of cells per tile.
struct Noise {
    int cells;
    std::vector<std::array<float, 2>> g;
    Noise(int cells, std::mt19937& rng) : cells(cells), g(size_t(cells) * cells) {
        std::uniform_real_distribution<float> a(0, 6.2831853f);
        for (auto& v : g) { const float t = a(rng); v = {std::cos(t), std::sin(t)}; }
    }
    float operator()(float u, float v) const {
        u *= cells; v *= cells;
        const int x = int(std::floor(u)), y = int(std::floor(v));
        const float fx = u - x, fy = v - y;
        auto fade = [](float t) { return t * t * t * (t * (t * 6 - 15) + 10); };
        auto dotg = [&](int i, int j) {
            const auto& q = g[size_t(wrap(y + j, cells)) * cells + wrap(x + i, cells)];
            return q[0] * (fx - i) + q[1] * (fy - j);
        };
        const float sx = fade(fx), sy = fade(fy);
        const float a = dotg(0, 0) + (dotg(1, 0) - dotg(0, 0)) * sx;
        const float b = dotg(0, 1) + (dotg(1, 1) - dotg(0, 1)) * sx;
        return 1.5f * (a + (b - a) * sy);
    }
};

void grade(Image& im, std::mt19937& rng) {
    double r = 0, g = 0, b = 0, logSum = 0;
    for (auto c : im.px) { r += c.r; g += c.g; b += c.b; logSum += std::log(lum(c)); }
    const double k = 1. / im.px.size();
    const C mean{float(r * k), float(g * k), float(b * k)};
    const float gm = std::exp(float(logSum * k));
    const Noise n0(3, rng), n1(7, rng), n2(13, rng);
    for (int y = 0; y < N; ++y)
        for (int x = 0; x < N; ++x) {
            C& c = im.at(x, y);
            const float Y = lum(c);
            // Neutralise the scan's average cast, then keep part of the per-stone chroma.
            const C w{c.r / mean.r, c.g / mean.g, c.b / mean.b};
            const float wl = std::max(lum(w), 1e-4f);
            const float u = (x + .5f) / N, v = (y + .5f) / N;
            const float drift = 1 + MACRO * (n0(u, v) + .8f * n1(u, v) + .6f * n2(u, v));
            const float tone = std::pow(Y / gm, CONTRAST) * drift;
            c = {tone * TINT[0] * (1 + CHROMA * (w.r / wl - 1)),
                 tone * TINT[1] * (1 + CHROMA * (w.g / wl - 1)),
                 tone * TINT[2] * (1 + CHROMA * (w.b / wl - 1))};
        }
    double Y = 0;
    for (auto c : im.px) Y += lum(c);
    const float s = float(MEAN_ALBEDO / (Y * k));
    for (auto& c : im.px) c = c * s;
}

void write(const Image& im, const std::string& name) {
    FILE* f = std::fopen(name.c_str(), "wb");
    if (!f) throw std::runtime_error("cannot write " + name);
    std::fprintf(f, "P6\n%d %d\n255\n", im.n, im.n);
    std::vector<uint8_t> row(size_t(im.n) * 3);
    auto q = [](float v) { return uint8_t(std::lround(255.f * toSRGB(std::clamp(v, 0.f, 1.f)))); };
    for (int y = 0; y < im.n; ++y) {
        for (int x = 0; x < im.n; ++x) {
            const C c = im.at(x, y);
            row[3 * x] = q(c.r); row[3 * x + 1] = q(c.g); row[3 * x + 2] = q(c.b);
        }
        if (std::fwrite(row.data(), 1, row.size(), f) != row.size()) throw std::runtime_error("short write");
    }
    if (std::fclose(f)) throw std::runtime_error("cannot finish " + name);
}
} // namespace

int main(int argc, char** argv) try {
    if (argc < 3) { std::fprintf(stderr, "usage: road_synth scan16.ppm out.ppm [seed]\n"); return 2; }
    std::mt19937 rng(argc > 3 ? unsigned(std::atoi(argv[3])) : 20180915u);
    const int n = int(std::lround(N * SCAN_M / TILE_M));
    const Source scan = prepare(readScan(argv[1]), n);
    std::printf("scan resampled to %d px at %.3f mm/texel\n", n, 1000 * SCAN_M / n);
    Image road = quilt(scan, rng);
    grade(road, rng);
    write(road, argv[2]);
    return 0;
} catch (const std::exception& e) {
    std::fprintf(stderr, "road_synth: %s\n", e.what());
    return 1;
}
