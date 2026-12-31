// Host-side PPM loading, mip generation and a CPU sampler matching the CUDA texture setup.
#pragma once
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace sh {

// RGBA8, sRGB-encoded, row 0 is v=0 (the bottom of the picture).
struct Image {
    int w = 0, h = 0;
    std::vector<uint8_t> px;
    std::string error;
    bool ok() const { return w > 0 && h > 0 && px.size() == size_t(w) * h * 4; }
};

inline float decodeSrgb(float a) { return a <= .04045f ? a / 12.92f : std::pow((a + .055f) / 1.055f, 2.4f); }
inline float encodeSrgb(float a) { a = std::min(1.f, std::max(0.f, a)); return a <= .0031308f ? a * 12.92f : 1.055f * std::pow(a, 1 / 2.4f) - .055f; }

// Binary P6, any header whitespace and comments, 8 or 16 bits per channel. Check ok() / error.
inline Image loadPPM(const std::string& path) {
    Image im;
    auto fail = [&](const char* why) { im.w = im.h = 0; im.px.clear(); im.error = path + ": " + why; return im; };
    FILE* f = std::fopen(path.c_str(), "rb");
    if (!f) return fail("cannot open");
    struct Closer { FILE* f; ~Closer() { std::fclose(f); } } closer{f};
    if (std::fgetc(f) != 'P' || std::fgetc(f) != '6') return fail("not a binary P6 PPM");
    long v[3];
    for (long& x : v) {
        int c = std::fgetc(f);
        while (c == '#' || std::isspace(c)) { if (c == '#') while (c != '\n' && c != EOF) c = std::fgetc(f); else c = std::fgetc(f); }
        if (!std::isdigit(c)) return fail("bad header");
        for (x = 0; std::isdigit(c); c = std::fgetc(f)) { x = x * 10 + (c - '0'); if (x > 1000000) return fail("bad header value"); }
        if (!std::isspace(c)) return fail("bad header");  // exactly one separator precedes the pixels
    }
    if (v[0] < 1 || v[1] < 1 || v[0] > 32768 || v[1] > 32768 || v[2] < 1 || v[2] > 65535) return fail("unsupported size or depth");
    int w = int(v[0]), h = int(v[1]), bytes = v[2] > 255 ? 2 : 1;
    im.w = w; im.h = h; im.px.resize(size_t(w) * h * 4);
    std::vector<uint8_t> row(size_t(w) * 3 * bytes);
    for (int y = 0; y < h; ++y) {
        if (std::fread(row.data(), 1, row.size(), f) != row.size()) return fail("truncated pixel data");
        uint8_t* d = &im.px[size_t(h - 1 - y) * w * 4];
        for (int x = 0; x < w; ++x, d += 4) {
            for (int c = 0; c < 3; ++c) {
                int s = bytes == 1 ? row[x * 3 + c] : (row[(x * 3 + c) * 2] << 8 | row[(x * 3 + c) * 2 + 1]);
                d[c] = uint8_t(std::min(255L, (s * 255L + v[2] / 2) / v[2]));
            }
            d[3] = 255;
        }
    }
    return im;
}

// Full chain down to 1x1, box filtered in linear light and stored sRGB-encoded. Handles odd sizes.
inline std::vector<Image> buildMips(Image base) {
    std::vector<Image> chain;
    if (!base.ok()) return chain;
    float lut[256];
    for (int i = 0; i < 256; ++i) lut[i] = decodeSrgb(i / 255.f);
    std::vector<uint8_t> enc(16385);
    for (int i = 0; i <= 16384; ++i) enc[i] = uint8_t(encodeSrgb(i / 16384.f) * 255.f + .5f);
    chain.push_back(std::move(base));
    while (chain.back().w > 1 || chain.back().h > 1) {
        const Image& a = chain.back(); Image b;
        b.w = std::max(1, a.w / 2); b.h = std::max(1, a.h / 2); b.px.resize(size_t(b.w) * b.h * 4);
        for (int y = 0; y < b.h; ++y) {
            int y0 = int(int64_t(y) * a.h / b.h), y1 = std::max(y0 + 1, int(int64_t(y + 1) * a.h / b.h));
            for (int x = 0; x < b.w; ++x) {
                int x0 = int(int64_t(x) * a.w / b.w), x1 = std::max(x0 + 1, int(int64_t(x + 1) * a.w / b.w));
                float s[3] = {0, 0, 0}; int n = 0;
                for (int j = y0; j < y1; ++j) for (int i = x0; i < x1; ++i, ++n)
                    for (int c = 0; c < 3; ++c) s[c] += lut[a.px[(size_t(j) * a.w + i) * 4 + c]];
                uint8_t* d = &b.px[(size_t(y) * b.w + x) * 4];
                for (int c = 0; c < 3; ++c) d[c] = enc[int(s[c] / n * 16384.f + .5f)];
                d[3] = 255;
            }
        }
        chain.push_back(std::move(b));
    }
    return chain;
}

// Trilinear, repeat addressing, texel centres at (i+0.5)/size: the same convention as a normalized-coordinate CUDA texture.
inline void sampleMips(const std::vector<Image>& m, float u, float v, float uvFootprint, float rgb[3]) {
    rgb[0] = rgb[1] = rgb[2] = 1.f;
    if (m.empty()) return;
    static const std::vector<float> lut = [] { std::vector<float> t(256); for (int i = 0; i < 256; ++i) t[i] = decodeSrgb(i / 255.f); return t; }();
    float lod = std::log2(std::max(uvFootprint * std::max(m[0].w, m[0].h), 1.f));
    lod = std::min(lod, float(m.size() - 1));
    int l0 = int(lod), l1 = std::min(l0 + 1, int(m.size()) - 1); float t = lod - l0;
    u -= std::floor(u); v -= std::floor(v);
    auto bil = [&](const Image& a, float out[3]) {
        float x = u * a.w - .5f, y = v * a.h - .5f, fx = std::floor(x), fy = std::floor(y); x -= fx; y -= fy;
        auto wrap = [](int i, int n) { i %= n; return i < 0 ? i + n : i; };
        int x0 = wrap(int(fx), a.w), x1 = wrap(int(fx) + 1, a.w), y0 = wrap(int(fy), a.h), y1 = wrap(int(fy) + 1, a.h);
        for (int c = 0; c < 3; ++c) {
            auto p = [&](int i, int j) { return lut[a.px[(size_t(j) * a.w + i) * 4 + c]]; };
            out[c] = (p(x0, y0) * (1 - x) + p(x1, y0) * x) * (1 - y) + (p(x0, y1) * (1 - x) + p(x1, y1) * x) * y;
        }
    };
    float a[3], b[3]; bil(m[l0], a); bil(m[l1], b);
    for (int c = 0; c < 3; ++c) rgb[c] = a[c] + (b[c] - a[c]) * t;
}

}  // namespace sh
