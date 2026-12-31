#pragma once
// Small DSP toolkit. Double precision state, float buffers, fully deterministic.
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <vector>

namespace apexsound {
constexpr double kPi = 3.14159265358979323846, kTau = 2 * kPi;
constexpr int kRate = 48000;       // delivery rate
constexpr int kOver = 4;           // power-unit oversampling
constexpr int kFast = kRate * kOver;
using Buf = std::vector<float>;

inline double clamp01(double x) { return x < 0 ? 0 : x > 1 ? 1 : x; }
inline double lerp(double a, double b, double t) { return a + (b - a) * t; }
inline double smooth01(double x) { x = clamp01(x); return x * x * (3 - 2 * x); }
inline double db(double d) { return std::pow(10.0, d / 20); }

struct Rng {
    uint64_t s;
    explicit Rng(uint64_t seed) : s(seed) {}
    uint64_t next() {
        uint64_t z = (s += 0x9E3779B97F4A7C15ull);
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
        return z ^ (z >> 31);
    }
    double uni() { return (next() >> 11) * 0x1.0p-53; }
    double bi() { return 2 * uni() - 1; }
    // Sum of uniforms: bounded at +/-3.46 sigma, so no freak outliers reach the limiter.
    double gauss() { return (uni() + uni() + uni() + uni() - 2) * 1.7320508; }
};

struct OnePole { // low pass
    double a = 1, y = 0;
    void set(double fc, double fs) { a = 1 - std::exp(-kTau * std::min(fc, fs * .49) / fs); }
    double lp(double x) { return y += a * (x - y); }
    double hp(double x) { return x - lp(x); }
};

struct Biquad {
    double b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0, z1 = 0, z2 = 0;
    double operator()(double x) {
        double y = b0 * x + z1;
        z1 = b1 * x - a1 * y + z2;
        z2 = b2 * x - a2 * y;
        return y;
    }
    void norm(double a0) { b0 /= a0; b1 /= a0; b2 /= a0; a1 /= a0; a2 /= a0; }
    void band(double f, double q, double fs) { // unity peak gain
        double w = kTau * f / fs, al = std::sin(w) / (2 * q);
        b0 = al; b1 = 0; b2 = -al; a1 = -2 * std::cos(w); a2 = 1 - al; norm(1 + al);
    }
    void low(double f, double q, double fs) {
        double w = kTau * f / fs, al = std::sin(w) / (2 * q), c = std::cos(w);
        b0 = b2 = (1 - c) / 2; b1 = 1 - c; a1 = -2 * c; a2 = 1 - al; norm(1 + al);
    }
    void high(double f, double q, double fs) {
        double w = kTau * f / fs, al = std::sin(w) / (2 * q), c = std::cos(w);
        b0 = b2 = (1 + c) / 2; b1 = -(1 + c); a1 = -2 * c; a2 = 1 - al; norm(1 + al);
    }
    void peak(double f, double q, double gainDb, double fs) {
        double A = std::pow(10, gainDb / 40), w = kTau * f / fs, al = std::sin(w) / (2 * q), c = std::cos(w);
        b0 = 1 + al * A; b1 = -2 * c; b2 = 1 - al * A; a1 = -2 * c; a2 = 1 - al / A; norm(1 + al / A);
    }
};

struct Band { // white noise in, roughly unit-RMS noise between f1 and f2 out
    OnePole hi, lo; double g;
    Band(double f1, double f2, double fs) { hi.set(f2, fs); lo.set(f1, fs); g = std::sqrt((2 - hi.a) / hi.a * (f1 + f2) / f2); }
    double operator()(double w) { return g * lo.hp(hi.lp(w)); }
};
struct Slow { // unit-RMS random wander below fc
    OnePole p; double g;
    Slow(double fc, double fs) { p.set(fc, fs); g = std::sqrt((2 - p.a) / p.a); }
    double operator()(double w) { return g * p.lp(w); }
};

struct Delay { // fractional read by linear interpolation
    std::vector<float> d;
    unsigned mask = 0, w = 0;
    explicit Delay(int maxSamples = 16) { init(maxSamples); }
    void init(int maxSamples) {
        unsigned n = 16;
        while (n < unsigned(maxSamples + 4)) n <<= 1;
        d.assign(n, 0.f); mask = n - 1; w = 0;
    }
    void push(double x) { d[++w & mask] = float(x); }
    double at(double n) const { // n samples before the newest value
        unsigned i = unsigned(n);
        double f = n - i;
        return d[(w - i) & mask] * (1 - f) + d[(w - i - 1) & mask] * f;
    }
};

// Smooth random field on a line. Sampling it by distance travelled makes texture
// pitch rise with speed, which is how road-induced noise behaves.
inline double hashNoise(int64_t i, uint64_t seed) {
    Rng r(uint64_t(i) * 0xD6E8FEB86659FD93ull ^ seed);
    r.next();
    return 2 * r.uni() - 1;
}
inline double lineNoise(double x, uint64_t seed) {
    double f = std::floor(x), t = x - f;
    int64_t i = int64_t(f);
    double a = hashNoise(i - 1, seed), b = hashNoise(i, seed), c = hashNoise(i + 1, seed), d = hashNoise(i + 2, seed);
    return b + .5 * t * (c - a + t * (2 * a - 5 * b + 4 * c - d + t * (3 * (b - c) + d - a)));
}

struct LineNoise { // lineNoise() with its four control points kept until the position leaves the cell
    uint64_t seed; int64_t cell = INT64_MIN; double a = 0, b = 0, c = 0, d = 0;
    explicit LineNoise(uint64_t s = 0) : seed(s) {}
    double operator()(double x) {
        const double f = std::floor(x), t = x - f; const int64_t i = int64_t(f);
        if (i == cell + 1) { a = b; b = c; c = d; d = hashNoise(i + 2, seed); }
        else if (i != cell) { a = hashNoise(i - 1, seed); b = hashNoise(i, seed); c = hashNoise(i + 1, seed); d = hashNoise(i + 2, seed); }
        cell = i;
        return b + .5 * t * (c - a + t * (2 * a - 5 * b + 4 * c - d + t * (3 * (b - c) + d - a)));
    }
};

// Linear-phase 4:1 decimator with its delay removed. Kaiser window, 20.3 kHz pass, 24 kHz stop.
struct Decimator {
    std::vector<float> h, ring;    // ring is written twice so every read is contiguous
    unsigned w = 0;
    static constexpr int kTaps = 353;
    Decimator() : h(kTaps + 7, 0.f), ring(2048, 0.f) {
        auto i0 = [](double x) { double s = 1, t = 1; for (int k = 1; k < 40; ++k) { t *= x / (2 * k) * x / (2 * k); s += t; } return s; };
        const double beta = 10.06, fc = 22150.0 / kFast;
        const int m = kTaps / 2;
        double sum = 0;
        std::vector<double> k(kTaps);
        for (int i = 0; i < kTaps; ++i) {
            double x = i - m, sinc = x == 0 ? 2 * fc : std::sin(kTau * fc * x) / (kPi * x);
            double r = x / m;
            k[i] = sinc * i0(beta * std::sqrt(std::max(0.0, 1 - r * r))) / i0(beta);
            sum += k[i];
        }
        for (int i = 0; i < kTaps; ++i) h[i] = float(k[i] / sum);
    }
    void push(double x) { ++w; ring[w & 1023] = ring[(w & 1023) + 1024] = float(x); }
    double out() const {
        const float* p = &ring[(w & 1023) + 1024 - (kTaps - 1)]; // symmetric kernel, so order does not matter
        float acc[8] = {0, 0, 0, 0, 0, 0, 0, 0};
        int i = 0;
        for (; i + 8 <= kTaps; i += 8) for (int j = 0; j < 8; ++j) acc[j] += h[i + j] * p[i + j];
        double s = 0;
        for (; i < kTaps; ++i) s += h[i] * p[i];
        for (float a : acc) s += a;
        return s;
    }
    static constexpr int delayFast() { return kTaps / 2; }
};

inline void fft(std::vector<std::complex<double>>& a) {
    const size_t n = a.size();
    for (size_t i = 1, j = 0; i < n; ++i) {
        size_t bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) std::swap(a[i], a[j]);
    }
    for (size_t len = 2; len <= n; len <<= 1) {
        std::complex<double> wl = std::polar(1.0, -kTau / len);
        for (size_t i = 0; i < n; i += len) {
            std::complex<double> w = 1;
            for (size_t k = 0; k < len / 2; ++k, w *= wl) {
                auto u = a[i + k], v = a[i + k + len / 2] * w;
                a[i + k] = u + v; a[i + k + len / 2] = u - v;
            }
        }
    }
}
} // namespace apexsound
