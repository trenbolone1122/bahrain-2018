// Engine and gear-change layers played from real, openly licensed recordings (see assets/CREDITS.md).
// The source engine is a road car's, not this car's. It is matched by firing rate: the crank angle of the
// recording is tracked, then the recording is read so that its firing phase follows the shared rpm timeline.
// Full-load and overrun passages are separate layers. No event time comes from the recording.
// Copy of apex/sound/sampled.cpp for the Bahrain film. Changed: firings vary in time and strength, less drive on the
// recording, more of its own hiss, deeper ignition gaps, and revs that kick past the target after a downshift.
#include "../apex/sound/sound.h"
#include <cstdio>
#include <cstring>
#include <fstream>
#include <stdexcept>

namespace apexsound {
namespace {
Stereo readWav(const std::string& path) { // 48 kHz stereo, 32-bit float
    std::ifstream f(path, std::ios::binary);
    if (!f) throw std::runtime_error("missing recording " + path);
    std::vector<char> d((std::istreambuf_iterator<char>(f)), {});
    auto u32 = [&](size_t i) { uint32_t v; std::memcpy(&v, &d[i], 4); return v; };
    auto u16 = [&](size_t i) { uint16_t v; std::memcpy(&v, &d[i], 2); return v; };
    bool good = false;
    for (size_t p = 12; p + 8 <= d.size();) {
        const size_t len = u32(p + 4), at = p + 8;
        if (!std::memcmp(&d[p], "fmt ", 4)) good = u16(at + 2) == 2 && u32(at + 4) == uint32_t(kRate) && u16(at + 14) == 32;
        if (!std::memcmp(&d[p], "data", 4)) {
            if (!good) break;
            const size_t n = std::min(len, d.size() - at) / 8;
            Stereo s; s.resize(n);
            for (size_t i = 0; i < n; ++i) { std::memcpy(&s.l[i], &d[at + 8 * i], 4); std::memcpy(&s.r[i], &d[at + 8 * i + 4], 4); }
            return s;
        }
        p = at + len + (len & 1);
    }
    throw std::runtime_error("need 48 kHz stereo float: " + path);
}

struct Sinc { // 16-tap windowed-sinc read
    static constexpr int kP = 512, kL = 16;
    std::vector<float> h = std::vector<float>(size_t((kP + 1) * kL));
    Sinc() {
        for (int p = 0; p <= kP; ++p) {
            double sum = 0;
            for (int k = 0; k < kL; ++k) {
                const double x = k - (kL / 2 - 1) - double(p) / kP, w = .5 + .5 * std::cos(kPi * x / (kL / 2 + .5));
                sum += h[size_t(p * kL + k)] = float((std::fabs(x) < 1e-9 ? 1 : std::sin(.94 * kPi * x) / (kPi * x) / .94) * w);
            }
            for (int k = 0; k < kL; ++k) h[size_t(p * kL + k)] = float(h[size_t(p * kL + k)] / sum);
        }
    }
    double operator()(const Buf& b, double at) const {
        const long i = long(std::floor(at)); const float* q = &h[size_t(std::lround((at - i) * kP)) * kL];
        if (i < kL || i + kL >= long(b.size())) return 0;
        double s = 0;
        for (int k = 0; k < kL; ++k) s += q[k] * b[size_t(i - (kL / 2 - 1) + k)];
        return s;
    }
};

// Crank phase of the recording, in periods of half its firing rate (the strongest steady partial).
struct Source {
    static constexpr double kHop = .01;
    Stereo x;
    std::vector<double> f, ph; // per hop
    double locked = 0;         // share of hops where the partial stands clear of its surroundings

    struct Guide { double t, f; };
    // g: rough course of the partial, read off a spectrogram; the tracker searches +/- 9 % around it.
    // ladder: the multiples of it that the recording shows. smooth: hops of phase smoothing; flutter faster than that stays in the sound.
    Source(const std::string& path, const std::vector<Guide>& g, const std::vector<std::array<double, 2>>& ladder, int smooth) : x(readWav(path)) {
        auto guide = [&](double t) { size_t i = 1; while (i + 1 < g.size() && g[i].t < t) ++i; return lerp(g[i - 1].f, g[i].f, clamp01((t - g[i - 1].t) / (g[i].t - g[i - 1].t))); };
        const int D = 12, R = kRate / D;
        std::vector<double> y(x.l.size() / D);
        { // low-pass at 1.6 kHz, keep every 12th sample
            const int M = 72; std::vector<double> h(2 * M + 1); double sum = 0;
            for (int k = -M; k <= M; ++k) sum += h[size_t(k + M)] = (k ? std::sin(kTau * 1600 * k / kRate) / (kPi * k) : 2 * 1600.0 / kRate) * (.5 + .5 * std::cos(kPi * k / (M + 1)));
            for (size_t i = 0; i < y.size(); ++i) for (int k = -M; k <= M; ++k) { const long q = long(i * D) + k; if (q >= 0 && q < long(x.l.size())) y[i] += h[size_t(k + M)] / sum * (x.l[size_t(q)] + x.r[size_t(q)]); }
        }
        const size_t hops = size_t(double(y.size()) / R / kHop);
        const int W = int(.09 * R), C = 61; // half window, candidates
        std::vector<double> win(size_t(2 * W + 1));
        for (int k = -W; k <= W; ++k) win[size_t(k + W)] = .5 + .5 * std::cos(kPi * k / (W + 1));
        auto power = [&](size_t j, double hz) {
            const long c = long(j * kHop * R); const std::complex<double> st = std::polar(1.0, -kTau * hz / R);
            std::complex<double> w = std::polar(1.0, kTau * hz / R * W), s = 0;
            for (int k = -W; k <= W; ++k, w *= st) { const long q = c + k; if (q >= 0 && q < long(y.size())) s += win[size_t(k + W)] * y[size_t(q)] * w; }
            return std::norm(s) + 1e-9;
        };
        auto cand = [&](size_t j, int c) { return guide(j * kHop) * (.91 + .18 * c / (C - 1)); };
        std::vector<std::vector<float>> S(hops, std::vector<float>(size_t(C))), best = S;
        std::vector<std::vector<int>> from(hops, std::vector<int>(size_t(C), 0));
        for (size_t j = 0; j < hops; ++j) for (int c = 0; c < C; ++c) { const double hz = cand(j, c); double v = 0; for (auto& q : ladder) v += q[1] * std::log(power(j, q[0] * hz)); S[j][size_t(c)] = float(v); }
        best[0] = S[0];
        for (size_t j = 1; j < hops; ++j) for (int c = 0; c < C; ++c) {
            float b = -1e9f; for (int p = std::max(0, c - 6); p <= std::min(C - 1, c + 6); ++p) { const float v = best[j - 1][size_t(p)] - .12f * float((p - c) * (p - c)); if (v > b) { b = v; from[j][size_t(c)] = p; } }
            best[j][size_t(c)] = b + S[j][size_t(c)];
        }
        f.resize(hops); ph.resize(hops);
        int c = int(std::max_element(best.back().begin(), best.back().end()) - best.back().begin());
        for (size_t j = hops; j-- > 0;) { f[j] = cand(j, c); c = from[j][size_t(c)]; }
        { std::vector<double> s = f; for (size_t j = 2; j + 2 < hops; ++j) f[j] = (s[j - 2] + 2 * s[j - 1] + 3 * s[j] + 2 * s[j + 1] + s[j + 2]) / 9; }
        for (size_t j = 1; j < hops; ++j) ph[j] = ph[j - 1] + .5 * (f[j] + f[j - 1]) * kHop;
        // Beat the partial against the rough phase; what is left is the phase error.
        std::vector<double> err(hops); size_t clear = 0;
        for (size_t j = 0; j < hops; ++j) {
            const long mid = long(j * kHop * R); std::complex<double> s = 0; double e = 0;
            for (int k = -W; k <= W; ++k) { const long q = mid + k; if (q < 0 || q >= long(y.size())) continue; const double v = win[size_t(k + W)] * y[size_t(q)]; s += v * std::polar(1.0, -kTau * phaseAt(double(q) / R)); e += v * v; }
            err[j] = std::arg(s) / kTau; clear += std::norm(s) > 12 * e;
            if (j) err[j] -= std::round(err[j] - err[j - 1]);
        }
        locked = double(clear) / double(hops);
        for (size_t j = 0; j < hops; ++j) { double a = 0, w = 0; for (long k = -smooth; k <= smooth; ++k) { const long q = long(j) + k; if (q >= 0 && q < long(hops)) { a += (smooth + 1 - std::labs(k)) * err[size_t(q)]; w += smooth + 1 - std::labs(k); } } ph[j] += a / w; }
        for (size_t j = 1; j < hops; ++j) ph[j] = std::max(ph[j], ph[j - 1] + 1e-3);
        for (size_t j = 1; j + 1 < hops; ++j) f[j] = (ph[j + 1] - ph[j - 1]) / (2 * kHop);
    }
    double phaseAt(double t) const { const double u = std::clamp(t / kHop, 0.0, double(ph.size() - 1) - 1e-6); const size_t i = size_t(u); return lerp(ph[i], ph[i + 1], u - i); }
    double freqAt(double t) const { const double u = std::clamp(t / kHop, 0.0, double(f.size() - 1) - 1e-6); const size_t i = size_t(u); return lerp(f[i], f[i + 1], u - i); }
    double timeAt(double p) const { const size_t i = size_t(std::clamp<long>(long(std::upper_bound(ph.begin(), ph.end(), p) - ph.begin()) - 1, 0, long(ph.size()) - 2)); return kHop * (i + clamp01((p - ph[i]) / (ph[i + 1] - ph[i]))); }
};
struct Range { double a, b; };
} // namespace

namespace {
struct Voice { // one recorded engine: where it pulls, where it coasts, how long a passage may run
    Source src; std::vector<Range> pull, coast; double longest, tolerance; Buf even;
    Voice(Source s, std::vector<Range> p, std::vector<Range> c, double len, double tol) : src(std::move(s)), pull(std::move(p)), coast(std::move(c)), longest(len), tolerance(tol) {
        // Slow level of the recording, evened out in part so that a jump between passages is not a jump in volume.
        even.assign(src.x.l.size(), 1.f); double e = 0; const double k = 1 - std::exp(-1 / (.25 * kRate)); std::vector<double> z(even.size());
        for (int dirn = 0; dirn < 2; ++dirn) for (size_t j = 0; j < z.size(); ++j) { const size_t i = dirn ? z.size() - 1 - j : j; e += k * (.5 * (src.x.l[i] * src.x.l[i] + src.x.r[i] * src.x.r[i]) - e); z[i] += .5 * e; }
        for (size_t i = 0; i < z.size(); ++i) even[i] = float(std::pow(z[i] + 1e-6, -.5 * .7));
    }
};
struct Played { Stereo on, off; double ratioOn = 0, ratioOff = 0; };

// The engine-bay recording holds most of its energy between 150 and 400 Hz and is 12 dB down by 700 Hz, so on its own it
// reads as a hum. This evens the balance and steepens the wave, as loud exhaust pulses do, which fills in the middle.
struct Voicing {
    struct Ch { Biquad a, b, c, d, top; OnePole dc; } ch[2]; double e = 1e-3, drive;
    Voicing(double cut, double lift, double drv) : drive(drv) {
        for (auto& q : ch) { q.a.peak(255, .75, -cut, kRate); q.b.peak(170, .9, -.4 * cut, kRate); q.c.peak(900, .6, lift, kRate); q.d.peak(2600, .6, lift, kRate); q.top.low(9000, .7, kRate); q.dc.set(30, kRate); }
    }
    std::array<double, 2> operator()(double l, double r) {
        e += .0002 * (.5 * (l * l + r * r) - e); const double n = 1 / std::sqrt(e + 1e-7); std::array<double, 2> y{l, r};
        for (int k = 0; k < 2; ++k) { Ch& q = ch[k]; const double v = q.d(q.c(q.b(q.a(y[size_t(k)])))) * n; y[size_t(k)] = q.dc.hp(q.top(std::tanh(drive * v + .35) - std::tanh(.35))); }
        return y;
    }
};

} double overrunLevel = .72; namespace { // the shut engine against the pulling one; set higher on board, where the falling revs lead
Played play(const Voice& V, const Timeline& T, const std::vector<double>& P, uint64_t seed) {
    static const Sinc read;
    const Source& src = V.src; const size_t n = T.samples();
    auto target = [&](double t) { const double u = std::clamp((t - T.t0) * kCtl, 0.0, double(P.size() - 1) - 1e-6); const size_t i = size_t(u); return lerp(P[i], P[i + 1], u - i); };
    auto want = [&](double t) { return T.at(t).rpm / 40.0; };
    struct Seg { double t0, t1, off; };
    auto plan = [&](const std::vector<Range>& where, uint64_t s, double blend, double& ratioSum) {
        Rng r(seed ^ s); std::vector<Seg> out; std::vector<double> used; double off = 0, born = -1e9; size_t count = 0; ratioSum = 0;
        auto inside = [&](double a) { for (auto& w : where) if (a >= w.a && a <= w.b) return true; return false; };
        double lo = 1e9, hi = 0; for (auto& w : where) for (double a = w.a; a < w.b; a += .02) { lo = std::min(lo, src.freqAt(a)); hi = std::max(hi, src.freqAt(a)); }
        const double end = T.t0 + double(n) / kRate;
        for (double t = T.t0; t < end; t += .005) {
            const double ft = want(t + .01), near = ft / std::clamp(ft, lo, hi); // smallest pitch change on offer
            bool keep = born > -1e8 && t - born < V.longest; // the render starts before zero, so a negative time is a real start
            if (keep) {
                const double a = src.timeAt(target(t) + off), b = src.timeAt(target(t + blend + .01) + off), ratio = ft / src.freqAt(a);
                keep = inside(a) && inside(b) && std::fabs(std::log(ratio / near)) < V.tolerance;
            }
            if (!keep) {
                double bestCost = 1e9, at = where[0].a;
                for (int k = 0; k < 80; ++k) {
                    const Range& w = where[size_t(r.next() % where.size())]; const double a = lerp(w.a, w.b - blend * 2.2, r.uni());
                    // A long run matters more than an exact match: near the end of a rev-up the next jump is only moments away.
                    double cost = std::fabs(std::log(ft / src.freqAt(a) / near)) / .12 + .5 * r.uni() + 5 * std::max(0.0, 1 - (w.b - 2.2 * blend - a) / 1.6);
                    for (size_t q = 0; q < used.size() && q < 5; ++q) cost += 2.5 * std::max(0.0, 1 - std::fabs(a - used[used.size() - 1 - q]) / .3);
                    if (cost < bestCost) { bestCost = cost; at = a; }
                }
                used.push_back(at);
                off = 4 * std::round((src.phaseAt(at) - target(t)) / 4); // whole engine cycles, so firing order never slips
                born = t; if (!out.empty()) out.back().t1 = t; out.push_back({t, end + 1, off});
            }
            ratioSum += ft / src.freqAt(src.timeAt(target(t) + off)); ++count;
        }
        ratioSum /= double(std::max<size_t>(count, 1));
        return out;
    };
    auto run = [&](const std::vector<Seg>& segs, double blend) {
        Stereo o; o.resize(n);
        for (const Seg& g : segs) {
            const long a = std::max(0l, long((g.t0 - T.t0 - blend / 2) * kRate)), b = std::min(long(n), long((g.t1 - T.t0 + blend / 2) * kRate));
            for (long i = a; i < b; ++i) {
                const double t = T.t0 + double(i) / kRate, u = src.timeAt(target(t) + g.off) * kRate;
                const double in = &g == &segs.front() ? 1 : clamp01((t - g.t0) / blend + .5), out = clamp01((g.t1 - t) / blend + .5);
                const double w = std::pow(smooth01(in) * smooth01(out), .7) * V.even[std::min(size_t(u), V.even.size() - 1)];
                o.l[size_t(i)] += float(w * read(src.x.l, u)); o.r[size_t(i)] += float(w * read(src.x.r, u));
            }
        }
        return o;
    };
    Played p; const auto on = plan(V.pull, 0xA1, .060, p.ratioOn), off = plan(V.coast, 0xB2, .070, p.ratioOff);
    p.on = run(on, .060); p.off = run(off, .070); std::printf("passages: %zu under load, %zu on overrun\n", on.size(), off.size());
    return p;
}
} // namespace

Stereo renderSampledEngine(const Timeline& T, const std::string& dir, uint64_t seed) {
    // A: four-cylinder at up to 8,900 rpm, engine bay. Its firing rate matches one bank of three of this car nearly
    //    one to one, and it shows every half order, which is where the roughness is. This is the body of the sound.
    // B: V8 engine compartment, tracked at half its firing rate. Its firing rate matches both banks together; upper range only.
    static const Voice A(Source(dir + "/engine2.wav",
        {{0, 150}, {.45, 165}, {2.5, 295}, {3.2, 212}, {3.5, 202}, {6.2, 294}, {6.35, 290}, {6.95, 216}, {8.25, 235}, {8.5, 231}, {9.2, 181}, {12.1, 152}, {12.7, 120}, {13.49, 122}, {13.5, 141}, {14.4, 171},
         {16.38, 299}, {17.1, 212}, {17.3, 205}, {19.95, 296}, {20.6, 218}, {24.85, 294}, {25.4, 229}, {29.2, 260}, {30.8, 231}, {32.36, 199}, {33.9, 171}, {35.2, 164}, {35.5, 160}},
        {{.5, .3}, {.75, .8}, {1, 1}, {1.25, .8}, {1.5, .5}, {1.75, .3}, {2, .4}}, 6),
        {{.60, 2.40}, {3.60, 6.10}, {7.05, 8.15}, {14.60, 16.30}, {17.40, 19.85}, {20.75, 24.70}, {25.60, 29.10}}, {{29.40, 35.10}, {9.35, 11.95}}, 6.0, .30);
    static const Voice B(Source(dir + "/engine.wav",
        {{0, 178}, {2, 190}, {4.2, 203}, {5.5, 222}, {7.05, 247}, {7.3, 236}, {7.6, 192}, {8.5, 200}, {10.3, 214}, {12, 196}, {13.5, 173}, {14.7, 152}, {15.1, 222}, {16, 198}, {18.2, 178}},
        {{1, 1}, {2, .7}, {3, .5}}, 5), {{4.35, 7.08}, {7.85, 10.15}}, {{10.55, 14.45}}, 4.0, .32);
    const size_t n = T.samples(), per = size_t(kRate / kCtl);
    // Target phase: one bank of three fires 1.5 times per turn. The shared rpm is a smooth curve; a real crank is not
    // that steady, so small unsteadiness is added here (authored): wander of 0.35 % and driveline shudder after a gear
    // change, about 1 % at first, gone within 0.3 s. It averages to zero and does not move any event.
    std::vector<double> P(T.c.size()); size_t sh = 0;
    for (size_t i = 1; i < P.size(); ++i) {
        const double t = T.t(i); while (sh + 1 < T.shifts.size() && T.shifts[sh + 1].t <= t) ++sh;
        double f = .0050 * (lineNoise(t * 17, seed + 41) + .6 * lineNoise(t * 41, seed + 42));
        if (!T.shifts.empty() && t >= T.shifts[sh].t) { const double d = t - T.shifts[sh].t; f += .011 * std::exp(-d / .09) * std::sin(kTau * 13 * d); }
        P[i] = P[i - 1] + 1.5 / 60 * .5 * (T.c[i].rpm + T.c[i - 1].rpm) * (1 + f) / kCtl;
    }
    // No two combustions arrive alike: the phase wanders from firing to firing, more when the engine is shut or shifting.
    std::vector<double> Q = P;
    for (size_t i = 0; i < Q.size(); ++i) { const double rough = 1.7 - .7 * clamp01(T.c[i].load); Q[i] += rough * (.012 * lineNoise(P[i] * 2, seed + 43) + .006 * lineNoise(P[i] * 4.3, seed + 44)); }
    for (size_t i = 1; i < Q.size(); ++i) Q[i] = std::max(Q[i], Q[i - 1] + 1e-7);
    const Played a = play(A, T, Q, seed), b = play(B, T, Q, seed ^ 0x51);
    std::printf("recorded engines: A %.1f s, partial clear in %.0f %%, played at %.2fx under load and %.2fx on overrun; B %.1f s, %.0f %%, %.2fx and %.2fx\n",
        A.src.x.l.size() / double(kRate), 100 * A.src.locked, a.ratioOn, a.ratioOff, B.src.x.l.size() / double(kRate), 100 * B.src.locked, b.ratioOn, b.ratioOff);

    Stereo o; o.resize(n);
    OnePole ease; ease.set(110, kRate); double gate = 1;
    struct Ch { OnePole low, r1, r2; Biquad cutB, cutB2, air, air2; } ch[2];
    for (auto& q : ch) { q.low.set(1500, kRate); q.r1.set(42, kRate); q.r2.set(42, kRate); q.cutB.high(320, .7, kRate); q.cutB2.high(420, .7, kRate); q.air.high(650, .7, kRate); q.air2.high(650, .7, kRate); }
    Voicing onTone(9, 6, .75), offTone(8, 5, .6); double airLevel = 1e-3;
    sh = 0;
    for (size_t i = 0; i < n; ++i) {
        const Ctl& c = T.c[std::min(i / per, T.c.size() - 1)];
        const double t = T.t0 + double(i) / kRate; while (sh + 1 < T.shifts.size() && T.shifts[sh + 1].t - .005 <= t) ++sh;
        const double p = lerp(P[i / per], P[std::min(i / per + 1, P.size() - 1)], double(i % per) / per);
        double drop = c.limit * (std::fmod(p, 2) < 1 && std::fmod(T.t(0) * 28 + double(i) / kRate * 28, 1) < .6 ? .75 : 0); // limiter skips every other firing group in bursts
        if (!T.shifts.empty()) { // the engine gives way while the dogs change
            const Shift& s = T.shifts[sh]; const double d = t - s.t;
            if (s.to > s.from) drop = std::max(drop, .80 * smooth01((d + .003) / .004) * (1 - smooth01((d - .042) / .022)));
            else drop = std::max(drop, .93 * smooth01((d + .034) / .006) * (1 - smooth01((d - .004) / .008)));
        }
        gate += .02 * ((1 - drop) - gate);
        const double load = ease.lp(clamp01(c.load) * (1 - .97 * c.cut)), up = std::pow(clamp01(load * 1.05), .6), down = (1 - .85 * up) * (1 - .85 * c.cut);
        const double bite = .45 + .55 * up; // part throttle is duller than full
        // Combustion rasp: the hiss of the real overrun recording, let through in one burst per firing (two per unit of
        // phase for the six), no two alike. Pitched by the crank but not a tone.
        const double turn = 2 * p, since = turn - std::floor(turn); const int64_t shot = int64_t(std::floor(turn));
        const double strong = 1 + .42 * std::clamp(hashNoise(shot, seed + 61), -1.5, 1.5), burst = strong * smooth01(since / .06) * std::exp(-3.2 * since);
        const std::array<double, 2> pullY = onTone(a.on.l[i], a.on.r[i]), coastY = offTone(a.off.l[i], a.off.r[i]);
        const double hl = ch[0].air2(ch[0].air(a.off.l[i])), hr = ch[1].air2(ch[1].air(a.off.r[i])); airLevel += .0002 * (.5 * (hl * hl + hr * hr) - airLevel);
        const double air[2] = {hl / std::sqrt(airLevel + 1e-9), hr / std::sqrt(airLevel + 1e-9)}, uneven = 1 + .20 * lerp(std::clamp(hashNoise(shot, seed + 62), -1.5, 1.5), std::clamp(hashNoise(shot + 1, seed + 62), -1.5, 1.5), smooth01(since)); // glides, a step would click
        for (int k = 0; k < 2; ++k) {
            Ch& q = ch[k]; auto at = [&](const Stereo& s) { return double((k ? s.r : s.l)[i]); };
            const double l = pullY[size_t(k)] * uneven + .80 * q.cutB(at(b.on)) + 1.30 * burst * air[k], lo = q.low.lp(l), full = lo + bite * (l - lo);
            const double shut = coastY[size_t(k)] + .25 * q.cutB2(at(b.off)) + .85 * burst * air[k];
            const double y = gate * up * full + overrunLevel * gate * down * shut;
            (k ? o.r : o.l)[i] = float(q.r2.hp(q.r1.hp(y)));
        }
    }
    return o;
}

// Gear changes: real knocks picked up by a contact microphone on a car body while its gearbox was shifted, a real
// gear lever's metal clack slowed to the weight of a dog ring, and a short procedural thump for the push through the tub.
Stereo renderSampledImpacts(const Timeline& T, const std::string& dir, uint64_t seed) {
    static const Stereo body = readWav(dir + "/gearbox.wav"), lever = readWav(dir + "/clack.wav");
    static const Sinc read;
    struct Knock { const Buf* b; double at, len, gain; };
    static std::vector<Knock> knocks, clacks;
    auto add = [](std::vector<Knock>& to, const Buf& b, double from, double len) { // starts where the sound first reaches a fifth of its peak
        const size_t a = size_t(from * kRate), z = std::min(b.size(), size_t((from + len) * kRate)); double pk = 1e-6; size_t on = a;
        for (size_t i = a; i < z; ++i) pk = std::max(pk, std::fabs(double(b[i])));
        while (on < z && std::fabs(b[on]) < .2 * pk) ++on;
        to.push_back({&b, std::max(from, double(on) / kRate - .0005), len, 1 / pk});
    };
    if (knocks.empty()) {
        for (const auto& w : {std::array<double, 2>{.3685, .150}, {2.835, .130}, {5.808, .130}}) add(knocks, body.l, w[0], w[1]);
        for (int k = 0; k < 3; ++k) add(clacks, lever.l, .2 * k + .001, .18);
    }
    Stereo o; o.resize(T.samples()); Rng r(seed ^ 0x6EA2);
    auto put = [&](double t, double len, double pan, auto&& wave) {
        const double start = (t - T.t0) * kRate; const long first = long(std::ceil(start - .001 * kRate));
        for (long i = 0; i < long((len + .001) * kRate); ++i) if (first + i >= 0 && first + i < long(o.l.size())) {
            const double y = wave((first + i - start) / kRate); o.l[size_t(first + i)] += float(y * (1 - pan)); o.r[size_t(first + i)] += float(y * (1 + pan));
        }
    };
    auto blow = [&](const Knock& k, double t, double size, double rate, double pan) {
        const double len = (k.len - .01) / rate; OnePole hp; hp.set(38, kRate); Biquad low; low.peak(120, .8, 7, kRate);
        put(t, len, pan, [&, len](double d) { return low(hp.hp(read(*k.b, (k.at + d * rate) * kRate))) * k.gain * size * smooth01((d + .001) / .001) * std::pow(1 - clamp01(d / len), 1.3); });
    };
    auto thump = [&](double t, double size) { put(t, .22, 0, [&](double d) { return d < 0 ? 0 : size * smooth01(d / .003) * std::exp(-d / .045) * std::sin(kTau * (62 * d + .55 * (1 - std::exp(-d / .02)))); }); };
    for (size_t i = 0; i < T.shifts.size(); ++i) {
        const Shift& s = T.shifts[i]; const double v = 1 + .12 * r.bi();
        if (s.to > s.from) {
            blow(clacks[i % 3], s.t + .001, .95 * v, .80 + .06 * r.bi(), .12); blow(knocks[0], s.t + .003, .70 * v, .80 + .04 * r.bi(), .10); blow(knocks[1 + i % 2], s.t + .014, .42 * v, .72, -.18);
            thump(s.t + .004, .35 * v);
        } else {
            blow(knocks[1 + i % 2], s.t - .040, .40 * v, .95, .15);
            blow(clacks[(i + 1) % 3], s.t + .009, 1.40 * v, .70 + .06 * r.bi(), -.12); blow(knocks[0], s.t + .010, v, .68 + .04 * r.bi(), -.08); blow(knocks[1 + (i + 1) % 2], s.t + .023, .60 * v, .62, .2);
            thump(s.t + .011, .45 * v);
        }
    }
    for (Buf* b : {&o.l, &o.r}) for (float& y : *b) y = float(.9 * std::tanh(y / .9)); // the microphone gives before the master limiter has to
    return o;
}
} // namespace apexsound
