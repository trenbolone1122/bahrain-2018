// How the car itself colours what its machinery radiates. Each source reaches the two microphones
// through hundreds of overlapping resonances of tub, floor, engine cover and airbox plus the first
// reflections off nearby surfaces. The resonances stay put while the engine orders sweep through
// them, so every order swells and fades a little on its own. The swing is held to about +/-3 dB so that
// the engine, not the body, decides which tone is heard. Mode positions are statistical, not measured.
#include "sound.h"

namespace apexsound {
namespace {
// Scales a response to `gain` and squeezes its level against frequency towards a smooth, near-flat curve.
// The correction is minimum phase, so nothing is heard before the sound that causes it.
void flatten(std::vector<double>& h, double gain) {
    const size_t N = 32768, half = N / 2;
    std::vector<std::complex<double>> z(N);
    for (size_t i = 0; i < h.size(); ++i) z[i] = gain * h[i];
    fft(z);
    std::vector<double> lev(half + 1), sum(half + 2, 0.0), want(half + 1);
    for (size_t i = 0; i <= half; ++i) { lev[i] = 10 * std::log10(std::norm(z[i]) + 1e-9); sum[i + 1] = sum[i] + std::norm(z[i]); }
    for (size_t i = 0; i <= half; ++i) {
        const size_t a = size_t(i / 1.19), b = std::min(half, size_t(i * 1.19) + 1); // half an octave wide
        const double local = 10 * std::log10((sum[b + 1] - sum[a]) / double(b + 1 - a) + 1e-9), f = double(i) * kRate / N;
        const double keep = f < 60 ? smooth01(f / 60) : 1;                       // leave the bottom octave alone
        const double target = 3 * std::tanh((.30 * (lev[i] - local) + .45 * local) / 3); // dB, never beyond +/-3
        want[i] = keep * std::clamp(target - lev[i], -30.0, 18.0) * std::log(10.0) / 20;
    }
    std::vector<std::complex<double>> c(N);                                          // log gain -> cepstrum -> causal half
    for (size_t i = 0; i < N; ++i) c[i] = want[i <= half ? i : N - i];
    fft(c);
    for (size_t i = 0; i < N; ++i) c[i] = (i == 0 || i == half ? 1.0 : i < half ? 2.0 : 0.0) * c[i].real() / double(N);
    fft(c);
    for (size_t i = 0; i < N; ++i) z[i] = std::conj(z[i] * std::exp(c[i]));
    fft(z);
    for (size_t i = 0; i < h.size(); ++i) h[i] = z[i].real() / double(N);
}
} // namespace
BodyResponse makeBody(BodyPath path, uint64_t seed) {
    struct Spec { double direct, early, modal, diffuse, f0, f1, rtLow, rtHigh, tilt, earlyMs; int modes; };
    static const Spec specs[3] = {
        {1.25, .55, .62, .22, 70, 8000, .060, .012, .00, 9, 260},   // outside air, from the tail along the engine cover
        {.80, .50, .90, .30, 60, 7500, .080, .014, -.08, 5, 300},    // airbox and engine mounting, right behind the head
        {.45, .40, 1.30, .35, 38, 6000, .200, .022, -.20, 4, 320}};   // bolted structure: gearbox case, tub, floor
    const Spec& s = specs[int(path)];
    Rng r(seed ^ (0x7A11ull + 977 * uint64_t(path)));
    const size_t n = size_t(.30 * kRate);
    BodyResponse b; b.l.assign(n, 0.f); b.r.assign(n, 0.f);
    std::vector<double> l(n, 0.0), q(n, 0.0);
    double el = 0, er = 0;
    for (int m = 0; m < s.modes; ++m) {
        const double x = (m + r.uni()) / s.modes, f = s.f0 * std::pow(s.f1 / s.f0, std::pow(x, .72)); // modes crowd together with frequency
        const double t60 = s.rtLow * std::pow(s.rtHigh / s.rtLow, std::log(f / s.f0) / std::log(s.f1 / s.f0)) * (.6 + .9 * r.uni());
        const double k = 6.9 / t60, common = r.gauss(), g = std::pow(f / 500, s.tilt) * std::sqrt(k * f / 500); // equal energy per octave before tilt
        const double gl = g * (.65 * common + .76 * r.gauss()), gr = g * (.65 * common + .76 * r.gauss());
        const double pl = kTau * r.uni(), pr = pl + .9 * r.bi(), w = kTau * f / kRate, d = std::exp(-k / kRate);
        double e = 1;
        for (size_t i = 0; i < n && e > 1e-5; ++i, e *= d) {
            const double on = std::min(1.0, i / (.0006 * kRate));
            l[i] += on * gl * e * std::sin(w * i + pl); q[i] += on * gr * e * std::sin(w * i + pr);
        }
    }
    for (size_t i = 0; i < n; ++i) { el += l[i] * l[i]; er += q[i] * q[i]; }
    const double me = s.modal / std::sqrt(.5 * (el + er));
    for (size_t i = 0; i < n; ++i) { l[i] *= me; q[i] *= me; }
    // First reflections: ground, cover, halo, wing. Each is dulled a little and lands at its own time per side.
    double sum = 0; std::vector<std::array<double, 3>> taps;
    for (int k = 0; k < 18; ++k) { const double t = .35 + s.earlyMs * std::pow(r.uni(), 1.4), g = std::exp(-t / (.45 * s.earlyMs)) * (r.uni() < .4 ? -1 : 1) * (.5 + r.uni()); taps.push_back({t, g, double(k & 1)}); sum += g * g; }
    for (auto& t : taps) {
        auto& near = t[2] > .5 ? q : l; auto& far = t[2] > .5 ? l : q;
        const double g = s.early * t[1] / std::sqrt(sum); const size_t a = size_t(t[0] * .001 * kRate), c = a + size_t(3 + 14 * r.uni());
        const double shape[4] = {.35, .40, .18, .07};
        for (size_t i = 0; i < 4; ++i) { near[a + i] += g * shape[i]; far[c + i] += .6 * g * shape[i]; }
    }
    // Diffuse remainder.
    OnePole pl, pr; pl.set(3800, kRate); pr.set(3800, kRate); double ed = 0; std::vector<std::array<double, 2>> tail(n);
    for (size_t i = 0; i < n; ++i) { const double e = std::exp(-double(i) / (.011 * kRate)) * std::min(1.0, i / (.001 * kRate)); tail[i] = {e * pl.lp(r.gauss()), e * pr.lp(r.gauss())}; ed += .5 * (tail[i][0] * tail[i][0] + tail[i][1] * tail[i][1]); }
    for (size_t i = 0; i < n; ++i) { l[i] += s.diffuse * tail[i][0] / std::sqrt(ed); q[i] += s.diffuse * tail[i][1] / std::sqrt(ed); }
    l[0] += s.direct; q[2] += s.direct;
    // Unit gain on average across 100 Hz - 5 kHz, counted per octave.
    std::vector<std::complex<double>> z(32768);
    for (size_t i = 0; i < n; ++i) z[i] = {l[i], q[i]};
    fft(z);
    double e = 0, wsum = 0;
    for (size_t i = 68; i < 3413; ++i) { e += .5 * (std::norm(z[i]) + std::norm(z[z.size() - i])) * .5 / double(i); wsum += 1.0 / double(i); }
    const double g = 1 / std::sqrt(e / wsum);
    flatten(l, g); flatten(q, g);
    for (size_t i = 0; i < n; ++i) { const double fade = 1 - smooth01((double(i) - .8 * n) / (.2 * n)); b.l[i] = float(fade * l[i]); b.r[i] = float(fade * q[i]); }
    return b;
}

Stereo through(const Buf& x, const BodyResponse& b) { // overlap-add; both ears in one inverse transform
    const size_t N = 32768, taps = b.l.size(), hop = N - taps, n = x.size();
    std::vector<std::complex<double>> H(N), z(N);
    for (size_t i = 0; i < taps; ++i) H[i] = {b.l[i], b.r[i]};
    fft(H);
    Stereo o; o.resize(n);
    for (size_t at = 0; at < n; at += hop) {
        for (size_t i = 0; i < N; ++i) z[i] = i < hop && at + i < n ? double(x[at + i]) : 0.0;
        fft(z);
        for (size_t i = 0; i < N; ++i) z[i] = std::conj(z[i] * H[i]); // inverse transform through the forward one
        fft(z);
        for (size_t i = 0; i < N && at + i < n; ++i) { o.l[at + i] += float(z[i].real() / N); o.r[at + i] -= float(z[i].imag() / N); }
    }
    return o;
}
} // namespace apexsound
