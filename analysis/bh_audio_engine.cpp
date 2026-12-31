// One car's engine, gearbox and road stems for the Bahrain sound. CPU only.
// Links bh_audio_v6.cpp (engine), bh_audio_sampled.cpp (gear-change knocks) and the shared sound engine (apex/sound), and reads its openly licensed recordings.
// usage: bh_audio_engine ctl.f32 shifts.txt t0 seed assets_dir out.i16 full|far
#include "../apex/sound/sound.h"
#include "bh_audio_v6.h"
#include <cstdio>
#include <cstdlib>
#include <fstream>
using namespace apexsound;

int main(int argc, char** argv) {
    if (argc != 8) { std::fprintf(stderr, "arguments\n"); return 2; }
    std::ifstream f(argv[1], std::ios::binary); std::vector<float> d;
    f.seekg(0, std::ios::end); d.resize(size_t(f.tellg()) / 4); f.seekg(0); f.read(reinterpret_cast<char*>(d.data()), long(d.size() * 4));
    Timeline T; T.t0 = std::atof(argv[3]); const uint64_t seed = std::strtoull(argv[4], nullptr, 10); const bool full = argv[7][1] == 'u';
    { std::ifstream s(argv[2]); Shift q; while (s >> q.t >> q.from >> q.to) T.shifts.push_back(q); }
    const size_t n = d.size() / 7; T.c.resize(n); double load = 0; size_t k = 0;
    for (size_t i = 0; i < n; ++i) {
        const float* r = &d[i * 7]; Ctl c{};
        c.rpm = r[0]; c.v = r[1]; c.thr = r[2]; c.brake = r[3]; c.ax = r[4]; c.gear = int(r[5]); c.s = r[6]; c.drs = 0; c.ay = 0;
        load += (c.thr - load) / (kCtl * (c.thr > load ? .045 : .022)); c.load = float(clamp01(load));
        const double t = T.t(i); while (k + 1 < T.shifts.size() && T.shifts[k + 1].t - .08 <= t) ++k;
        if (!T.shifts.empty()) {
            const Shift& s = T.shifts[k]; const double e = t - s.t;
            if (s.to > s.from) {
                c.cut = float(smooth01((e + .003) / .004) * (1 - smooth01((e - .020) / .014)));
                c.retard = float(.6 * smooth01((e - .022) / .004) * (1 - smooth01((e - .04) / .02)));
            } else {                                                            // gap, then the rev-matching burst
                const double b = smooth01((e + .002) / .010) * (1 - smooth01((e - .040) / .030));
                c.cut = float(smooth01((e + .036) / .006) * (1 - smooth01((e - .002) / .006)));
                if (e > 0) c.rpm *= float(1 + (full ? .012 : .035) * smooth01((e - .012) / .030) * std::exp(-std::max(0., e - .042) / .045)); // revs kick past the target, then settle
                // On board the burst stays below the falling note and weakens with speed: louder, it reads as a run of upshifts.
                const double size = full ? (.18 + .16 * c.v / 90) * (1 + .35 * std::sin(2.4 * double(k) + 1)) : .82 + .08 * std::sin(2.4 * double(k));
                c.load = std::max(c.load, float(size * b)); c.retard = float(.35 * b); c.blip = float((full ? .5 : 1.) * b);
            }
        }
        T.c[i] = c;
    }
    const std::string dir = argv[5];
    const Stereo eng = renderFiredEngine(T, seed, int(seed / 100), full ? 1.6 : 1.1, full ? 1. : 0.), hit = renderSampledImpacts(T, dir, seed);
    PowerOut p; std::vector<const Buf*> ch; Buf hits(T.samples()), mono(T.samples()); ChassisOut c;
    if (full) { p = renderPower(T, seed); c = renderChassis(T, seed); ch = {&eng.l, &eng.r, &p.exhaust, &p.intake, &p.block, &p.turbo, &p.ers, &p.gears, &hit.l, &hit.r, &c.wind.l, &c.wind.r, &c.tyres.l, &c.tyres.r, &c.body}; }
    else {
        for (size_t i = 0; i < mono.size(); ++i) { mono[i] = .5f * (eng.l[i] + eng.r[i]); hits[i] = .5f * (hit.l[i] + hit.r[i]); }
        ch = {&mono, &hits};
    }
    std::vector<int16_t> o(T.samples() * ch.size()); std::ofstream meta(std::string(argv[6]) + ".txt");
    for (size_t j = 0; j < ch.size(); ++j) {
        float m = 1e-9f; for (float v : *ch[j]) m = std::max(m, std::fabs(v));
        meta << m << '\n'; for (size_t i = 0; i < T.samples(); ++i) o[i * ch.size() + j] = int16_t(std::lrint(32767.0 * (*ch[j])[i] / m));
    }
    std::ofstream(argv[6], std::ios::binary).write(reinterpret_cast<const char*>(o.data()), long(o.size() * 2));
    std::printf("samples %zu channels %zu shifts %zu\n", T.samples(), ch.size(), T.shifts.size());
}
