// The Bahrain cars' engine, one firing at a time. CPU only. No recording is read here and nothing repeats.
// 90-degree V6 on three crank pins: exhaust valves open 90 and 150 degrees apart in turn, one bank of three each.
// Each firing gets its own strength, timing, steepness and noise. The pulses run through turbine, tailpipe and
// open end; turbulence on the way shakes the short waves out of step, so low tones stay clear and high ones turn to noise.
// Car differences, pulse shapes and noise levels are authored values. They describe no team's real engine.
#include "../apex/sound/sound.h"
#include "bh_audio_v6.h"

namespace apexsound {
namespace {
constexpr double kOpen[6] = {0, 90, 240, 330, 480, 570};
struct Voice { int car; double lead, pipe, back, bright, hiss, uneven; }; // degrees bank two arrives early, tailpipe echo s, its strength, share of the edge kept above 1.6 kHz, flow noise, spread between cylinders
constexpr Voice kVoices[] = {
    {44, 11, .0031, .24, .32, 1.00, .09}, {31,  7, .0026, .20, .40, 1.15, .12}, {27, 14, .0037, .28, .27, .95, .08},
    {14, -2, .0029, .22, .31, 1.25, .15}, {10,  4, .0034, .26, .36, 1.05, .11}, {20,  9, .0024, .18, .42, 1.10, .13}};
double pulse(double x) { return x <= 0 || x > 14 ? 0 : x * x * std::exp(2 * (1 - x)); } // fast rise, slower fall, peak 1 at x = 1
struct Cyl { double phase = 0, at = 0, amp = 0, load = 0, rise = 1, late = 0, grit = 0, drift = 0, own = 1; LineNoise a, b; };
struct Wander { OnePole p, q; double g; Wander(double fc) { p.set(fc, kFast); q.set(fc, kFast); g = std::sqrt(kFast / (fc * kPi * .5) ); } double operator()(double w) { return g * q.lp(p.lp(w)); } };
} // namespace

Stereo renderFiredEngine(const Timeline& T, uint64_t seed, int car, double shut, double near) {
    const Voice* v = kVoices; for (const Voice& q : kVoices) if (q.car == car) v = &q;
    Stereo o; o.resize(T.samples());
    Rng r(seed ^ 0x90150), nz(seed ^ 0x7B1); Cyl cyl[6];
    for (int i = 0; i < 6; ++i) { Cyl& c = cyl[i]; c.phase = std::fmod(720 - kOpen[i], 720.); c.own = 1 + v->uneven * std::clamp(r.gauss(), -1.6, 1.6) + (i & 1 ? -.04 : .04); c.a = LineNoise(seed + 71 * i); c.b = LineNoise(seed + 71 * i + 9); }
    // On the car the microphone hears each cylinder by its own way through pipes and bodywork: unequal in strength, colour
    // and arrival. That fills in every half order, as the replay shows, where the far sound keeps to multiples of 1.5.
    Rng own(seed ^ 0x3C6E); double way[2][6], share[2][6];
    for (int k = 0; k < 2; ++k) for (int i = 0; i < 6; ++i) { way[k][i] = 60 + 760 * own.uni(); share[k][i] = (i & 1) == k ? .75 + .55 * own.uni() : .30 + .45 * own.uni(); if (own.uni() < .5) share[k][i] *= -1; }
    struct Side { OnePole tub, tub2, skin, skinTop; Delay path{1024}, pipe{4096}; OnePole blur, back, open, dc, env, dark, dark2; Biquad top, body; Wander slow{55}, mid{420}, fast{2600}; Band jet{500, 7000, kFast}, low{120, 900, kFast}; Decimator out; };
    Side side[2];
    for (int k = 0; k < 2; ++k) {
        Side& s = side[k]; s.blur.set(5200, kFast); s.back.set(1500, kFast); s.open.set(950, kFast); s.dc.set(45, kFast); s.env.set(2600, kFast); s.dark.set(1600, kFast); s.dark2.set(2600, kFast);
        s.tub.set(260, kFast); s.tub2.set(420, kFast); s.skin.set(420, kFast); s.skinTop.set(5200, kFast); s.top.low(11500, .6, kFast); s.body.peak(640 + 60 * k, .7, 2, kFast);
    }
    Delay early[2] = {Delay(256), Delay(256)};
    Slow surge(3.5, kCtl), uneasy(19, kCtl), rough(48, kCtl); double s1 = 0, s2 = 0, s3 = 0, shaft = 1150, whistle = 0; size_t sh = 0;
    Band rush(1700, 6200, kFast); Slow whirr(90, kFast); Biquad blades; blades.band(3000, 2, kFast);
    const int step = kFast / kCtl; const size_t total = T.samples() * kOver, lag = Decimator::delayFast(), last = T.c.size() - 2;
    double knock = 0, crank = 0;
    for (size_t n = 0; n < total + lag; ++n) {
        const size_t ci = std::min(n / step, last); const double cf = std::min(1., double(n % step) / step + (n / step > ci));
        const Ctl &a = T.c[ci], &b = T.c[ci + 1];
        if (n % step == 0) {
            s1 = surge(r.gauss()); s2 = uneasy(r.gauss()); s3 = rough(r.gauss()); const double t = T.t(ci);
            while (sh + 1 < T.shifts.size() && T.shifts[sh + 1].t <= t) ++sh;
            knock = 0; if (!T.shifts.empty() && t >= T.shifts[sh].t) { const double d = t - T.shifts[sh].t; knock = .010 * std::exp(-d / .08) * std::sin(kTau * 14 * d); } // driveline rocks after a change
            crank = 1 + .0014 * s1 + .0030 * s2 + .0035 * s3 + knock;                                                       // a real crank is not steady
        }
        const double rpm = lerp(a.rpm, b.rpm, cf) * crank, deg = rpm * 6 / kFast, usPerDeg = 1e6 / (rpm * 6);
        const double cut = lerp(a.cut, b.cut, cf), load = clamp01(lerp(a.load, b.load, cf) * (1 + .05 * s1 + .05 * s2)), retard = a.retard;
        double gas[2] = {0, 0}, close[2] = {0, 0};
        for (int i = 0; i < 6; ++i) {
            Cyl& c = cyl[i]; c.phase += deg; c.at += deg;
            if (c.phase >= 720) {                                                                              // the valve opens: this firing is settled here
                c.phase -= 720; const double fire = load * (1 - cut), w = c.load = smooth01((fire - .03) / .35);
                c.drift = .7 * c.drift + lerp(.08, .045, w) * r.gauss();
                double amp = lerp(.30 * shut, .46 + .54 * fire, w); if (cut > .3) amp *= .45;
                double odd = 1; if (w < .3) { const double u = r.uni(); odd = u < .10 ? .5 : u > .95 ? 1.45 : 1; }
                c.amp = std::clamp(amp * odd * c.own * (1 + .07 * s3 + .04 * s2 + c.drift + lerp(.18, .11, w) * r.gauss()), .02, 1.8);
                // Half of the pulse length follows the crank, half the speed of sound: the tone moves with revs, but not like a sped-up tape.
                c.rise = (lerp(16, 6.0, w) * usPerDeg + lerp(200, 90, w)) * (1 + lerp(.16, .08, w) * r.gauss()) / usPerDeg; // degrees
                c.late = std::clamp(9 + lerp(3.6, 1.7, w) * r.gauss() + 9 * retard * r.uni(), 0., 24.); c.grit = lerp(.55, .40, w) * (.6 + .8 * r.uni());
            }
            const double p = c.phase - c.late;
            if (p > 0 && p < 260) {
                double y = pulse(p / c.rise) - .24 * pulse((p - 2.4 * c.rise) / (1.7 * c.rise));
                if (p > 25 && p < 215) { const double s = std::sin(kPi * (p - 25) / 190); y += .11 * s * s; }
                gas[i & 1] += c.amp * y * (1 + c.grit * (c.a(c.at / 9.) + .8 * c.b(c.at / 3.7)));
            }
            if (near > 0) for (int k = 0; k < 2; ++k) { const double q = p - way[k][i] / usPerDeg; if (q > 0 && q < 200) close[k] += share[k][i] * c.amp * (pulse(q / (.8 * c.rise)) - .30 * pulse((q - 2 * c.rise) / (1.5 * c.rise))); }
        }
        // The two banks reach the turbine by pipes of unequal length.
        early[0].push(gas[0]); early[1].push(gas[1]); const double leadN = std::fabs(v->lead) * usPerDeg * 1e-6 * kFast;
        const double one = early[0].at(v->lead > 0 ? leadN : 0), two = early[1].at(v->lead < 0 ? leadN : 0);
        // Turbo: air torn by the wheel, with a whistle that never settles inside it.
        const double want = 1000 + 620 * std::pow(load, .8); shaft += (want - shaft) / (kFast * (want > shaft ? .30 : .80));
        const double w0 = nz.gauss(), w1 = nz.gauss(); whistle += shaft * (1.62 + .012 * whirr(w0)) / kFast; whistle -= std::floor(whistle);
        if (n % 64 == 0) { const double z1 = blades.z1, z2 = blades.z2; blades.band(shaft * 1.62, 3.0, kFast); blades.z1 = z1; blades.z2 = z2; }
        const double turbo = (.25 + .75 * load) * (.028 * std::sin(kTau * whistle) + .035 * rush(w1) + .60 * blades(w0) * .35);
        for (int k = 0; k < 2; ++k) {
            Side& s = side[k]; const double in = k ? .86 * one + 1.0 * two : 1.0 * one + .86 * two;
            const double u0 = nz.gauss(), u1 = nz.gauss(); double direct = 0;
            s.path.push(in); const double shake = (5.5 * s.slow(u0) + 7.5 * s.mid(u1) + 5.5 * s.fast(u0)) * lerp(1.5, 1, load);   // microseconds
            const double y0 = s.path.at(std::clamp((95 + shake) * 1e-6 * kFast, 1., 60.));
            if (near > 0) { const double q = s.skinTop.lp(s.skin.hp(close[k])); direct = near * (1.15 * q + 1.5 * s.tub2.lp(s.tub.lp(std::fabs(share[k][0]) * (one + two)))); }
            const double thr = .35 * y0 + .65 * s.blur.lp(y0); const double mouth = thr - v->back * s.back.lp(s.pipe.at(v->pipe * (1 + .04 * k) * kFast)); s.pipe.push(mouth);
            const double e = s.env.lp(std::max(0., mouth));                                                    // the jet roars while the pulse leaves
            double y = .80 * s.open.hp(mouth) + .30 * mouth + v->hiss * (.30 * std::pow(e, 1.4) + .035 * load) * s.jet(u1) * (1 + .5 * near) + (.34 * e + .03) * s.low(u0);
            y -= s.dc.lp(y); y = s.top(s.body(y)); { const double d = s.dark2.lp(s.dark.lp(y)); y = 1.25 * d + v->bright * (y - d); } if (near > 0) y = (1 - .62 * near) * y + direct * (1 + .10 * s2 + .06 * s1); y = std::tanh(1.1 * y + .12) - .119427; s.out.push(y + turbo);
            if (n >= lag && (n - lag) % kOver == 0) (k ? o.r : o.l)[(n - lag) / kOver] = float(s.out.out());
        }
    }
    return o;
}
} // namespace apexsound
