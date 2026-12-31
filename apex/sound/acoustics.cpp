// Reflections heard at the roll-hoop camera while source and microphone travel together.
// Level reference: the direct sound at 2.3 m has gain 1; every path is scaled by 2.3 / length.
#include "sound.h"

namespace apexsound {
namespace {
constexpr double kSound = 348;     // m/s at 29.5 C
constexpr double kWall = 1.7;       // authored lift: the engine cover shades the direct path, not the walls
constexpr double kNear = 2.3;      // tail pipe to microphone, m

struct Fdn { // eight-line late reverberation, calibrated to a target energy ratio
    Delay d[8]; double len[8], g[8], scale = 1, lfo[8]; OnePole damp[8];
    Fdn(const double (&metres)[8], double rtMid, double rtHighFc, double energy) {
        for (int i = 0; i < 8; ++i) {
            len[i] = metres[i] / kSound * kRate; d[i].init(int(len[i]) + 64);
            g[i] = std::pow(10, -3 * len[i] / (kRate * rtMid)); damp[i].set(rtHighFc, kRate); lfo[i] = i * .7;
        }
        double e = 0, l, r; // impulse calibration, then clear
        for (int i = 0; i < int(kRate * rtMid * 1.5); ++i) { tick(i == 0, l, r); e += .5 * (l * l + r * r); }
        scale = std::sqrt(energy / e);
        for (int i = 0; i < 8; ++i) { d[i].init(int(len[i]) + 64); damp[i].y = 0; }
    }
    void tick(double in, double& l, double& r) {
        double x[8], sum = 0;
        for (int i = 0; i < 8; ++i) {
            lfo[i] += kTau * (.23 + .09 * i) / kRate; if (lfo[i] > kTau) lfo[i] -= kTau;
            x[i] = g[i] * damp[i].lp(d[i].at(len[i] + 5 * std::sin(lfo[i])));
            sum += x[i];
        }
        for (int i = 0; i < 8; ++i) d[i].push(x[i] - .25 * sum + (i & 1 ? -in : in));
        l = scale * (x[0] + x[2] - x[4] - x[6] + .35 * (x[1] - x[3]));
        r = scale * (x[1] + x[3] - x[5] - x[7] + .35 * (x[0] - x[2]));
    }
};
struct Tap { double delay, gain, l, r; bool pier = false; };
Tap makeTap(double along, double side, double up, double keep) {
    double r = std::sqrt(along * along + side * side + up * up), p = clamp01(.5 - .5 * side / r); // +side = left
    return {r / kSound * kRate, keep * kNear / r, std::sqrt(1 - p), std::sqrt(p)};
}
} // namespace

SpaceOut renderSpace(const Timeline& T, const Buf& dry, uint64_t seed) {
    SpaceOut o;
    const size_t n = dry.size();
    o.walls.resize(n); o.overhead.resize(n); o.underpass.resize(n);
    Delay line(16384), wallLine(16384);
    OnePole wallHp, wallLp, tunLp;
    wallHp.set(190, kRate); // barriers are about a metre high, so they pass long wavelengths
    wallLp.set(7500, kRate); tunLp.set(6000, kRate);

    const double street[8] = {11.3, 13.7, 17.9, 20.3, 23.9, 28.1, 31.7, 36.1};
    const double hall[8] = {8.1, 9.9, 11.3, 13.6, 16.0, 18.7, 21.1, 24.0};
    Fdn open(street, .75, 3200, .035);
    // Statistical estimate for a concrete volume with open ends and solid sides: about 1.5 s, late
    // energy near .72 of the direct sound. Same estimate (10 % absorption, open ends) for a room that
    // opens on the right: a closed side bay adds volume, so the sound lasts a little longer but is thinner;
    // a side open to the air drains it. Either way more comes back from the solid left wall.
    double rt = 1.5, late = .72, leanL = 1, leanR = 1;
    for (const Zone& q : T.zones) if (q.kind == Zone::Tunnel && q.openRight > 0) {
        const bool shut = q.farWall > 0, both = q.openLeft > 0; rt = shut ? 1.65 : .9; late = shut ? .58 : .40; leanL = shut ? 1.07 : 1.18; leanR = shut ? .92 : .78;
        if (both) { late *= .88; leanL = 1.02; leanR = .97; } // bays on both sides: more volume again, nearly even
    }
    Fdn tunnel(hall, rt, 4200, late);

    std::vector<std::vector<Tap>> taps(T.zones.size());
    for (size_t z = 0; z < T.zones.size(); ++z) {
        const Zone& q = T.zones[z];
        const double mic = 1.2, src = .45, y0 = .8; // car slightly off centre
        if (q.kind == Zone::Tunnel) {
            for (int m = -2; m <= 2; ++m) for (int k = 0; k <= 2; ++k) for (int floor = 0; floor < 2; ++floor) {
                if (!m && !k) continue; // direct path is already in the dry signal
                double side = m % 2 ? m * q.width - 2 * y0 : m * q.width;
                double up = k ? 2 * k * q.height + (floor ? src - mic : -src - mic) : src - mic;
                if (!k && floor) continue;
                double keep = std::pow(.86, std::abs(m) + 2 * k - 1);
                bool pier = false;
                if (q.openRight > 0 && m) { // the right wall exists only as columns
                    if (std::abs(m) > 1) continue;
                    if (m < 0) { keep *= std::sqrt(q.pierWidth / q.pierGap); pier = true; }
                    else if (q.openLeft > 0) { keep *= std::sqrt(q.pierWidthLeft / q.pierGap); pier = true; }
                }
                Tap p = makeTap(kNear, side, up, keep); p.pier = pier;
                taps[z].push_back(p);
            }
            if (q.openLeft > 0 && q.farWall > 0) for (int k = 0; k <= 1; ++k) // the same on the left
                taps[z].push_back(makeTap(kNear, q.width + 2 * q.openLeft - 2 * y0, k ? 2 * q.height - src - mic : src - mic, std::pow(.86, 1 + k) * (1 - q.pierWidthLeft / q.pierGap)));
            if (q.openRight > 0 && q.farWall > 0) for (int k = 0; k <= 1; ++k) // far wall of the second bay, seen between the columns
                taps[z].push_back(makeTap(kNear, -(q.width + 2 * q.openRight + 2 * y0), k ? 2 * q.height - src - mic : src - mic, std::pow(.86, 1 + k) * (1 - q.pierWidth / q.pierGap)));
        } else for (int k = 1; k <= 3; ++k)
            taps[z].push_back(makeTap(kNear, .15 * k, 2 * k * q.height - src - mic, std::pow(.84, 2 * k - 1) * (q.kind == Zone::Truss ? .30 : 1)));
    }

    const int step = kRate / kCtl;
    std::vector<double> occ(T.zones.size(), 0);
    double send = 0, hear = 0, dL = 5, dR = 5, gL = 0, gR = 0, canyon = 0;
    for (size_t i = 0; i < n; ++i) {
        const Ctl& c = T.c[i / step];
        if (i % step == 0) {
            const double s = c.s;
            send = hear = 0;
            for (size_t z = 0; z < T.zones.size(); ++z) {
                const Zone& q = T.zones[z];
                const double x = s - q.s, half = q.length / 2, outside = std::fabs(x) - half;
                occ[z] = smooth01((1.5 - outside) / 3);
                if (q.kind == Zone::Truss) occ[z] *= .65 + .35 * std::sin(kTau * s / 5); // panel points
                if (q.kind == Zone::Tunnel && std::fabs(x) < 400) {
                    const double r = std::sqrt(q.width * q.height / kPi), d = std::max(0.0, outside);
                    send = std::max(send, std::sqrt(outside < 0 ? .5 + .5 * smooth01(-outside / 5) : .5 * (1 - d / std::hypot(d, r))));
                    hear = std::max(hear, outside < 0 ? 1.0 : 1 / (1 + d / 6));
                } else if (q.kind == Zone::Deck) { send = std::max(send, .22 * occ[z] * std::min(1.0, 6 / q.height)); /* a high deck sends back less */ hear = std::max(hear, .5 * occ[z]); }
            }
            // Barrier distance and openness vary along the street; authored, not surveyed.
            dL = 5.6 + 2.6 * lineNoise(s / 47, seed + 11); dR = 5.6 + 2.6 * lineNoise(s / 53, seed + 12);
            const double post = 1 + .16 * std::sin(kTau * s / 4); // fence posts every 4 m
            gL = post * (.55 + .45 * smooth01(.5 + 1.2 * lineNoise(s / 31, seed + 13)));
            gR = post * (.55 + .45 * smooth01(.5 + 1.2 * lineNoise(s / 29, seed + 14)));
            canyon = .55 + .45 * lineNoise(s / 140, seed + 15);
        }
        line.push(dry[i]);
        wallLine.push(wallLp.lp(wallHp.hp(dry[i])));

        const double inTunnel = hear * hear * send;
        const double wl = std::hypot(2 * dL, kNear), wr = std::hypot(2 * dR, kNear), wb = std::hypot(2 * (dL + dR), kNear);
        const double a = .85 * gL * kNear / wl * wallLine.at(wl / kSound * kRate);
        const double b = .85 * gR * kNear / wr * wallLine.at(wr / kSound * kRate);
        const double t = .7 * gL * gR * kNear / wb * wallLine.at(wb / kSound * kRate);
        // Barriers face each other across the street: the slap repeats, alternating sides.
        const double t2 = .5 * gL * gR * kNear / (2 * wb) * wallLine.at(2 * wb / kSound * kRate);
        double sl, sr;
        open.tick(dry[i], sl, sr);
        const double keep = 1 - .8 * clamp01(inTunnel);
        o.walls.l[i] = float(keep * (kWall * (a + .25 * b + .8 * t + .5 * t2) + canyon * sl));
        o.walls.r[i] = float(keep * (kWall * (b + .25 * a + .5 * t + .8 * t2) + canyon * sr));

        double ol = 0, or_ = 0, tl = 0, tr = 0;
        for (size_t z = 0; z < taps.size(); ++z) {
            if (occ[z] <= 0) continue;
            double l = 0, r = 0;
            const Zone& q = T.zones[z];
            double beat = 1;
            if (q.pierGap > 0) { // each pair of columns as it goes by; none beyond the last
                const double u = c.s - q.s + q.length / 2 - q.pierFirst, last = std::floor((q.length - q.pierFirst) / q.pierGap);
                const double d = u - q.pierGap * std::clamp(std::round(u / q.pierGap), 0.0, last);
                beat = std::pow(.5 + .5 * std::cos(kTau * std::min(std::fabs(d) / q.pierGap, .5)), 3) * 2.2;
            }
            for (const Tap& p : taps[z]) { double x = p.gain * line.at(p.delay) * (p.pier ? beat : 1); l += p.l * x; r += p.r * x; }
            const bool hallZone = T.zones[z].kind == Zone::Tunnel;
            (hallZone ? tl : ol) += occ[z] * l; (hallZone ? tr : or_) += occ[z] * r;
        }
        double fl, fr;
        tunnel.tick(send * tunLp.lp(dry[i]), fl, fr);
        o.overhead.l[i] = float(ol); o.overhead.r[i] = float(or_);
        o.underpass.l[i] = float(tl + leanL * hear * fl); o.underpass.r[i] = float(tr + leanR * hear * fr);
    }
    return o;
}
} // namespace apexsound
