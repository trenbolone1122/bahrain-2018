// Airflow at the roll-hoop camera, tyres, brakes and chassis rumble. 48 kHz, noise based.
#include "sound.h"

namespace apexsound {
// Paddle switch heard through the column: a pull snap and a softer release. The driver's
// right hand shifts up, the left shifts down, and each is placed on its own side.
Stereo renderPaddles(const Timeline& T, uint64_t seed) {
    Stereo o; o.resize(T.samples());
    Rng r(seed ^ 0x9AD);
    const double f[4] = {920, 2450, 4700, 7900}, tau[4] = {.0050, .0028, .0016, .0009}, g[4] = {.35, .75, .60, .35};
    for (const Click& c : T.clicks) {
        const double start = (c.t - T.t0) * kRate, level = (c.press ? .55 : .24) * (1 + .10 * r.bi()), tune = (c.press ? 1 : 1.13) * (1 + .02 * r.bi());
        const size_t first = size_t(std::max(0.0, std::ceil(start)));
        for (size_t i = first; i < std::min(o.l.size(), first + size_t(.03 * kRate)); ++i) {
            const double d = (double(i) - start) / kRate, attack = smooth01(d / .00015);
            double y = .25 * r.gauss() * std::exp(-d / .0004);
            for (int k = 0; k < 4; ++k) y += g[k] * std::exp(-d / tau[k]) * std::sin(kTau * f[k] * tune * d);
            y *= level * attack;
            o.l[i] += float(y * (c.up ? .45 : 1)); o.r[i] += float(y * (c.up ? 1 : .45));
        }
    }
    return o;
}

ChassisOut renderChassis(const Timeline& T, uint64_t seed) {
    ChassisOut o;
    const size_t n = T.samples();
    o.wind.resize(n); o.tyres.resize(n); o.scrub.resize(n); o.brakes.assign(n, 0.f); o.body.assign(n, 0.f);
    const int step = kRate / kCtl;

    Rng rw(seed ^ 0xA1B), rt(seed ^ 0xC3D);
    struct Side {
        OnePole buffet1, buffet2, mid1, mid2, high, hp; Biquad hoop, edge;
        Slow swirl{9, kCtl}, flutter{48, kCtl}; double g = 1, h = 1;
    } side[2];
    OnePole common1, common2;
    Slow gust(1.6, kCtl);

    Biquad cavity[2][2], tread[2], grit[2], scrubA[2], scrubB[2], scrubC[2], disc, discHi, hop, floorMode, tub, panel1, panel2, panel3;
    Slow stick[2] = {{70, kRate}, {70, kRate}}, rubEnv(30, kRate);
    for (int k = 0; k < 2; ++k) {
        cavity[k][0].band(k ? 214 : 219, 14, kRate); // air ring inside the tyre
        cavity[k][1].band(k ? 428 : 437, 12, kRate);
        tread[k].band(760, .45, kRate); grit[k].band(2600, .6, kRate);
        scrubA[k].band(k ? 610 : 670, 2.2, kRate);
        scrubB[k].band(k ? 1090 : 1190, 2.6, kRate);
        scrubC[k].band(k ? 2150 : 2300, 1.4, kRate);
    }
    disc.band(2100, 1.6, kRate); discHi.band(4300, 2.0, kRate);
    hop.band(31, 2.0, kRate); floorMode.band(58, 2.5, kRate); tub.band(96, 3.0, kRate);
    panel1.band(152, 4.0, kRate); panel2.band(247, 5.0, kRate); panel3.band(418, 6.0, kRate); // floor, sidepod and airbox skins

    const double lam[6] = {.9, .31, .11, .045, .018, .0076}, wgt[6] = {.55, .75, 1.0, .95, .80, .55};
    std::vector<LineNoise> fr, re;
    for (int k = 0; k < 2; ++k) for (int m = 0; m < 6; ++m) { fr.emplace_back(seed + 101 * m + 7 * k); re.emplace_back(seed + 101 * m + 7 * k + (m > 2 ? 5000 : 0)); }
    LineNoise patch(seed + 77), b1(seed + 901), b2(seed + 902), b3(seed + 903), b4(seed + 904), b5(seed + 905);
    std::vector<LineNoise> fine; for (int m = 0; m < 9; ++m) fine.emplace_back(seed + 920 + m);
    double wheel = 0, util = 0, spin = 0;
    // Knocks come only from features the picture draws on the road (road.h). Each one is met by the front
    // axle and, a wheelbase later, by the rear.
    const auto& joint = T.road;
    size_t next[2] = {0, 0}; double knock[2] = {0, 0};
    for (int k = 0; k < 2; ++k) while (next[k] < joint.size() && joint[next[k]].s + 3.725 * k < T.c[0].s) ++next[k];
    for (size_t i = 0; i < n; ++i) {
        const size_t ci = i / step;
        const double f = double(i % step) / step;
        const Ctl &a = T.c[ci], &b = T.c[ci + 1];
        const double v = a.v + (b.v - a.v) * f, s = a.s + (b.s - a.s) * f, u = v / 80;

        // --- wind: corner frequencies follow v/L, pressure follows roughly v^2.2 at the microphone ---
        const double yaw = std::clamp(double(a.ay) / 45, -1.0, 1.0); // crossflow loads one side
        if (i % step == 0) {
            const double shared = gust(rw.gauss());
            int k = 0;
            for (auto& q : side) {
                q.buffet1.set(.62 * v + 6, kRate); q.buffet2.set(.62 * v + 6, kRate);
                q.mid1.set(3.4 * v + 20, kRate); q.mid2.set(13 * v + 40, kRate);
                q.high.set(80 * v + 200, kRate); q.hp.set(48, kRate);
                // Shedding from the roll hoop and the camera housing edge: noise bands at 0.2 v / width.
                const double z1 = q.hoop.z1, z2 = q.hoop.z2, y1 = q.edge.z1, y2 = q.edge.z2;
                q.hoop.band(.2 * v / .085 + 20, 1.6, kRate); q.hoop.z1 = z1; q.hoop.z2 = z2;
                q.edge.band(.2 * v / .014 + 20, 2.0, kRate); q.edge.z1 = y1; q.edge.z2 = y2;
                // Exponentials of wander give bursts and lulls, as separated flow has, not a steady hiss.
                const double e = std::tanh(.24 * shared + .30 * q.swirl(rw.gauss())), t = .2 * std::tanh(.5 * q.flutter(rw.gauss())); // bounded, so no gust can outrun the engine
                q.g = std::exp(.8 * e - .05) * (1 + (k ? -.18 : .18) * yaw); q.h = std::exp(e + t - .10) * (1 + (k ? -.18 : .18) * yaw);
                ++k;
            }
            common1.set(.8 * v + 6, kRate); common2.set(.8 * v + 6, kRate);
        }
        const double amp = std::pow(u, 1.8);
        const double low = common2.lp(common1.lp(rw.gauss()));
        for (int k = 0; k < 2; ++k) {
            const double w = rw.gauss();
            auto& q = side[k];
            const double own = q.buffet2.lp(q.buffet1.lp(w));
            const double mid = q.mid2.lp(w) - .55 * q.mid1.lp(w);
            const double hiss = q.high.lp(w) - q.mid2.y;
            const double y = amp * (q.g * 3.0 * (.75 * low + .5 * own) + q.h * (2.0 * mid + 1.2 * q.hoop(w) + .5 * q.edge(w) + .24 * hiss));
            (k ? o.wind.r : o.wind.l)[i] = float(q.hp.hp(y));
        }

        // --- road texture read by distance; rear tyres meet it one wheelbase later ---
        const double gTotal = std::hypot(a.ax, a.ay) / (9.81 * (1.9 + 3.2 * u * u));
        util += (clamp01((gTotal - .48) / .50) - util) * .002;
        spin += (a.spin - spin) * .002;
        const double coarse = 1 + .45 * patch(s / 14); // resurfaced patches and worn sections
        for (int k = 0; k < 2; ++k) {
            double front = 0, rear = 0;
            for (int m = 0; m < 6; ++m) {
                if (v / lam[m] > 19000) continue;
                front += wgt[m] * fr[size_t(6 * k + m)](s / lam[m]);
                rear += wgt[m] * re[size_t(6 * k + m)]((s - 3.725) / lam[m]);
            }
            const double road = (.8 * front + rear) * std::pow(u, 1.2) * coarse;
            const double outer = 1 + (k ? .5 : -.5) * std::clamp(double(a.ay) / 30, -1.0, 1.0); // left turn loads right tyres
            (k ? o.tyres.r : o.tyres.l)[i] = float(tread[k](road) * outer + .5 * grit[k](road) + .55 * cavity[k][0](road) + .3 * cavity[k][1](road));
            // Rubber grips and lets go tens of times a second, so scrub comes in grains.
            const double sn = rt.gauss(), grain = std::max(0.0, .55 + .85 * stick[k](rt.gauss()));
            const double drive = util * util * outer * std::min(1.0, u * 2.6); // cornering load only; no spin or lock-up is claimed
            (k ? o.scrub.r : o.scrub.l)[i] = float((scrubA[k](sn) + .8 * scrubB[k](sn) + .45 * scrubC[k](sn)) * grain * drive);
        }

        // --- carbon brakes: broadband rub, modulated once per wheel turn ---
        wheel += v / (kTau * .335) / kRate; if (wheel > 1) wheel -= 1;
        const double bn = rt.gauss(), rub = a.brake * std::sqrt(clamp01(u)) * std::max(0.0, 1 + .3 * std::sin(kTau * wheel) + .3 * rubEnv(rt.gauss()));
        o.brakes[i] = float(rub * (disc(bn) + .35 * discHi(bn)));

        // --- sprung mass and floor: bumps of 1.3-9 m wavelength ---
        const double bump = .9 * b1(s / 1.3) + .8 * b2(s / 3.1) + .9 * b3(s / 9) + .7 * b4(s / 2.0) + .8 * b5(s / .85);
        // Skins are shaken by the fast part of the road.
        // Many close wavelengths, none favoured: a few of them alone bunch into bursts that sound like loose panels.
        double shake = 0; for (int m = 0; m < 9; ++m) shake += .40 * fine[size_t(m)](s / (.62 * std::pow(.79, m)) + 31.7 * m);
        double hit = 0;
        for (int k = 0; k < 2; ++k) {
            while (next[k] < joint.size() && joint[next[k]].s + 3.725 * k <= s) { const Bump& q = joint[next[k]++]; knock[k] = std::max(knock[k], (k ? 1.0 : .75) * .5 * (q.left + q.right)); }
            hit += knock[k];
            knock[k] *= 1 - 1 / (kRate * (.0012 + .05 / std::max(v, 10.0))); // contact patch rolling over the edge
        }
        const double skin = shake + .5 * hit * (1 + .25 * rt.gauss());
        o.body[i] = float((hop(bump + .7 * hit) + .9 * floorMode(bump + .5 * shake + .7 * hit) + 1.0 * tub(bump + .9 * skin) + .9 * panel1(skin) + .6 * panel2(skin) + .4 * panel3(skin)) * std::pow(u, .5) * (1 + .4 * a.brake));
    }
    return o;
}
} // namespace apexsound
