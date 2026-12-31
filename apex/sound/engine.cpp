// 1.6 l 90-degree V6, three crank pins, single turbo, crank-geared and turbo-shaft motors. 192 kHz.
//
// Combustion is drawn in crank degrees, one cycle at a time. A pulse that is N degrees long is
// always N degrees long, so the whole spectrum of the engine moves with rpm and the ear can follow
// a gear change. Nothing downstream may own the pitch: no waveguide pipes and no sharp fixed modes.
// Every cycle of every cylinder is drawn afresh, from one of two families:
//   on load  - steep blowdown, rich, regular, about 5 % cycle-to-cycle variation
//   overrun  - rounded, dark, uneven, with weak cycles and the odd late burn
// The blend is chosen per cycle at exhaust-valve opening, so load changes tone and regularity too.
//
// Pulse shapes, path difference between banks, blade, pole and tooth counts are authored values.
#include "sound.h"

namespace apexsound {
namespace {
constexpr double kFire[6] = {0, 90, 240, 330, 480, 570}; // exhaust-opening angles: 90/150 firing
constexpr int kBank[6] = {0, 1, 0, 1, 0, 1};
// One bank's gas travels about 15 cm further to the turbine. At 9,000-12,000 rpm that evens the
// 90/150 arrivals towards 105/135, which leaves order 3 (one beat per firing) as the main tone.
constexpr double kBankLag = .00025;

struct Pulse { // unit peak at x = 1: fast pressure rise, exponential decay
    std::vector<float> v;
    Pulse() : v(4098) { for (int i = 0; i < 4098; ++i) { double x = i / 4096.0 * 12; v[i] = float(x * x * std::exp(2 * (1 - x))); } }
    double operator()(double x) const {
        if (x <= 0 || x >= 12) return 0;
        double p = x * (4096.0 / 12); int i = int(p);
        return v[i] + (p - i) * (v[i + 1] - v[i]);
    }
};
struct Cylinder {
    double phase = 0, bias = 1, trim = 0, drift = 0;                 // state
    double amp = 0, load = 0, rise = 14, late = 6, grain = 0, burn = 0; // this cycle
    double weak = 1, at = 0;
    LineNoise coarse, fine;
};
struct Modes { // broad, overlapping structure response
    std::vector<Biquad> q; std::vector<double> g;
    Modes(std::initializer_list<std::array<double, 3>> m, double fs) {
        for (auto& a : m) { Biquad b; b.band(a[0], a[1], fs); q.push_back(b); g.push_back(a[2]); }
    }
    double operator()(double x) { double y = 0; for (size_t i = 0; i < q.size(); ++i) y += g[i] * q[i](x); return y; }
};
struct Tone { // phase-accumulated tone that fades out before the delivery band edge
    double p = 0;
    double operator()(double f) {
        p += f / kFast; if (p >= 1) p -= std::floor(p);
        double g = f < 17000 ? 1 : f > 20000 ? 0 : (20000 - f) / 3000;
        return g > 0 ? g * std::sin(kTau * p) : 0;
    }
};
} // namespace

// The crank motor answers the pedal along with the engine; the share against pedal is authored.
double deployShare(const Ctl& c) { return c.v > 20 && c.v < 86.5 ? smooth01((c.thr - .40) / .50) : 0; }

PowerOut renderPower(const Timeline& T, uint64_t seed, bool clean) {
    static const Pulse pulse;
    PowerOut out;
    const size_t n48 = T.samples();
    for (Buf* b : {&out.exhaust, &out.intake, &out.block, &out.turbo, &out.ers, &out.gears}) b->assign(n48, 0.f);
    const double live = clean ? 0 : 1; // scales every random term

    Rng rng(seed ^ 0xE46), nz(seed ^ 0x51F);
    Cylinder cyl[6];
    const double strength[6] = {1.20, .80, 1.10, .76, 1.05, .88}; // uneven cylinders and banks: orders 0.5, 1 and 1.5
    const double camSpread[6] = {1.5, -2.0, .6, 2.4, -1.2, -1.6}; // crank degrees
    for (int i = 0; i < 6; ++i) {
        Cylinder& c = cyl[i];
        c.bias = strength[i] * (1 + live * .03 * rng.bi()); c.trim = camSpread[i];
        c.phase = std::fmod(720 - kFire[i], 720.0);
        c.coarse = LineNoise(seed + 311 * i); c.fine = LineNoise(seed + 311 * i + 97);
    }
    const int lagN = int(kBankLag * kFast);
    Delay lagE(256), lagI(256), lagB(256), pipe(2048);
    OnePole turbine, openEnd, jetEnv, exhaustDc, airLp, airDc, blockDc, chop, bright;
    turbine.set(2800, kFast); openEnd.set(1600, kFast); jetEnv.set(3000, kFast); exhaustDc.set(28, kFast);
    airLp.set(3800, kFast); airDc.set(60, kFast); blockDc.set(35, kFast); chop.set(1500, kFast); bright.set(700, kFast);
    Biquad topCut, ductA, ductB, rush;
    topCut.low(8500, .6, kFast); ductA.peak(420, .6, 2.5, kFast); ductB.peak(1700, .6, 2, kFast);
    Modes block({{140, 1.2, .8}, {260, 1.3, .8}, {480, 1.3, .8}, {900, 1.3, .7}, {1700, 1.3, .55}, {3200, 1.2, .35}}, kFast);
    Band jet(350, 3200, kFast), gulp(200, 2400, kFast), spool(1800, 5200, kFast), coilHiss(1800, 4200, kFast);
    Slow whineShake(140, kFast), shaftShake(35, kFast), meshShake(60, kFast), whineAm(45, kFast);

    Tone turboTone[6], motorTone[3], meshTone[4], shaftTone;
    const double turboOrder[6] = {1, 2, 3, 4, 5, 9}, turboGain[6] = {.60, .34, .24, .34, .20, .06};
    const double motorOrder[3] = {12.8, 19.2, 38.4}, motorGain[3] = {.45, 1.0, .22};
    const double teeth[9] = {0, 0, 0, 18, 20, 23, 25, 27, 29};
    Decimator dE, dI, dB, dT, dM, dG;

    double push1 = 0, push2 = 0, hook = 0, limiter = 0;
    int turn = 0;
    Slow surge(4, kCtl), bumpy(23, kCtl), hookUp(8, kCtl);
    double shaft = 70000, wander = 0, meshRatio = teeth[3], deployed = T.deployed, motor = 0, harvest = 0, heat = 0;
    const int step = kFast / kCtl;
    const size_t total = n48 * kOver, lag = Decimator::delayFast(), last = T.c.size() - 1;

    for (size_t n = 0; n < total + lag; ++n) {
        const size_t ci = std::min(n / step, last - 1);
        const double cf = std::min(1.0, double(n % step) / step + (n / step > ci ? 1 : 0));
        const Ctl &a = T.c[ci], &b = T.c[ci + 1];
        const double load = clamp01((a.load + (b.load - a.load) * cf) * (1 + live * (.05 * push1 + .06 * push2)));
        const double cut = a.cut + (b.cut - a.cut) * cf, retard = a.retard + (b.retard - a.retard) * cf;
        const double noise = clean ? 0 : nz.gauss(), noise2 = clean ? 0 : nz.gauss();
        if (n % step == 0 && !clean) { wander += (.0016 * rng.gauss() - wander * .02); push1 = surge(rng.gauss()); push2 = bumpy(rng.gauss()); hook = hookUp(rng.gauss()); }
        // Only the slight unevenness of a running crank. No wheelspin is suggested: the data does not show any.
        const double rpm = (a.rpm + (b.rpm - a.rpm) * cf) * (1 + .20 * wander + live * .0006 * hook), hz = rpm / 60;
        if (a.limit > .5) limiter += 28 * (1 + .12 * push2) / kFast; else limiter = 0;
        const double degPer = rpm * 6 / kFast;
        heat += (load > .6 ? 1 - heat : -heat) / (kFast * (load > .6 ? .15 : .40));

        // --- cylinders ---
        double gas[2] = {0, 0}, air[2] = {0, 0}, push[2] = {0, 0}, knock[2] = {0, 0};
        for (int i = 0; i < 6; ++i) {
            Cylinder& c = cyl[i]; const int k = kBank[i];
            c.phase += degPer; c.at += degPer;
            if (c.phase >= 720) { // exhaust valve cracks: this cycle's character is fixed here
                c.phase -= 720; ++turn;
                // The limiter leaves out every other cylinder in bursts, about 28 a second: a flutter, not a crackle.
                const bool dropped = a.limit > .5 && limiter - std::floor(limiter) < .5 && (turn & 1);
                const double fire = load * (1 - cut) * (dropped ? .12 : 1), w = smooth01((fire - .04) / .30);
                c.load = w;
                c.drift = .80 * c.drift + live * lerp(.055, .022, w) * rng.gauss(); // residual gas makes good and bad runs
                double amp = lerp(.36, .44 + .60 * fire, w);
                if (cut > .3 || dropped) amp *= .40;                                               // no fuel: pumping only
                amp *= std::min(1.0, 10500 / std::max(rpm, 1.0) * .35 + .65);            // fuel-flow cap above 10,500 rpm
                double odd = 1, sharp = 1;
                if (!clean && w < .3) {
                    const double u = rng.uni();
                    if (u < .11) odd = .40;                                              // weak cycle
                    else if (u < .11 + .05 * heat && rpm > 6500 && !dropped) { odd = 1.7 + .9 * rng.uni(); sharp = .45; } // late burn in the hot pipe
                }
                if (!clean && retard > .2 && rng.uni() < .30 * retard) { odd = 1.35; sharp = .8; }
                c.amp = std::clamp(amp * odd * c.bias * (1 + c.drift + live * lerp(.13, .05, w) * rng.gauss()), .02, 1.7);
                c.rise = lerp(34, 14, w) * sharp * (1 + live * lerp(.14, .06, w) * rng.gauss());
                c.grain = live * lerp(.42, .34, w) * (.7 + .6 * rng.uni());
                c.late = 6 + std::clamp(c.trim + live * lerp(2.4, .7, w) * rng.gauss(), -6.0, 9.0) + 8 * retard * (clean ? 1 : rng.uni());
                c.burn = lerp(.30, .35 + .65 * fire, w) * (cut > .3 ? .35 : 1) * (1 + c.drift);
            }
            const double ph = c.phase - c.late;
            if (ph > 0 && ph < 300) {
                double p = pulse(ph / c.rise);
                if (c.load < 1) p = lerp(.80 * p + .20 * pulse(ph / 15), p, c.load); // overrun keeps a little edge
                p -= .20 * pulse((ph - 2.2 * c.rise) / (1.6 * c.rise));              // rarefaction behind the front
                if (ph > 20 && ph < 220) { const double s = std::sin(kPi * (ph - 20) / 200); p += .13 * s * s; } // piston pushes the rest out
                // Combustion and valve-gap turbulence. Read by crank angle, so its colour moves with rpm as well.
                const double t = c.coarse(c.at / 11) + .8 * c.fine(c.at / 4.3);
                gas[k] += c.amp * p * (1 + 1.5 * c.grain * t);
            }
            const double ip = c.phase - 235; // induction follows the exhaust stroke; a late, fast closing leaves an edge
            if (ip > 0 && ip < 235) { const double s = std::sin(kPi * std::pow(ip / 235, 1.5)); air[k] += s * s * lerp(.40, 1, c.load) * (1 + .6 * c.drift) * c.bias; }
            const double bp = c.phase - 580; // next firing stroke: torque on the block, then into the tub
            if (bp > 0 && bp < 130) {
                const double x = bp / 130, s = std::sin(kPi * std::pow(x, .62)); push[k] += s * s * c.burn * c.bias;
                if (bp < 34) { const double e = std::sin(kPi * bp / 34); knock[k] += e * e * c.burn * (1 + .8 * live * c.fine(c.at / 4.3)); }
            }
        }
        lagE.push(gas[1]); lagI.push(air[1]); lagB.push(push[1] + .55 * knock[1]);

        // --- exhaust: turbine blur, one weak open-end echo, noise carried by each pulse ---
        const double through = gas[0] + lagE.at(lagN), flow = .45 * turbine.lp(through) + .55 * through;
        pipe.push(flow);
        const double mouth = flow - .16 * openEnd.lp(pipe.at(.0033 * kFast));
        const double env = jetEnv.lp(std::max(0.0, mouth));
        double exhaust = mouth + .35 * bright.hp(mouth) + .34 * env * jet(noise2);
        exhaust -= exhaustDc.lp(exhaust);
        exhaust = topCut((std::tanh(.55 * exhaust + .15) - .14888503362331795) / .55); // slight crest rounding at the microphone

        // --- induction above the driver's head, and structure ---
        const double inflow = airLp.lp(air[0] + lagI.at(lagN)), ac = inflow - airDc.lp(inflow);
        const double intake = ductB(ductA(1.6 * ac + .40 * std::max(0.0, inflow) * gulp(noise2)));
        const double shove = push[0] + .55 * knock[0] + lagB.at(lagN), sac = shove - blockDc.lp(shove);
        const double body = .8 * sac + block(sac * (1 + .10 * noise));

        // --- turbo shaft ---
        const double want = 58000 + 50000 * std::pow(load, .8) * std::min(1.08, rpm / 11200);
        shaft += (want - shaft) / (kFast * (want > shaft ? .32 : .85));
        const double shake = shaftShake(noise), am = whineAm(noise2);
        const double rev = shaft / 60 * (1 + .25 * wander + .0035 * shake), duty = .25 + .75 * load;
        double tb = 0;
        for (int i = 0; i < 6; ++i) tb += turboGain[i] * turboTone[i](rev * turboOrder[i]);
        const double beat = std::max(0.0, 1 + .8 * (chop.lp(through) - .4) + .30 * am);
        if (n % 64 == 0) { const double z1 = rush.z1, z2 = rush.z2; rush.band(std::min(6000.0, rev * 3), 2.5, kFast); rush.z1 = z1; rush.z2 = z2; }
        // Air torn by the wheel: a noise band that climbs with shaft speed, with the whistle inside it.
        const double turbo = tb * (.45 + .55 * duty) * beat + (.05 + .16 * duty * duty) * spool(noise) * beat + 3.5 * (.35 + .65 * duty) * rush(noise2);

        // --- crank motor: 120 kW each way, 4 MJ of deployment per lap ---
        const double drive = deployed < 4.0 ? deployShare(a) : 0;
        motor += (drive - motor) / (kFast * .06);
        harvest += ((a.brake > .1 ? 1 : 0) - harvest) / (kFast * .05);
        deployed += .12 * drive / kFast;
        double mt = 0;
        for (int i = 0; i < 3; ++i) mt += motorGain[i] * motorTone[i](hz * motorOrder[i] * (1 + .0040 * whineShake(noise)));
        mt = .55 * mt * (1 + .45 * am) + .22 * coilHiss(noise2) * (1 + .4 * am);
        const double ers = mt * (.14 + .86 * motor + .75 * harvest) * (1 - .7 * cut); // torque is off while the dogs change

        // --- transmission ---
        meshRatio += (teeth[std::clamp(a.gear, 3, 8)] - meshRatio) / (kFast * .004);
        const double torque = .16 + .84 * std::max(load * (1 - cut), .7 * harvest);
        const double rattle = 1 + .30 * shaftTone(hz) + .35 * meshShake(noise2); // shaft run-out and tooth error
        double mesh = meshTone[0](hz * meshRatio) + .25 * meshTone[1](hz * meshRatio * 2);
        mesh += .8 * meshTone[2](a.v / (kTau * .335) * 43) + .25 * meshTone[3](a.v / (kTau * .335) * 86);

        dE.push(exhaust); dI.push(intake); dB.push(body); dT.push(turbo); dM.push(ers); dG.push(.5 * mesh * torque * rattle);
        if (n >= lag && (n - lag) % kOver == 0) {
            const size_t o = (n - lag) / kOver;
            if (o < n48) {
                out.exhaust[o] = float(dE.out()); out.intake[o] = float(dI.out()); out.block[o] = float(dB.out());
                out.turbo[o] = float(dT.out()); out.ers[o] = float(dM.out()); out.gears[o] = float(dG.out());
            }
        }
    }
    return out;
}

// Gear changes as blows on a bolted structure. A downshift is dogs out, engine up to the new speed,
// dogs in, then the backlash taken up; an upshift is one harder blow with its backlash. Each blow is
// a half-sine contact force of under a millisecond exciting the case, tub and floor modes.
// Order and spacing of the blows are authored; the instants come from the picture solver.
Buf renderImpacts(const Timeline& T, uint64_t seed) {
    Buf o(T.samples(), 0.f);
    Rng r(seed ^ 0xC1A);
    struct Mode { double f, t60, g; };
    static const Mode modes[] = {{47, .150, 1.0}, {74, .130, 1.1}, {112, .110, 1.1}, {163, .095, 1.0}, {221, .085, 1.0}, {297, .075, .95}, {402, .065, .9}, {548, .052, .8},
        {735, .044, .7}, {990, .034, .6}, {1340, .027, .5}, {1830, .021, .42}, {2520, .016, .34}, {3450, .012, .24}, {4700, .009, .15}};
    auto blow = [&](double t, double size, double contact, double low) {
        const double start = (t - T.t0) * kRate;
        const long first = long(std::ceil(start)), len = long(.22 * kRate), m = long(o.size());
        if (first + len < 0 || first >= m) return;
        std::vector<double> y(size_t(len), 0.0);
        for (const Mode& q : modes) {
            const double f = q.f * (1 + .05 * r.bi()), w = kTau * f, k = 6.9 / (q.t60 * (.8 + .4 * r.uni()));
            const double x = f * contact, shape = std::fabs(1 - 4 * x * x) < 1e-3 ? kPi / 4 : std::fabs(std::cos(kPi * x) / (1 - 4 * x * x)); // half-sine force spectrum
            const double g = q.g * shape * (.75 + .5 * r.uni()) * (f < 200 ? low : 1), ph = .5 * r.bi();
            for (long i = 0; i < len; ++i) { const double d = (i + first - start) / kRate; y[size_t(i)] += g * std::exp(-k * d) * std::sin(w * d + ph) * std::min(1.0, d / (.5 * contact)); }
        }
        Band grit(700, 4200, kRate), loose(180, 1300, kRate); // metal-to-metal scrape, then case and suspension rattle
        for (long i = 0; i < len; ++i) {
            const double d = double(i) / kRate, u = r.gauss();
            y[size_t(i)] += 1.6 * grit(u) * std::exp(-d / .0016) + .55 * loose(u) * std::exp(-d / .022);
            const double fade = 1 - smooth01((d - .17) / .05);
            if (first + i >= 0 && first + i < m) o[size_t(first + i)] += float(size * fade * y[size_t(i)] / 5);
        }
    };
    for (const Shift& s : T.shifts) {
        const double v = 1 + .15 * r.bi();
        if (s.to > s.from) { blow(s.t + .003, .95 * v, .0007, 1); blow(s.t + .012, .50 * v, .0009, 1.2); }
        else { blow(s.t - .040, .32 * v, .0005, .5); blow(s.t + .010, 1.0 * v, .0007, 1.2); blow(s.t + .021, .60 * v, .0010, 1.4); }
    }
    return o;
}
} // namespace apexsound
