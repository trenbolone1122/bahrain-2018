// Turns the ~4 Hz feed into control signals.
//
// The reported gear lags the engine (by up to ~0.5 s in braking), while rpm and speed agree
// with fixed ratios. Gear is therefore inferred from rpm/speed, and the reported value is
// only a weak prior. Observed rpm is reproduced at the feed instants; shift shape, slip
// between samples and brake pressure are reconstructions.
#include "sound.h"
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>

namespace apexsound {
namespace {
constexpr double kClock = 0.5; // s added to the car feed (README candidate offset)
constexpr double kRatio[9] = {0, 0, 0, 258, 222, 188.5, 162, 146.5, 129.3}; // rpm per m/s

std::vector<std::map<std::string, std::string>> csv(const std::string& path) {
    std::ifstream f(path);
    if (!f) throw std::runtime_error("cannot open " + path);
    auto split = [](std::string l) {
        if (!l.empty() && l.back() == '\r') l.pop_back();
        std::vector<std::string> o; std::stringstream s(l); std::string x;
        while (std::getline(s, x, ',')) o.push_back(x);
        return o;
    };
    std::string line;
    std::getline(f, line);
    auto head = split(line);
    std::vector<std::map<std::string, std::string>> rows;
    while (std::getline(f, line)) {
        if (line.empty()) continue;
        auto v = split(line);
        std::map<std::string, std::string> r;
        for (size_t i = 0; i < head.size() && i < v.size(); ++i) r[head[i]] = v[i];
        rows.push_back(r);
    }
    return rows;
}

struct Pchip { // monotone cubic: no overshoot between observations
    std::vector<double> x, y, m;
    size_t hint = 0;
    Pchip() = default;
    Pchip(std::vector<double> X, std::vector<double> Y) : x(std::move(X)), y(std::move(Y)), m(x.size(), 0.0) {
        const size_t n = x.size();
        if (n < 2) return;
        std::vector<double> d(n - 1);
        for (size_t i = 0; i + 1 < n; ++i) d[i] = (y[i + 1] - y[i]) / (x[i + 1] - x[i]);
        m[0] = d[0]; m[n - 1] = d[n - 2];
        for (size_t i = 1; i + 1 < n; ++i) {
            if (d[i - 1] * d[i] <= 0) continue;
            double h0 = x[i] - x[i - 1], h1 = x[i + 1] - x[i], w0 = 2 * h1 + h0, w1 = h1 + 2 * h0;
            m[i] = (w0 + w1) / (w0 / d[i - 1] + w1 / d[i]);
        }
    }
    double operator()(double q) {
        if (q <= x.front()) return y.front();
        if (q >= x.back()) return y.back();
        if (hint + 1 >= x.size() || x[hint] > q) hint = 0;
        while (x[hint + 1] < q) ++hint;
        double h = x[hint + 1] - x[hint], t = (q - x[hint]) / h, t2 = t * t, t3 = t2 * t;
        return (2 * t3 - 3 * t2 + 1) * y[hint] + (t3 - 2 * t2 + t) * h * m[hint] +
               (3 * t2 - 2 * t3) * y[hint + 1] + (t3 - t2) * h * m[hint + 1];
    }
};

void gaussian(std::vector<double>& v, double sigma) {
    int r = int(3 * sigma) + 1;
    std::vector<double> k(2 * r + 1), o(v.size());
    double sum = 0;
    for (int i = -r; i <= r; ++i) sum += k[i + r] = std::exp(-.5 * i * i / (sigma * sigma));
    const int n = int(v.size());
    for (int i = 0; i < n; ++i) {
        double s = 0;
        for (int j = -r; j <= r; ++j) s += k[j + r] * v[std::clamp(i + j, 0, n - 1)];
        o[i] = s / sum;
    }
    v.swap(o);
}

void inferGears(std::vector<Observed>& o) {
    const size_t n = o.size();
    std::vector<std::array<double, 9>> cost(n);
    std::vector<std::array<int, 9>> from(n);
    auto emit = [&](size_t i, int g) {
        const bool traction = o[i].thr > .15 && !o[i].brake;
        double r = std::log(o[i].rpm / (o[i].v * kRatio[g]));
        double hi = traction ? (g == 3 ? .17 : g == 4 ? .07 : .03) : .03, lo = -.04;
        double out = std::max({0.0, r - hi, lo - r}) / .02;
        return out * out + r * r * 40 + .2 * std::abs(g - o[i].reported);
    };
    for (int g = 3; g <= 8; ++g) cost[0][g] = emit(0, g);
    for (size_t i = 1; i < n; ++i)
        for (int g = 3; g <= 8; ++g) {
            double best = 1e30;
            for (int p = 3; p <= 8; ++p) {
                double c = cost[i - 1][p] + .3 * std::abs(g - p);
                if (g > p && o[i].brake && o[i - 1].brake) c += 6;
                if (g < p && o[i].thr > .9 && o[i - 1].thr > .9) c += 6;
                if (c < best) { best = c; from[i][g] = p; }
            }
            cost[i][g] = best + emit(i, g);
        }
    int g = 3;
    for (int q = 4; q <= 8; ++q) if (cost[n - 1][q] < cost[n - 1][g]) g = q;
    for (size_t i = n; i-- > 0;) { o[i].gear = g; g = from[i][g]; }
}

std::vector<Shift> placeShifts(const std::vector<Observed>& o, Pchip& v) {
    std::vector<Shift> s;
    for (size_t i = 1; i < o.size(); ++i) {
        int a = o[i - 1].gear, b = o[i].gear, n = std::abs(b - a), dir = b > a ? 1 : -1;
        if (!n) continue;
        double ta = o[i - 1].t, tb = o[i].t;
        if (n > 1) { // several ratios inside one feed interval: evenly spaced single steps
            for (int k = 0; k < n; ++k) s.push_back({ta + (k + .5) / n * (tb - ta), a + dir * k, a + dir * (k + 1)});
            continue;
        }
        double t = ta + .03;
        for (; t < tb - .03; t += .002) {
            if (dir > 0 && v(t) * kRatio[a] >= 12250) break; // upshift near the observed shift rpm
            if (dir < 0 && v(t) * kRatio[b] <= 11700) break; // downshift as soon as revs allow
        }
        s.push_back({t, a, b});
    }
    return s;
}
} // namespace

Ctl Timeline::at(double time) const {
    double p = std::clamp((time - t0) * kCtl, 0.0, double(c.size() - 1));
    return c[size_t(p + .5) >= c.size() ? c.size() - 1 : size_t(p + .5)];
}

Timeline buildTimeline(const std::string& dir, const std::string& zoneFile, const std::vector<ExtPose>& ext, bool hidden) {
    Timeline T;
    for (const char* f : {"/car_padding.csv", "/car.csv"})
        for (auto& r : csv(dir + f)) {
            int code = std::stoi(r["drs_code"]);
            T.obs.push_back({std::stod(r["t_s"]) + kClock, std::stod(r["speed_ms"]), std::stod(r["rpm"]),
                             std::stod(r["throttle_pct"]) / 100, std::stoi(r["gear"]), 0,
                             std::stoi(r["brake_on"]), code == 10 || code == 12 || code == 14});
        }
    std::sort(T.obs.begin(), T.obs.end(), [](auto& a, auto& b) { return a.t < b.t; });
    auto& o = T.obs;
    inferGears(o);

    std::vector<double> ot, ov, oth;
    for (auto& q : o) { ot.push_back(q.t); ov.push_back(q.v); oth.push_back(clamp01(q.thr)); }
    Pchip speed(ot, ov), throttle(ot, oth);

    T.external = !ext.empty();
    if (T.external) { // the picture owns every in-lap gear instant
        for (auto& s : placeShifts(o, speed)) if (s.t < ext.front().t) T.shifts.push_back(s);
        for (size_t i = 1; i < ext.size(); ++i) {
            if (ext[i].gear != ext[i - 1].gear) T.shifts.push_back({ext[i].t, ext[i - 1].gear, ext[i].gear});
        }
        for (auto& s : placeShifts(o, speed)) if (s.t > ext.back().t) T.shifts.push_back(s);
    } else T.shifts = placeShifts(o, speed);

    // Ratio after all shifts, with the clutch-to-dog rpm slew and a small driveline ring.
    auto ratioAt = [&](double t) {
        double k = std::log(kRatio[T.shifts.empty() ? o[0].gear : T.shifts[0].from]);
        for (auto& s : T.shifts) {
            double d = t - s.t;
            if (d < -.001) break;
            bool up = s.to > s.from;
            double step = std::log(kRatio[s.to] / kRatio[s.from]), len = up ? .032 : .052;
            k += step * smooth01(d / len);
            if (d < .35) k += step * (up ? .10 : .16) * std::exp(-d / .05) * std::sin(kTau * (up ? 24 : 17) * d) * smooth01(d / .012);
        }
        return std::exp(k);
    };
    // Slip residual from observations away from shifts, so observed rpm is met exactly there.
    std::vector<double> et, ev;
    for (auto& q : o) {
        bool near = false;
        for (auto& s : T.shifts) near |= q.t - s.t > -.02 && q.t - s.t < .11;
        if (near) continue;
        double e = std::log(q.rpm / (q.v * ratioAt(q.t)));
        et.push_back(q.t); ev.push_back(std::clamp(e, -.09, .18));
    }
    Pchip slip(et, ev);

    // Position: external path when supplied, otherwise the raw position feed (preliminary timing).
    std::vector<double> pt, px, py;
    if (T.external) for (auto& e : ext) { pt.push_back(e.t); px.push_back(e.x); py.push_back(e.y); }
    else {
        std::vector<std::array<double, 3>> p;
        for (const char* f : {"/position_padding.csv", "/position.csv"})
            for (auto& r : csv(dir + f)) p.push_back({std::stod(r["t_s"]), std::stod(r["x_m"]), std::stod(r["y_m"])});
        std::sort(p.begin(), p.end());
        for (auto& q : p) { pt.push_back(q[0]); px.push_back(q[1]); py.push_back(q[2]); }
    }
    Pchip X(pt, px), Y(pt, py);

    const int n = int(std::ceil((kPre + kLap + kPost) * kCtl)) + 1;
    T.c.resize(n);
    std::vector<double> v(n), ax(n), brk(n), lat(n), thr(n);
    size_t oi = 0;
    for (int i = 0; i < n; ++i) {
        double t = T.t(i);
        while (oi + 2 < o.size() && o[oi + 1].t < t) ++oi;
        v[i] = speed(t); thr[i] = throttle(t);
        brk[i] = (t < .5 * (o[oi].t + o[oi + 1].t) ? o[oi] : o[oi + 1]).brake;
        T.c[i].drs = float((t < .5 * (o[oi].t + o[oi + 1].t) ? o[oi] : o[oi + 1]).drs);
    }
    std::vector<double> vs = v;
    gaussian(vs, .05 * kCtl);
    for (int i = 0; i < n; ++i) ax[i] = (vs[std::min(n - 1, i + 1)] - vs[std::max(0, i - 1)]) * kCtl / 2.0;
    gaussian(brk, .015 * kCtl);

    // Hand over from feed to picture solver inside the unheard pre-roll, and back after the line.
    std::vector<double> rpmExt(n, 0.0), mixExt(n, 0.0);
    if (T.external) {
        const double t1 = ext.back().t;
        size_t k = 0;
        for (int i = 0; i < n; ++i) {
            const double t = T.t(i), q = std::clamp(t, ext.front().t, t1);
            while (k + 2 < ext.size() && ext[k + 1].t <= q) ++k;
            const ExtPose &a = ext[k], &b = ext[k + 1];
            const double f = clamp01((q - a.t) / (b.t - a.t));
            const double w = t < 0 ? smooth01(1 + t / .15) : t > t1 ? smooth01(1 - (t - t1) / .15) : 1;
            mixExt[i] = w; rpmExt[i] = lerp(a.rpm, b.rpm, f);
            v[i] = lerp(v[i], lerp(a.v, b.v, f), w); thr[i] = lerp(thr[i], lerp(a.thr, b.thr, f), w);
            brk[i] = lerp(brk[i], lerp(a.brake, b.brake, f), w); ax[i] = lerp(ax[i], lerp(a.ax, b.ax, f), w);
            T.c[i].drs = float(lerp(T.c[i].drs, lerp(a.drs, b.drs, f), w));
        }
        for (size_t i = 1; i < ext.size(); ++i) for (int up = 0; up < 2; ++up) {
            const double p = up ? ext[i - 1].paddleUp : ext[i - 1].paddleDown, q = up ? ext[i].paddleUp : ext[i].paddleDown;
            if ((p < .5) != (q < .5)) T.clicks.push_back({lerp(ext[i - 1].t, ext[i].t, (.5 - p) / (q - p)), up == 1, q > p});
        }
    } else for (auto& s : T.shifts) { T.clicks.push_back({s.t - .0225, s.to > s.from, true}); T.clicks.push_back({s.t + .030, s.to > s.from, false}); }
    std::sort(T.clicks.begin(), T.clicks.end(), [](const Click& a, const Click& b) { return a.t < b.t; });

    // Lateral acceleration: path value if present, else heading rate of the smoothed feed at 50 Hz.
    if (T.external) {
        std::vector<double> ea; for (auto& e : ext) ea.push_back(e.ay);
        Pchip A(pt, ea); for (int i = 0; i < n; ++i) lat[i] = A(T.t(i));
    } else {
        const int m = n / 80 + 1;
        std::vector<double> qx(m), qy(m), h(m);
        for (int i = 0; i < m; ++i) { qx[i] = X(T.t0 + i * .02); qy[i] = Y(T.t0 + i * .02); }
        gaussian(qx, 15); gaussian(qy, 15);
        for (int i = 0; i < m; ++i) {
            int a = std::max(0, i - 1), b = std::min(m - 1, i + 1);
            h[i] = std::atan2(qy[b] - qy[a], qx[b] - qx[a]);
            if (i) h[i] = h[i - 1] + std::remainder(h[i] - h[i - 1], kTau);
        }
        for (int i = 0; i < n; ++i) {
            double p = i / 80.0; int k = std::clamp(int(p), 1, m - 3);
            double r0 = (h[k + 1] - h[k - 1]) / .04, r1 = (h[k + 2] - h[k]) / .04;
            lat[i] = std::clamp(lerp(r0, r1, clamp01(p - k)) * v[i], -45.0, 45.0);
        }
    }

    struct Step { double t, size; };
    std::vector<Step> steps;
    for (size_t i = 1; i < ext.size(); ++i) if (ext[i].gear != ext[i - 1].gear) steps.push_back({ext[i].t, std::log(ext[i].rpm / ext[i - 1].rpm)});
    // The solver interpolates across the frame that holds the step; sample it from the settled side.
    if (T.external) for (int i = 0; i < n; ++i) {
        const double t = T.t(i);
        auto it = std::upper_bound(steps.begin(), steps.end(), t, [](double x, const Step& q) { return x < q.t; });
        if (it != steps.end() && it->t - t < .001 && t >= 0) { size_t k = size_t(std::llround((it->t - ext.front().t) * 1000)); if (k && k < ext.size()) rpmExt[i] = ext[k - 1].rpm; }
    }
    size_t st = 0;
    double s = 0, load = 0;
    size_t sh = 0;
    int gear = T.shifts.empty() ? o[0].gear : T.shifts[0].from;
    for (int i = 0; i < n; ++i) {
        double t = T.t(i);
        Ctl& c = T.c[i];
        while (sh < T.shifts.size() && T.shifts[sh].t <= t) gear = T.shifts[sh++].to;
        double e = slip(t);
        double rpm = v[i] * ratioAt(t) * std::exp(e);
        while (st < steps.size() && t > steps[st].t + .08) ++st;
        double slew = 0; // log rpm offset from the solver, which steps at the gear instant
        for (size_t k = st; k < steps.size() && t > steps[k].t - .08; ++k) {
            const bool up = steps[k].size < 0; // clutch slip and inertia: revs climb before a downshift engages, fall after an upshift
            const double d = t - steps[k].t, w = up ? smooth01((d + .004) / .034) : smooth01((d + .028) / .040);
            slew += steps[k].size * (d < 0 ? w : w - 1);
        }
        if (mixExt[i] > 0) { // solver rpm, plus a small gearbox ring that the solver does not model
            double ring = 0;
            for (size_t k = sh > 3 ? sh - 3 : 0; k < sh; ++k) {
                double d = t - T.shifts[k].t; bool up = T.shifts[k].to > T.shifts[k].from;
                if (d < .3) ring += (up ? -.008 : .010) * std::exp(-d / .05) * std::sin(kTau * (up ? 24 : 17) * d);
            }
            rpm = lerp(rpm, rpmExt[i] * std::exp(slew) * (1 + ring), mixExt[i]);
            e = std::log(rpm / (v[i] * kRatio[gear]));
        }
        c.gear = gear;
        c.v = float(v[i]); c.thr = float(thr[i]); c.ax = float(ax[i]); c.ay = float(lat[i]);
        c.rpm = float(std::clamp(rpm, 4000.0, 13200.0));
        c.spin = float(clamp01((e - .04) / .12) * (thr[i] > .15));
        double drag = 14 * v[i] * v[i] / (89.0 * 89.0) + 1.5;
        c.brake = float(T.external ? clamp01(brk[i]) : clamp01(brk[i]) * lerp(.15, 1, clamp01((-ax[i] - drag) / 28)));
        // Cylinder load lags the pedal by the manifold time constant, not by a turbo-lag figure:
        // the heat motor holds boost through corners.
        load += (thr[i] - load) / (kCtl * (thr[i] > load ? .045 : .022));
        c.load = float(clamp01(load));
        c.cut = c.retard = c.blip = 0;
        // Rev limiter on the exit of turn 21. A published account of the lap describes hearing it, with third
        // gear held a moment too long. The feed (about 4 Hz) cannot show it, so its extent is authored: from
        // where the solver's revs level off, close to 12,500 rpm, until the shift.
        c.limit = T.external ? float(smooth01((t - 88.765) / .015) * (1 - smooth01((t - 88.930) / .010))) : 0.f;
        for (size_t k = sh > 6 ? sh - 6 : 0; k < std::min(sh + 2, T.shifts.size()); ++k) {
            double d = t - T.shifts[k].t;
            if (T.shifts[k].to > T.shifts[k].from) {
                c.cut = std::max(c.cut, float(smooth01((d + .003) / .004) * (1 - smooth01((d - .020) / .014))));
                c.retard = std::max(c.retard, float(.6 * smooth01((d - .022) / .004) * (1 - smooth01((d - .04) / .02))));
            } else { // rev-matching blip
                double b = smooth01((d + .034) / .016) * (1 - smooth01((d - .016) / .110)); // length authored
                c.cut = std::max(c.cut, float(smooth01((d + .066) / .006) * (1 - smooth01((d + .038) / .006)))); // torque gap before the burst
                c.load = std::max(c.load, float((.80 + .08 * std::sin(2.4 * k)) * b)); // no two blips equally hard
                c.retard = std::max(c.retard, float(.35 * b)); c.blip = std::max(c.blip, float(b));
            }
        }
        c.s = s;
        s += v[i] / kCtl;
    }

    for (auto& r : csv(zoneFile)) {
        if (!hidden && r["visible"] == "0") continue;
        Zone z;
        z.id = r["id"];
        z.kind = r["kind"] == "tunnel" ? Zone::Tunnel : r["kind"] == "truss" ? Zone::Truss : Zone::Deck;
        z.x = std::stod(r["x_m"]); z.y = std::stod(r["y_m"]); z.heading = std::stod(r["heading_deg"]) * kPi / 180;
        z.length = std::stod(r["length_m"]); z.width = std::stod(r["width_m"]); z.height = std::stod(r["height_m"]);
        auto extra = [&](const char* k) { return r[k].empty() ? 0.0 : std::stod(r[k]); };
        z.openRight = extra("open_right_m"); z.pierGap = extra("pier_gap_m"); z.pierWidth = extra("pier_width_m"); z.pierFirst = extra("pier_first_m"); z.farWall = extra("far_wall"); z.openLeft = extra("open_left_m"); z.pierWidthLeft = extra("pier_width_left_m");
        z.miss = 1e9; z.t = z.s = 0;
        double hx = std::cos(z.heading), hy = std::sin(z.heading);
        for (int i = 200; i + 200 < n; i += 8) {
            double t = T.t(i), dx = X(t + .05) - X(t - .05), dy = Y(t + .05) - Y(t - .05);
            if (dx * hx + dy * hy <= .7 * std::hypot(dx, dy)) continue; // same place, other direction
            double miss = std::hypot(X(t) - z.x, Y(t) - z.y);
            if (miss < z.miss) { z.miss = miss; z.t = t; z.s = T.c[i].s; }
        }
        if (z.miss > 20) throw std::runtime_error("path never reaches structure " + z.id);
        T.zones.push_back(z);
    }
    return T;
}
Timeline slice(const Timeline& T, double from, double to) {
    Timeline S;
    const size_t a = size_t(std::max(0.0, std::floor((from - T.t0) * kCtl))), b = std::min(T.c.size() - 1, size_t(std::ceil((to - T.t0) * kCtl)));
    if (a >= b) throw std::runtime_error("empty slice");
    S.t0 = T.t(a); S.external = T.external; S.shifts = T.shifts; S.clicks = T.clicks; S.zones = T.zones; S.road = T.road;
    S.c.assign(T.c.begin() + long(a), T.c.begin() + long(b) + 1);
    for (size_t i = 0; i < a; ++i) if (S.deployed < 4) S.deployed += .12 * deployShare(T.c[i]) / kCtl;
    return S;
}
} // namespace apexsound
