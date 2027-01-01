// Host-side light BVH builder for sh::pickLight / sh::lightPmf in shading.cuh.
#pragma once
#include "shading.cuh"
#include <algorithm>
#include <cmath>
#include <vector>

namespace sh {

struct LightTree {
    std::vector<LightNode> nodes;   // depth first; the left child follows its parent
    std::vector<uint32_t> trails;   // per light: bit g set = take the right child at depth g
    int depth = 0;
};

namespace light_tree_detail {
struct Item { LightNode b; F3 c; };

inline void rotateToward(F3 a, F3 b, float ang, F3& out) {
    F3 k = cross(a, b); float l = len(k);
    if (l < 1e-6f) { out = a; return; }
    k = k / l; float c = std::cos(ang), s = std::sin(ang);
    out = unit(a * c + cross(k, a) * s + k * (dot(k, a) * (1 - c)));
}
inline LightNode merge(const LightNode& a, const LightNode& b) {
    if (a.phi <= 0) return b;
    if (b.phi <= 0) return a;
    LightNode n = a;
    n.lo = vmin(a.lo, b.lo); n.hi = vmax(a.hi, b.hi); n.phi = a.phi + b.phi; n.cosE = std::min(a.cosE, b.cosE);
    float ta = std::acos(clampf(a.cosO, -1, 1)), tb = std::acos(clampf(b.cosO, -1, 1)), td = std::acos(clampf(dot(a.w, b.w), -1, 1));
    if (std::min(td + tb, kPi) <= ta) { n.w = a.w; n.cosO = a.cosO; }
    else if (std::min(td + ta, kPi) <= tb) { n.w = b.w; n.cosO = b.cosO; }
    else {
        float to = (ta + td + tb) * 0.5f;
        if (to >= kPi || td > kPi - 1e-3f) { n.w = F3(0, 0, 1); n.cosO = -1; }
        else { rotateToward(a.w, b.w, to - ta, n.w); n.cosO = std::cos(std::min(to + 1e-4f, kPi)); }
    }
    n.right = -1; n.light = -1;
    return n;
}
inline float cost(const LightNode& b, float axisRatio) {  // surface area orientation heuristic
    if (b.phi <= 0) return 0;
    float to = std::acos(clampf(b.cosO, -1, 1)), te = std::acos(clampf(b.cosE, -1, 1)), tw = std::min(to + te, kPi), so = std::sin(to);
    float M = 2 * kPi * (1 - b.cosO) + kPi / 2 * (2 * tw * so - std::cos(to - 2 * tw) - 2 * to * so + b.cosO);
    F3 e = b.hi - b.lo; float area = 2 * (e.x * e.y + e.y * e.z + e.z * e.x) + 1e-4f;
    return b.phi * M * axisRatio * area;
}
inline float axis(F3 v, int k) { return k == 0 ? v.x : k == 1 ? v.y : v.z; }

inline int build(std::vector<Item>& it, int lo, int hi, uint32_t trail, int depth, LightTree& out) {
    out.depth = std::max(out.depth, depth);
    int self = int(out.nodes.size());
    if (hi - lo == 1) {
        LightNode n = it[lo].b; n.right = -1; out.trails[n.light] = trail; out.nodes.push_back(n); return self;
    }
    LightNode all = it[lo].b; F3 clo = it[lo].c, chi = clo;
    for (int i = lo + 1; i < hi; ++i) { all = merge(all, it[i].b); clo = vmin(clo, it[i].c); chi = vmax(chi, it[i].c); }
    out.nodes.push_back(all);
    F3 ext = all.hi - all.lo; float emax = std::max(maxc(ext), 1e-6f), best = 1e38f; int bestAxis = -1, bestCut = 0;
    const int B = 12;
    if (depth < 18) for (int k = 0; k < 3; ++k) {
        float a = axis(clo, k), w = axis(chi, k) - a; if (w < 1e-6f) continue;
        LightNode bins[B] = {}; int cnt[B] = {};
        for (int i = lo; i < hi; ++i) { int b = std::min(B - 1, int(B * (axis(it[i].c, k) - a) / w)); bins[b] = cnt[b]++ ? merge(bins[b], it[i].b) : it[i].b; }
        for (int c = 1; c < B; ++c) {
            LightNode l{}, r{}; int nl = 0, nr = 0;
            for (int b = 0; b < c; ++b) if (cnt[b]) { l = nl ? merge(l, bins[b]) : bins[b]; nl += cnt[b]; }
            for (int b = c; b < B; ++b) if (cnt[b]) { r = nr ? merge(r, bins[b]) : bins[b]; nr += cnt[b]; }
            if (!nl || !nr) continue;
            float s = cost(l, emax / std::max(axis(ext, k), 1e-6f)) + cost(r, emax / std::max(axis(ext, k), 1e-6f));
            if (s < best) { best = s; bestAxis = k; bestCut = c; }
        }
    }
    int mid = (lo + hi) / 2;
    if (bestAxis >= 0) {
        float a = axis(clo, bestAxis), w = axis(chi, bestAxis) - a;
        mid = int(std::partition(it.begin() + lo, it.begin() + hi, [&](const Item& x) { return std::min(B - 1, int(B * (axis(x.c, bestAxis) - a) / w)) < bestCut; }) - it.begin());
    }
    if (mid <= lo || mid >= hi || bestAxis < 0) {  // balanced split keeps the 32-bit trail sufficient
        mid = (lo + hi) / 2; int k = ext.x >= ext.y && ext.x >= ext.z ? 0 : ext.y >= ext.z ? 1 : 2;
        std::nth_element(it.begin() + lo, it.begin() + mid, it.begin() + hi, [&](const Item& x, const Item& y) { return axis(x.c, k) < axis(y.c, k); });
    }
    build(it, lo, mid, trail, depth + 1, out);
    int right = build(it, mid, hi, trail | (1u << depth), depth + 1, out);
    out.nodes[self].right = right;
    return self;
}
}  // namespace light_tree_detail

// Lights with zero power or area are left out of the tree; they are never sampled.
inline LightTree buildLightTree(const std::vector<AreaLight>& lights) {
    using namespace light_tree_detail;
    LightTree t; t.trails.assign(lights.size(), 0xffffffffu);
    std::vector<Item> items;
    for (size_t i = 0; i < lights.size(); ++i) {
        const AreaLight& l = lights[i]; F3 n = cross(l.u, l.v); float area = 4 * len(n), phi = kPi * area * lum(l.e);
        if (!(phi > 0) || !finite3(l.p)) continue;
        F3 e(std::fabs(l.u.x) + std::fabs(l.v.x), std::fabs(l.u.y) + std::fabs(l.v.y), std::fabs(l.u.z) + std::fabs(l.v.z));
        Item it; it.b = LightNode{}; it.b.lo = l.p - e; it.b.hi = l.p + e; it.b.phi = phi; it.b.w = unit(n); it.b.cosO = 1; it.b.cosE = 0;
        it.b.right = -1; it.b.light = int(i); it.c = l.p; items.push_back(it);
    }
    if (!items.empty()) build(items, 0, int(items.size()), 0, 0, t);
    return t;
}

}  // namespace sh
