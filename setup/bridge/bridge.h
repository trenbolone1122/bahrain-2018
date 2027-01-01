#pragma once
// Lossless indexed geometry interchange with bridge.py. C++17, no USD SDK.
// Include the same scene.h as the geometry producer; link apex/scene.cpp.
#if __has_include("scene.h")
#include "scene.h"
#else
#include "../../apex/scene.h"
#endif
#include <array>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <limits>
#include <map>
#include <stdexcept>
#include <tuple>
#include <type_traits>

namespace bridge {

struct Options {
    std::uint32_t chunk_faces = 262144;     // maximum triangles per USD mesh
    std::uint32_t palette_threshold = 4096; // per finish, 0 disables colour binning
};

namespace detail {
using U = std::uint32_t;
using I = std::int32_t;
static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559);
static_assert(sizeof(V) == 12 && sizeof(UV) == 8 && sizeof(Vert) == 32);
static_assert(std::is_trivially_copyable<Vert>::value);

inline U checked(std::size_t n) {
    if (n > std::numeric_limits<U>::max())
        throw std::length_error("bridge: split this Scene into smaller modules");
    return U(n);
}

struct Writer {
    std::ofstream file;
    explicit Writer(const std::string& name) {
        file.exceptions(std::ios::badbit | std::ios::failbit);
        file.open(name, std::ios::binary | std::ios::trunc);
    }
    void bytes(const void* p, std::size_t size) {
        if (size) file.write(static_cast<const char*>(p), std::streamsize(size));
    }
    template<class T> void put(T v) { bytes(&v, sizeof(T)); }
    template<class T> void array(const std::vector<T>& a) {
        bytes(a.data(), a.size() * sizeof(T));
    }
};

constexpr U fixture = 1, quantized = 2;
struct Group {
    Mat mat;
    U flags, count;
};

// Leave texture multipliers, emissive radiance, signed texture sentinels and
// the road's measured tonal steps alone. Only bin oversized diffuse palettes.
inline bool canBin(const Mat& m) {
    return m.tex == -1 && m.emit.x == 0 && m.emit.y == 0 && m.emit.z == 0
        && m.finish != ASPHALT && m.finish != ROADPAINT && m.finish != PAINT;
}
inline auto key(Mat m, U flags, bool bin) {
    if (bin) {
        for (int k = 0; k < 3; ++k)
            m.color[k] = std::round(31.f * std::sqrt(std::max(0.f, m.color[k])));
        m.rough = std::round(m.rough * 32);
        m.coat = std::round(m.coat * 32);
        m.metal = std::round(m.metal * 32);
    }
    return std::make_tuple(m.finish, m.tex, flags & fixture, bin,
                           m.color.x, m.color.y, m.color.z, m.rough, m.metal,
                           m.emit.x, m.emit.y, m.emit.z, m.coat);
}

struct Palette {
    std::vector<U> groupOf;
    std::vector<Group> groups;
    explicit Palette(const Scene& s, U threshold) : groupOf(s.mats.size()) {
        std::vector<U> used(s.mats.size()), flags(s.mats.size());
        for (const auto& t : s.tris) {
            if (t.mat < 0 || std::size_t(t.mat) >= used.size())
                throw std::out_of_range("bridge: triangle material index");
            ++used[t.mat];
        }
        for (const auto& l : s.lights) {
            if (l.mat < 0) continue;
            if (std::size_t(l.mat) >= flags.size())
                throw std::out_of_range("bridge: light material index");
            // Scene::rectLight allocates a dedicated material for the matching
            // quad. Keep this geometry distinct even with equal RGB emissions.
            flags[l.mat] = fixture;
        }
        std::map<decltype(key(Mat{}, 0, false)), U> ids;
        std::map<int, U> perFinish;
        bool reduce = false;
        for (std::size_t i = 0; i < used.size(); ++i) {
            if (!used[i]) continue;
            const Mat& m = s.mats[i];
            if (m.tex >= 0 && std::size_t(m.tex) >= s.textures.size())
                throw std::out_of_range("bridge: material texture index");
            for (float c : {m.color.x, m.color.y, m.color.z, m.rough, m.metal,
                            m.emit.x, m.emit.y, m.emit.z, m.coat})
                if (!std::isfinite(c)) throw std::invalid_argument("bridge: nonfinite material");
            auto entry = ids.emplace(key(m, flags[i], false), checked(groups.size()));
            if (entry.second) {
                groups.push_back({m, flags[i], 0});
                if (threshold && canBin(m) && ++perFinish[m.finish] > threshold) reduce = true;
            }
            groupOf[i] = entry.first->second;
            groups[groupOf[i]].count += used[i];
        }
        if (!reduce) return;

        ids.clear();
        std::vector<Group> compact;
        std::vector<U> remap;
        for (const Group& g : groups) {
            const Mat& m = g.mat;
            bool bin = canBin(m) && perFinish[m.finish] > threshold;
            auto entry = ids.emplace(key(m, g.flags, bin), checked(compact.size()));
            U id = entry.first->second;
            remap.push_back(id);
            if (entry.second) { compact.push_back(g); continue; }
            // Preserve the face-weighted mean; singletons remain exact.
            Group& dst = compact[id];
            dst.flags |= quantized;
            dst.count += g.count;
            float f = float(g.count) / float(dst.count);
            dst.mat.color = mix(dst.mat.color, m.color, f);
            dst.mat.rough += f * (m.rough - dst.mat.rough);
            dst.mat.metal += f * (m.metal - dst.mat.metal);
            dst.mat.coat += f * (m.coat - dst.mat.coat);
        }
        for (auto& id : groupOf) id = remap[id];
        groups.swap(compact);
    }
};

// Single open-addressed table per chunk. Equality includes the full normal
// and UV, preserving hard edges, texture seams and all input float precision.
struct Block {
    std::vector<U> slots;
    std::vector<V> points, normals;
    std::vector<UV> st;
    std::vector<I> indices;

    void reset(U faces) {
        std::size_t capacity = 8;
        while (capacity < 4 * std::size_t(faces)) capacity *= 2;
        slots.assign(capacity, 0);
        points.clear(); normals.clear(); st.clear(); indices.clear();
        points.reserve(3 * faces); normals.reserve(3 * faces);
        st.reserve(3 * faces); indices.reserve(3 * faces);
    }

    static bool equal(V a, V b) { return a.x == b.x && a.y == b.y && a.z == b.z; }
    void corner(Vert v, const Tri& t) {
        // A zero normal meant "use the geometric normal" in the source.
        if (dot(v.n, v.n) < 1e-20f) v.n = unit(cross(t.b.p - t.a.p, t.c.p - t.a.p));
        U words[8], hash = 2166136261u;
        std::memcpy(words, &v, sizeof(words));
        for (U w : words) {
            if ((w & 0x7f800000u) == 0x7f800000u)
                throw std::invalid_argument("bridge: nonfinite vertex component");
            hash = (hash ^ (w == 0x80000000u ? 0u : w)) * 16777619u;
        }
        hash = (hash ^ (hash >> 16)) * 0x7feb352du;
        const U mask = U(slots.size() - 1);
        U pos = (hash ^ (hash >> 15)) & mask;
        while (slots[pos]) {
            U i = slots[pos] - 1;
            if (equal(v.p, points[i]) && equal(v.n, normals[i])
                    && v.uv.u == st[i].u && v.uv.v == st[i].v) {
                indices.push_back(I(i));
                return;
            }
            pos = (pos + 1) & mask;
        }
        indices.push_back(I(points.size()));
        points.push_back(v.p); normals.push_back(v.n); st.push_back(v.uv);
        slots[pos] = U(points.size());
    }
    void append(const Tri& t) { corner(t.a, t); corner(t.b, t); corner(t.c, t); }
    void save(Writer& out, U group) const {
        out.put(group); out.put(checked(points.size())); out.put(checked(indices.size() / 3));
        out.array(points); out.array(normals); out.array(st); out.array(indices);
    }
};

inline void encode(const Scene& s, const std::string& path, const Options& opt) {
    U one = 1;
    if (*reinterpret_cast<unsigned char*>(&one) != 1)
        throw std::runtime_error("bridge: little-endian host required");
    if (!opt.chunk_faces || opt.chunk_faces > (1u << 24))
        throw std::invalid_argument("bridge: chunk_faces outside [1, 16777216]");
    const U count = checked(s.tris.size());
    Palette p(s, opt.palette_threshold);
    const U ng = checked(p.groups.size());
    std::vector<U> starts(ng + 1);
    U blocks = 0;
    for (U i = 0; i < ng; ++i) {
        U n = p.groups[i].count;
        starts[i + 1] = starts[i] + n;
        blocks += 1 + (n - 1) / opt.chunk_faces;
    }
    // Stable counting sort into 4-byte face references, not another Scene.
    // Peak auxiliary storage is 4 * face_count plus one bounded vertex block.
    std::vector<U> order;
    if (ng > 1) {
        order.resize(count);
        auto at = starts;
        for (U i = 0; i < count; ++i) order[at[p.groupOf[s.tris[i].mat]]++] = i;
    }

    Writer out(path);
    out.bytes("BHSCN17!", 8);
    out.put(U(1)); out.put(checked(s.textures.size())); out.put(ng);
    out.put(checked(s.lights.size())); out.put(blocks); out.put(std::uint64_t(count));
    for (const auto& name : s.textures) {
        out.put(checked(name.size())); out.bytes(name.data(), name.size());
    }
    for (const auto& g : p.groups) {
        const auto& m = g.mat;
        out.put(m.color); out.put(m.rough); out.put(m.metal); out.put(m.emit);
        out.put(m.coat); out.put(I(m.finish)); out.put(I(m.tex)); out.put(g.flags);
    }
    for (const auto& l : s.lights) {
        out.put(l.p); out.put(l.u); out.put(l.v); out.put(l.emission);
    }
    Block b;
    for (U group = 0; group < ng; ++group) {
        for (U i = starts[group]; i < starts[group + 1];) {
            U n = std::min(opt.chunk_faces, starts[group + 1] - i);
            b.reset(n);
            const U end = i + n;
            for (; i < end; ++i) b.append(s.tris[order.empty() ? i : order[i]]);
            b.save(out, group);
        }
    }
    out.file.close();
}
} // namespace detail

inline void write(const Scene& scene, const std::string& filepath, const Options& options) {
    try {
        detail::encode(scene, filepath, options);
    } catch (const std::ios_base::failure& e) {
        throw std::runtime_error("bridge: cannot write " + filepath + ": " + e.what());
    }
}
inline void write(const Scene& scene, const std::string& filepath) {
    write(scene, filepath, Options{});
}
} // namespace bridge
