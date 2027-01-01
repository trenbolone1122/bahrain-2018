#pragma once
// Split on the builders' authored ranges and material slots. A split never
// remeshes a triangle, drops an LOD, or samples the existing movie.
#include "scene.h"
#include "bridge.h"
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <map>
#include <stdexcept>
#include <string>

namespace garage {
namespace fs = std::filesystem;
constexpr V ORIGIN{3.725f, 0, 0};
constexpr V HINGE{-4.2121f, 0, .876f}, JACK{-4.026f, 0, .8405f};
constexpr V COLUMN{-1.375f + .32f, 0, .697f};
constexpr float LOADED[] = {.327410f, .326835f};
inline void require(bool ok, const std::string& error) {
    if (!ok) throw std::runtime_error(error);
}
inline void move(Tri& t, V d) {
    for (auto* v : {&t.a, &t.b, &t.c}) v->p += d;
}
inline V mid(const Tri& t) { return (t.a.p + t.b.p + t.c.p) / 3; }

struct Output {
    fs::path directory;
    bool audit;
    std::ofstream table, sleeves;
    int next = 0;
    size_t fixed = 0, dry = 0, wet = 0;
    explicit Output(const std::string& path) : directory(path), audit(path == "--audit") {
        if (audit) return;
        fs::create_directories(directory);
        table.exceptions(std::ios::badbit | std::ios::failbit);
        sleeves.exceptions(std::ios::badbit | std::ios::failbit);
        table.open(directory / "parts.tsv"); sleeves.open(directory / "sleeves.tsv");
    }
    void save(const Scene& s, const std::string& name, const std::string& layer = "model") {
        require(!s.tris.empty(), "Empty part " + name);
        (layer == "dry" ? dry : layer == "wet" ? wet : fixed) += s.tris.size();
        const auto file = std::to_string(++next) + ".bh";
        // The audit exercises material validation and full indexed encoding;
        // its byte stream is discarded, no geometry or asset files written.
        bridge::write(s, audit ? "/dev/null" : (directory / file).string());
        if (!audit) table << layer << '\t' << name << '\t' << file << '\t' << s.tris.size() << '\n';
    }
    void arm(const std::string& name, V a, V b) {
        if (!audit) sleeves << std::setprecision(10) << name << '\t' << a.x << '\t' << a.y
                          << '\t' << a.z << '\t' << b.x << '\t' << b.y << '\t' << b.z << '\n';
    }
};

// Index lists keep the large all-detail core in memory only once.
struct Parts {
    const Scene& source;
    std::map<std::string, std::vector<unsigned>> ids;
    explicit Parts(const Scene& src) : source(src) {}
    void add(const std::string& name, size_t index) { ids[name].push_back(unsigned(index)); }
    void flush(Output& output, const std::function<void(const std::string&, Scene&)>& place) {
        for (auto& item : ids) {
            Scene s;
            s.mats = source.mats; s.textures = source.textures;
            s.tris.reserve(item.second.size());
            for (auto id : item.second) s.tris.push_back(source.tris.at(id));
            place(item.first, s);
            output.save(s, item.first);
        }
        ids.clear();
    }
};

void bake();
Scene tailProbe();
void core(Output&, int);
void corners(Output&, int);
} // namespace garage
