// Rigid corner assemblies from the original brake, hub, suspension and tire
// builders. All dimensions below are metres, all mesh points at unit scale.
#include "parts.h"
#include "bh_split.h"
#include "wheels.cpp"

namespace garage {
namespace {
using namespace WHEELS;
using std::string;
using Slots = std::array<int, SLOTS>;

// Recut the sidewall for an intermediate. The original raised manufacturer
// mark, compound arcs, barcode, seam beads and all DOT-style mould marks stay;
// the second wordmark and the two moulded section sizes change on each wall.
void rainPrint(Mesh& m, bool rear, int side) {
    const Tyre tire(rear);
    TyreBuilder builder{m, tire, side};
    auto remove = [&](Mesh& probe, int slot) {
        auto it = std::find_if(m.t.begin(),m.t.end(),[&](const Tri3& f) {
            if (f.m != slot) return false;
            const auto& p = probe.t.front();
            return len(m.v[f.a].p - probe.v[p.a].p) < 1e-7f &&
                   len(m.v[f.b].p - probe.v[p.b].p) < 1e-7f &&
                   len(m.v[f.c].p - probe.v[p.c].p) < 1e-7f;
        });
        require(size_t(m.t.end() - it) >= probe.t.size(), "Dry sidewall legend missing");
        for (const auto& p : probe.t) {
            require(it->m == slot && len(m.v[it->a].p - probe.v[p.a].p) < 1e-7f,
                    "Unexpected sidewall layout");
            ++it;
        }
        m.t.erase(it - probe.t.size(),it);
    };
    Mesh shortMark;
    TyreBuilder{shortMark,tire,side}.print(wordmarkShort(), PI, ZERO_BASE, false, .00035f, MARKING, 5);
    remove(shortMark, MARKING);
    // Custom slanted block lettering. All ribbons follow the actual tyre arc.
    Glyphs wet;
    float x = -.201f;
    for (char glyph : string("CINTURATO")) {
        Glyphs g = glyph == 'C' ? Glyphs{arc({.35f,.5f}, {.38f,.55f}, {.184f,.345f}, 48,312,38,2.6f)}
                               : smallText(string(1,glyph), .197f);
        if (glyph == 'I') for (auto& r : g) for (auto* e : {&r.l,&r.r}) for (auto& q : *e)
            q.x -= .205f;
        put(wet, g, x, .001f, .052f,.0385f,.33f);
        x += glyph == 'I' ? .0215f : .0460f;
    }
    builder.print(wet, PI, .2435f, false, .00035f, MARKING, 5);
    for (int k : {0,1}) for (int wall : {1,-1}) {
        const float q = k * PI + (wall > 0 ? .87f : 0);
        const float r = wall > 0 ? .208f : .287f, h = wall > 0 ? .0085f : .0150f;
        const float lift = wall > 0 ? .00032f : .00040f;
        Mesh section;
        TyreBuilder{section,tire,side}.text(smallText(rear ? "405/670-13" : "305/670-13"),
                                              q, r, wall, h, lift, MOULD, 1);
        remove(section, MOULD);
        builder.text(smallText(rear ? "405/675-13" : "305/675-13"), q, r, wall,h,lift,MOULD,1);
    }
}

// One continuous carved crown, not a decal or a black mesh on top of a slick.
// Circumferential channels cross thirty paired swept grooves. Both seam rows
// meet the original tread/sidewall boundary in the 300-segment donor topology.
void intermediate(Mesh& mesh, bool rear) {
    const Tyre tire(rear);
    const float seam = seamOf(rear);
    const float middle = tire.acrossAt(0);
    constexpr int segments = 300, per = 10;
    const float phases[per] = {0, .039f, .058f, .081f, .268f, .5f, .732f, .919f, .942f, .961f};
    const float rows[] = {0, .013f, .019f, .027f, .039f, .080f, .135f, .200f, .266f, .326f,
                          .365f, .393f, .403f, .411f, .418f, .433f, .448f, .455f, .463f, .473f,
                          .506f, .569f, .629f, .672f, .702f, .712f, .720f, .727f, .742f, .757f,
                          .764f, .772f, .782f, .820f, .857f, .892f, .928f, .951f, .976f, 1};
    constexpr int M = int(std::size(rows));
    for (int sign : {-1, 1}) {
        const float edge = tire.acrossAt(sign * seam);
        const int b = int(mesh.v.size());
        auto idx = [&](int i, int j) { return b + j * (segments + 1) + i; };
        std::vector<float> depths;
        for (int j = 0; j < M; ++j) for (int i = 0; i <= segments; ++i) {
            const float t = rows[j], end = smoothstep(.928f, 1.f, t);
            const float u = lerp(phases[i%per], float(i%per)/per, end);
            const float cross = 1 - smoothstep(.036f, .082f, std::min(u,1-u));
            const float cy = std::min({t, std::abs(t-.433f), std::abs(t-.742f)});
            const float circum = 1 - smoothstep(.015f, .030f, cy);
            const float depth = .0043f * std::max(circum, cross) * (1 - end);
            // A leading crown and swept-back shoulders in the direction
            // of rolling, with continuous runoff and no seam on the axle.
            const float offset = 2.f * t * (.78f + .22f * t);
            const float angle = TAU * (float(i/per) + u - offset) / float(segments/per);
            float phi = angle;
            if (i == segments) phi -= TAU;
            if (j == M-1) phi = TAU * ((i - 2*per + segments)%segments) / segments;
            const float s = lerp(middle, edge, t);
            const Vert v = tire.point(phi, s, -depth);
            mesh.add(v.p, v.n, {angle * TYRE_R, s});
            depths.push_back(depth);
        }
        for (int j = 1; j < M-1; ++j) for (int i = 0; i <= segments; ++i) {
            auto& v = mesh.v[idx(i,j)];
            const V a = mesh.v[idx((i+1)%segments,j)].p - mesh.v[idx((i+segments-1)%segments,j)].p;
            const V b = mesh.v[idx(i,j+1)].p - mesh.v[idx(i,j-1)].p;
            V n = unit(::cross(a,b));
            if (len(n) > .5f) v.n = dot(n, v.n) < 0 ? -n : n;
        }
        for (int j = 0; j < M-1; ++j) for (int i = 0; i < segments; ++i) {
            const int a = idx(i,j), d = idx(i,j+1);
            const float avg = .25f * (depths[a-b]+depths[a+1-b]+depths[d-b]+depths[d+1-b]);
            mesh.quad(a, a+1, d+1, d, avg > .0022f ? DIMPLE : TREAD);
        }
    }
}

bool replaceCrown(const Mesh& m, const Tri3& face, bool rear) {
    switch (face.m) {
        case SHOULDER: {
            const float y = (m.v[face.a].p.y + m.v[face.b].p.y + m.v[face.c].p.y)/3;
            return std::abs(y) < seamOf(rear);
        }
        case TREAD: case GRAIN: case CRUMB: case DIMPLE:
        case SCUFF_LIGHT: case SCUFF_DARK: case POLISH: return true;
        default: return false;
    }
}

// A baked, flattened contact patch would orbit the rim. Use an axisymmetric
// loaded envelope instead. Trim the rotating crown to the nominal cambered
// support radius, with a smooth return to zero trim at the metal interface.
void setRadius(Mesh& m, bool rear, bool wet) {
    const float camber = (rear ? 1.8f : 3.4f) * PI/180, c = std::cos(camber), s = std::sin(camber);
    auto support = [&] {
        float max = 0;
        for (const auto& f : m.t) for (int i : {f.a, f.b, f.c}) {
            const V p = m.v[i].p;
            max = std::max(max, c * std::hypot(p.x,p.z) - p.y*s);
        }
        return max;
    };
    auto adjust = [&](float delta) {
        for (auto& v : m.v) {
            const float r = std::hypot(v.p.x, v.p.z);
            if (r <= .181f) continue;
            const float scale = 1 + delta * smoothstep(.181f,.297f,r)/r;
            v.p.x *= scale; v.p.z *= scale;
        }
    };
    if (wet) adjust(.0025f); // 675 mm unloaded, 2.5 mm more nominal compression
    const float trim = (support() - LOADED[rear])/c;
    require(trim > 0 && trim < .020f, "Unexpected unloaded tire profile");
    adjust(-trim);
    require(std::abs(support() - LOADED[rear]) < 2e-6f, "Tire support radius mismatch");
}

void tire(Output& out, Mesh m, const Scene& wheel, Slots slot, const string& name,
          bool rear, int side, bool wet) {
    if (wet) {
        rainPrint(m, rear, side);
        // The two shoulder strips running to the grooves have 8 rows each.
        // Remove the five surface bands between seams. Do not clip individual
        // polygons on the MOULD or SHOULDER seam beads crossing that border.
        const size_t start = (14+6+6)*600, count = (8+8+(rear?18:12)+6+8)*600;
        require(m.t.at(start).m==SHOULDER && m.t.at(start+count-1).m==SHOULDER &&
                m.t.at(start+count).m==SIDEWALL, "Tire surface rows changed");
        m.t.erase(m.t.begin()+start, m.t.begin()+start+count);
        m.t.erase(std::remove_if(m.t.begin(), m.t.end(), [&](const Tri3& f) {
            return f.m != SHOULDER && replaceCrown(m, f, rear);
        }), m.t.end());
        intermediate(m, rear);
    }
    setRadius(m, rear, wet);
    Scene sidewall, marking, crown, channels;
    for (Scene* s : {&sidewall, &marking, &crown, &channels}) {
        s->mats = wheel.mats; s->textures = wheel.textures;
        if (wet) {
            const V green{.035f,.570f,.066f};
            s->mats[slot[MARKING]].color = green;
            s->mats[slot[INNER_RING]].color = green * .55f;
            s->mats[slot[DIMPLE]].color = {.0017f,.0020f,.0021f};
            s->mats[slot[TREAD]].color = {.017f,.018f,.019f};
            s->mats[slot[TREAD]].rough = .30f;
        }
    }
    if (side < 0) for (Vert& v : m.v) { v.p.y = -v.p.y; v.n.y = -v.n.y; }
    for (const Tri3& f : m.t) {
        Scene* target = &sidewall;
        if (f.m == MARKING || f.m == INNER_RING) target = &marking;
        else if (wet) {
            if (f.m == TREAD) target = &crown;
            if (f.m == DIMPLE) target = &channels;
        } else if (replaceCrown(m, f, rear)) target = &crown;
        target->tris.push_back({m.v.at(f.a), m.v.at(side > 0 ? f.b : f.c),
                                m.v.at(side > 0 ? f.c : f.b), slot[f.m]});
    }
    const string layer = wet ? "wet" : "dry";
    out.save(sidewall, name + "/Carcass", layer);
    out.save(marking, name + "/Lettering", layer);
    out.save(crown, name + (wet ? "/DirectionalBlocks" : "/Slick"), layer);
    if (wet) out.save(channels, name + "/WaterChannels", layer);
}

void split(Output& out, const Scene& s, const Slots& slot, const bh::split::Cut& cut, int k) {
    const bool rear = k >= 2; const int side = (k & 1) ? -1 : 1;
    const string name = std::array<string,4>{"FL","FR","RL","RR"}[k];
    const string base = "Corners/"+name+"/", axle = base+"Upright/Axle/", spin = axle+"Spin/";
    const Pose rest{};
    const Corner c(rest, rear, side);
    const V hub = c.car(c.hub.o);
    require(std::abs(hub.z-LOADED[rear]) < 2e-6f, "Hub/pickup radius contract changed");
    const auto& moving = cut.rest.at(k);
    const auto& planted = cut.lift.at(k);
    require(planted.first == moving.first + moving.count, "Unexpected hub/upright order");
    const auto rubber = buildTyre(rear, side);
    const size_t nRotor = buildRotor(rear).t.size(), nUpright = buildUpright(rear).t.size();
    require(moving.count == rubber.t.size() + nRotor, "Rolling range not tire plus rotor");
    for (size_t i=0; i<rubber.t.size(); ++i)
        require(s.tris.at(moving.first+i).mat == slot[rubber.t[i].m], "Tire material order changed");
    tire(out, rubber, s, slot, name, rear, side, false);
    tire(out, rubber, s, slot, name, rear, side, true);

    Parts groups(s);
    size_t i = moving.first + rubber.t.size();
    for (; i<planted.first; ++i) {
        const int mat = s.tris.at(i).mat;
        if (mat == slot[DISC] || mat == slot[DISC_HOLE] || mat == slot[TITANIUM])
            groups.add(spin+"BrakeDisc", i);
        else if (mat == slot[RIM] || mat == slot[RIM_EDGE] || mat == slot[TEAL])
            groups.add(spin+"Rim", i);
        else groups.add(spin+"Hub", i);
    }
    for (size_t j=0; j<nUpright; ++j,++i) {
        const int mat = s.tris.at(i).mat;
        if (mat == slot[CALIPER] || mat == slot[PISTON]) groups.add(axle+"Caliper", i);
        else if (mat == slot[ARM]) groups.add(axle+"UprightHorn", i);
        else groups.add(axle+"BrakeDuct", i);
    }
    std::map<string, V> pivots;
    auto lateral = [&](V a) { a.y *= side; return a; };
    const string linkNames[] = {"UpperForward", "UpperAft", "LowerForward", "LowerAft",
                                  rear ? "Pullrod" : "Pushrod", rear ? "ToeLink" : "TrackRod"};
    size_t which=0;
    for (const auto& l : rear ? REAR_LINKS : FRONT_LINKS) {
        const string path = base+"Links/"+linkNames[which++];
        pivots[path] = lateral(l.in);
        // Reconstruct counts with the original tessellator: polar triangles
        // at a ball tip may collapse, so literal face offsets are unsafe.
        Mesh probe;
        const V end = l.out + V{0,0,c.lift};
        arm(probe,l.in,end,l.chord,l.thick,ARM);
        ball(probe,end,l.joint,TITANIUM);
        for (const auto& f : probe.t) {
            require(s.tris.at(i).mat == slot[f.m], "Arm/ball boundary mismatch");
            groups.add(path, i++);
        }
    }
    const size_t end = planted.first + planted.count;
    if (rear) {
        const string path = base+"Services/Halfshaft";
        pivots[path] = lateral({-3.660f,.090f,.320f});
        while (i < end && s.tris.at(i).mat != slot[HOSE]) {
            const int m = s.tris.at(i).mat;
            require(m == slot[GAITER] || m == slot[STEEL_PART], "Axle boundary mismatch");
            groups.add(path, i++);
        }
    }
    require(i < end && (end-i)%2 == 0, "Brake line and loom not found");
    const size_t each = (end-i)/2;
    for (int h : {0,1}) {
        const string path=base+"Services/"+(h ? "SensorLoom" : "BrakeLine");
        pivots[path] = lateral(rear ? V{-3.560f-.012f*h,.120f,.455f} : V{-.200f-.012f*h,.120f,.512f});
        for (size_t j=0; j<each; ++j) {
            require(s.tris.at(i).mat == slot[HOSE], "Brake line includes non-hose faces");
            groups.add(path,i++);
        }
    }
    require(i == end, "Unclaimed corner faces");
    groups.flush(out, [&](const string& path, Scene& piece) {
        if (path.rfind(axle,0) == 0) {
            // Store in an unsteered, uncambered local axle frame. Camber is
            // applied on Axle and spin ONLY on its child named Spin.
            for (auto& t : piece.tris) for (Vert* v : {&t.a,&t.b,&t.c}) {
                v->p = rot(v->p-hub, {1,0,0}, -side*c.camber);
                v->n = rot(v->n, {1,0,0}, -side*c.camber);
            }
        } else for (auto& t : piece.tris) move(t, -pivots.at(path));
    });
}
} // namespace

void corners(Output& out, int car) {
    const auto& cut = bh::split::wheelCut();
    require(cut.rest.size()==4 && cut.lift.size()==4, "Wheel cut did not find four corners");
    Scene s, indices;
    const auto slot = WHEELS::materials(indices, compoundFor(car));
    if (car == 44) wheels(s, Pose{}); else rivalWheels(s, Pose{}, car);
    require(cut.total == s.tris.size() && s.mats.size() == indices.mats.size(),
            "Wheel topology or slot order disagrees with the motion probe");
    const auto ink = s.mats.at(slot[WHEELS::MARKING]).color;
    require(len(ink - WHEELS::markingColour(compoundFor(car))) < .00001f, "Compound ink mismatch");
    for (int k=0; k<4; ++k) split(out,s,slot,cut,k);
}
} // namespace garage
