// Export the actual procedural show car and the three number-specific rivals.
// Include the two translation units so that the split can follow the original
// piece-to-donor and skin index tables without changing their public API.
#include "parts.h"
#include "pilot.cpp"
#include "rival.cpp"

namespace aerokit {
const std::vector<Tri>& fixedParts();
const std::vector<Tri>& flapParts();
}
namespace garage {
namespace {
using std::string;

// This is only a hierarchy split for editing. No vertices are cropped from
// the shells and the livery functions still run in their native coordinates.
const char* panel(V p) {
    if (p.x > -.02f) return "Body/Nose";
    if (p.x > -1.22f) return "Body/SurvivalCell";
    if (p.x < -3.79f) return "Body/CrashBox";
    if (p.z > .795f && p.x > -2.23f) return "Body/Airbox";
    if (std::abs(p.y) > .337f) return p.y > 0 ? "Body/LeftPod" : "Body/RightPod";
    if (p.z > .616f && std::abs(p.y) < .028f) return "Body/EngineBlade";
    return "Body/EngineCover";
}

// Match all the turbine and wastegate vertices against buildTail(), including
// the dark inner walls and rolled lips. This never selects crash-box geometry.
struct Exhaust {
    static constexpr size_t turbine = 48*72*2 + 4*48, waste = 30*40*2;
    size_t first;
    Exhaust(const Scene& s, size_t shell, int car) {
        Scene ref = tailProbe();
        auto placed = [&](V p) { return car == 44 ? p : rivalcar::shape(p); };
        auto same = [&](const Tri& a, const Tri& b) {
            return len(placed(a.a.p)-b.a.p) < 2e-6f && len(placed(a.b.p)-b.b.p) < 2e-6f &&
                   len(placed(a.c.p)-b.c.p) < 2e-6f;
        };
        first = 0;
        while (first < shell && !same(ref.tris[0],s.tris[first])) ++first;
        require(first + turbine + 2*waste < shell, "Tailpipe missing from body assembly");
        for (size_t i=0; i<turbine+2*waste; ++i)
            require(same(ref.tris.at(i),s.tris.at(first+i)), "Tailpipe range changed");
    }
    const char* path(size_t index) const {
        if (index < first || index >= first + turbine + 2*waste) return nullptr;
        if (index < first + turbine) return "Body/Exhausts/Main";
        return index < first + turbine + waste ? "Body/Exhausts/WastegateL" : "Body/Exhausts/WastegateR";
    }
};

const char* wing(size_t i, V p, int car) {
    using namespace aero_parts;
    static const size_t fixed = aerokit::fixedParts().size();
    static const size_t last = fixed + aerokit::flapParts().size();
    // This includes both sides of the livery, the gurney, eye and brackets.
    // The two-piece actuator is separate: its base stays fixed to the mast.
    if (i >= fixed) return i < last ? "Aero/Rear/Flap" : "Aero/Rear/Actuator";
    switch (of(i)) {
        case FRONT_MAIN: return "Aero/Front/MainPlane";
        case FRONT_FLAP: return "Aero/Front/Flaps";
        case FRONT_NEUTRAL: return "Aero/Front/Neutral";
        case FRONT_PLATE: return p.y > 0 ? "Aero/Front/PlateL" : "Aero/Front/PlateR";
        case FRONT_PYLON: return "Aero/Front/Pylons";
        case REAR_MAIN: return "Aero/Rear/MainPlane";
        case REAR_PLATE: return p.y > 0 ? "Aero/Rear/PlateL" : "Aero/Rear/PlateR";
        case REAR_MOUNT: return "Aero/Rear/Mast";
        case T_WING: return "Aero/Rear/TWing";
        case FLOOR: return "Aero/Floor";
        case DIFFUSER: return "Aero/Diffuser";
        case BARGEBOARD: return p.y > 0 ? "Aero/BoardsL" : "Aero/BoardsR";
        case OVERLAY: return p.x > 0 ? "Aero/Front/Graphics" : "Aero/Rear/Graphics";
        default:
            if (p.x > .19f && p.x < .799f && std::abs(p.y) < .23f && p.z > .11f)
                return car == 14 ? nullptr : "Aero/Front/Cape";
            return p.x > 0 ? "Aero/Front/Cascades" : "Aero/Rear/Hardware";
    }
}

const char* cabin(size_t i, V p) {
    using namespace cockpit_parts;
    if (i >= fixed().size()) return "Cockpit/Steering/Controls";
    switch (of(i)) {
        case COLUMN_COWL: return "Cockpit/Column";
        case HALO_HOOP: return "Cockpit/Halo/Hoop";
        case HALO_POST: return "Cockpit/Halo/Front";
        case HALO_REAR_LEG: return "Cockpit/Halo/Legs";
        case HALO_FITTING: return "Cockpit/Halo/Fittings";
        case MIRROR_SHELL: case MIRROR_GLASS: case MIRROR_TRIM: case MIRROR_MOUNT:
            return p.y > 0 ? "Cockpit/MirrorL" : "Cockpit/MirrorR";
        case OWN_PRINT: return "Cockpit/Graphics";
        default: return "Cockpit/SeatAndCoaming";
    }
}

struct PilotRanges {
    size_t helmet, glove, cloth, hands;
    V S[2], W[2];
    PilotRanges(Output& output, size_t total) {
        const auto& data = pilotrig::assets();
        helmet = data.helmet.f.size();
        glove = data.glove.f.size();
        Scene dummy;
        int ids[pilotrig::ROLES] = {};
        pilotrig::Sink sink{dummy, ids};
        pilotrig::sleeve(sink, pilotrig::solve({}, 1), 1);
        cloth = dummy.tris.size();
        require(total > helmet + 2 * (glove + cloth), "Driver topology changed");
        hands = total - 2 * (glove + cloth);
        for (int i : {0, 1}) {
            const auto arm = pilotrig::solve({}, i == 0 ? 1 : -1).arm;
            S[i] = arm.S + V{stage::CABIN_SHIFT, 0, 0};
            W[i] = arm.W + V{stage::CABIN_SHIFT, 0, 0};
            output.arm(i == 0 ? "SleeveL" : "SleeveR", S[i] + ORIGIN, W[i] + ORIGIN);
        }
    }
    const char* name(size_t i, const Mat& m) const {
        if (i < helmet) {
            if (m.finish == PLAIN && m.rough < .04f && m.metal > .99f)
                return "Cockpit/Helmet/Visor";
            return "Cockpit/Helmet/Shell";
        }
        if (i < hands) return "Cockpit/HarnessAndSuit";
        const bool left = i < hands + glove + cloth;
        if ((i - hands) % (glove + cloth) < glove)
            return left ? "Cockpit/Steering/GloveL" : "Cockpit/Steering/GloveR";
        return left ? "Cockpit/SleeveL" : "Cockpit/SleeveR";
    }
};

// McLaren's shared-season donor includes the later nose channels also used
// on the VJM11. Locate only the extra lofted channels in the appended detail
// pass, retaining the continuous underlying thumb nose and all of its print.
std::vector<char> earlyNose(const rivalcar::Store& o) {
    std::vector<char> omit(o.fixed.size(), 0);
    auto m = rivalcar::look(14);
    require(m.form.eyelets, "McLaren donor changed: review the early nose override");
    Scene extras, painted;
    // The dummy spine affects only the painted fin; it is never exported.
    rivalcar::buildParts(extras, m, [](float) { return .63f; }, painted);
    require(!extras.tris.empty(), "McLaren accessory pass is missing");
    const auto same = [](const Tri& a, const Tri& b) {
        return len(a.a.p-b.a.p) < 1e-6f && len(a.b.p-b.b.p) < 1e-6f && len(a.c.p-b.c.p) < 1e-6f;
    };
    auto first = std::find_if(o.fixed.begin(), o.fixed.end(), [&](const Tri& t) {
        return same(t, extras.tris.front());
    });
    const size_t start = size_t(first - o.fixed.begin());
    require(start + extras.tris.size() < o.fixed.size(), "Cannot locate McLaren accessory range");
    int inside = 0, outside = 0;
    for (size_t i = 0; i < extras.tris.size(); ++i) {
        require(same(o.fixed[start+i], extras.tris[i]), "McLaren accessory order changed");
        // Every other part of this pass lies behind the front axle.
        if (mid(extras.tris[i]).x > 0) { omit[start+i] = 1; ++inside; }
    }
    // Painted pass = fin first, followed only by the two duct skins.
    for (size_t end = o.fixed.size(); end > 0 && mid(o.fixed[end-1]).x > 0; --end) {
        omit[end-1] = 1; ++outside;
    }
    require(inside > 1000 && outside > 1000, "McLaren duct removal not confirmed");
    std::cout << "Early nose: excluded later apertures " << inside << "+" << outside << std::endl;
    return omit;
}

void pylonVanes(Output& output) {
    Scene s;
    const int carbon = s.mat({.010f,.011f,.012f}, .21f, 0, CARBON, .73f, {}, -2);
    const int paint = s.mat(rgb(0xFF8000), .28f, .07f, PAINT, 1);
    // Three aft extensions behind each original slotted pair. Deliberate
    // free space between successive curved vanes, not painted black slots.
    for (float side : {-1.f, 1.f}) for (int j = 0; j < 3; ++j) {
        const float x = .852f - .083f * j, y = side * (.084f + .006f * j);
        const float z = .285f + .019f * j;
        rivalcar::foil(s, {{x, y, .105f}, {x - .048f, y+.004f*side, .170f},
                           {x-.103f, y+.007f*side, .226f}, {x-.160f, y+.009f*side, z}},
                       {-.071f,0,0}, {0,side,0}, .0078f, .024f, j == 2 ? carbon : paint);
    }
    for (auto& t : s.tris) move(t, ORIGIN);
    output.save(s, "Aero/Front/SlottedExtensions");
}

void mirrorArches(Output& output) {
    Scene s;
    const int carbon = s.mat({.010f,.011f,.012f}, .21f, 0, CARBON, .73f, {}, -2);
    for (float side : {-1.f, 1.f}) {
        // Inboard arm, following the cabin skin to the shell. The other two
        // fins from the sidepod already exist in rivalcar::buildParts.
        rivalcar::foil(s,{{-1.470f,side*.2215f,.595f},{-1.454f,side*.232f,.636f},
                          {-1.442f,side*.245f,.689f},{-1.447f,side*.273f,.725f},
                          {-1.426f,side*.326f,.728f},{-1.433f,side*.374f,.746f},
                          {-1.478f,side*.409f,.773f}},
                       {-.049f,0,-.002f},{0,-side,1},.0056f,.008f,carbon,
                       [](float t) { return 1.25f-.65f*t; });
    }
    for (auto& t : s.tris) move(t, ORIGIN+V{stage::CABIN_SHIFT,0,0});
    output.save(s,"Cockpit/MirrorArches");
}
} // namespace

void core(Output& out, int car) {
    Scene scene;
    Pose p{};
    const rivalcar::Store* rival = nullptr;
    size_t shell, flight, printed = 0, cabinCount, pilotCount;
    if (car == 44) {
        p.gear = 8; p.rpm = 10850; p.throttle = 1;
        scene.tris.reserve(5500000);
        body(scene, p); shell = scene.tris.size();
        aero(scene, p); flight = scene.tris.size() - shell;
        cockpit(scene, p); cabinCount = scene.tris.size() - flight - shell;
        { driver_head::HeroSeat height; pilot(scene, p); }
        stage::seat(scene, shell + flight);
        pilotCount = scene.tris.size() - shell - flight - cabinCount;
    } else {
        rivalCore(scene, p, car);
        rival = &rivalcar::store(car);
        shell = rival->fixed.size(); flight = rival->wing.size();
        printed = rival->cabin.size(); cabinCount = rival->cockpitMat.size();
        pilotCount = rival->kitTris;
    }
    const auto omit = car == 14 ? earlyNose(*rival) : std::vector<char>();
    const Exhaust exhaust(scene,shell,car);
    const PilotRanges driver(out, pilotCount);
    Parts parts(scene);
    size_t i = 0;
    for (; i < shell; ++i) {
        if (!omit.empty() && omit[i]) continue;
        const auto& t = scene.tris[i];
        const V p = mid(t);
        const Mat& m = scene.mats.at(t.mat);
        if (const char* pipe = exhaust.path(i)) parts.add(pipe,i);
        else if (car == 44 && bh::raisedPaint(m)) {
            parts.add(bh::numberPaint(m) ? "Body/Number44" : "Body/RaisedLetters", i);
        } else parts.add(panel(p), i);
    }
    for (size_t j = 0; j < flight; ++j, ++i) {
        const size_t base = rival ? size_t(rival->wing[j].src) : j;
        const char* path = wing(base, mid(scene.tris[i]), car);
        if (path) parts.add(path, i);
    }
    for (size_t j = 0; j < printed; ++j, ++i) {
        const V p = mid(scene.tris[i]);
        parts.add(std::abs(p.y) < .39f ? "Cockpit/Halo/Printed" :
                  p.y > 0 ? "Cockpit/MirrorL" : "Cockpit/MirrorR", i);
    }
    for (size_t j = 0; j < cabinCount; ++j) {
        if (rival && rival->cockpitMat[j] == rivalcar::SKIP) continue;
        parts.add(cabin(j, mid(scene.tris[i])), i); ++i;
    }
    auto addDriver = [&](size_t j) {
        parts.add(driver.name(j, scene.mats.at(scene.tris.at(i).mat)), i);
        ++i;
    };
    for (size_t j = 0; j < pilotCount; ++j) {
        if (rival && rival->kitMat[j] == rivalcar::SKIP) continue;
        addDriver(j);
    }
    if (rival) {
        for (const auto& piece : rival->kit) addDriver(size_t(piece.src));
        for (const auto& piece : rival->glove) addDriver(size_t(piece.src));
    }
    require(i == scene.tris.size(), "Assembly ranges do not cover original source");
    for (const auto path : {"Aero/Rear/Flap", "Aero/Rear/Actuator", "Cockpit/Steering/Controls",
                            "Cockpit/Helmet/Visor", "Cockpit/SleeveL", "Cockpit/SleeveR"})
        require(!parts.ids[path].empty(), string("Missing part ") + path);
    parts.flush(out, [&](const string& path, Scene& s) {
        V delta = ORIGIN;
        if (car == 27 && path == "Body/Exhausts/Main") {
            const V pivot{-3.785f,0,.488f};
            const float raise = PI/36 - std::atan(.04f);
            for (auto& t : s.tris) for (Vert* v : {&t.a,&t.b,&t.c}) {
                v->p = pivot + rot(v->p-pivot,{0,1,0},raise);
                v->n = rot(v->n,{0,1,0},raise);
            }
        }
        if (path == "Aero/Rear/Flap") delta = -HINGE;
        if (path == "Aero/Rear/Actuator") delta = -JACK;
        if (path.rfind("Cockpit/Steering/", 0) == 0) delta = -COLUMN;
        if (path == "Cockpit/SleeveL") delta = -driver.S[0];
        if (path == "Cockpit/SleeveR") delta = -driver.S[1];
        for (auto& t : s.tris) move(t, delta);
        // Anonymous, unbranded cockpit insert. Retain every vent, seal, pin
        // and latch but no portrait, named pilot or distinctive helmet paint.
        if (path == "Cockpit/Helmet/Shell") {
            for (auto& m : s.mats) if (m.finish == PAINT) {
                m.color = {.46f, .48f, .50f}; m.rough = .255f; m.metal = .2f;
                m.tex = -2; m.emit = {}; m.coat = .82f;
            }
        }
        if (path == "Cockpit/Helmet/Visor") for (auto& m : s.mats) {
            m.finish = PLAIN; m.color = {.024f,.046f,.066f}; m.metal = 1;
            m.coat = 1; m.rough = .085f; m.tex = -2; m.emit = {};
        }
    });
    if (car == 14) pylonVanes(out);
    if (car == 31) mirrorArches(out);
    std::cout << "Body core " << scene.tris.size() << " source faces, " << out.fixed
              << " export faces after event configuration" << std::endl;
}
} // namespace garage
