#pragma once
// Onboard racing sound: procedural layers, plus engine and gearbox layers read from openly licensed
// recordings (assets/CREDITS.md). No broadcast audio, no speech, no recording of this car.
#include "dsp.h"
#include <array>
#include <string>

namespace apexsound {
constexpr double kLap = 96.015;    // s, timed lap
constexpr double kPre = 1.0;       // s rendered before the line so every state is settled at t=0
constexpr double kPost = 0.5;
constexpr int kCtl = 4000;         // control rate, Hz

struct Ctl { // one control tick
    float rpm, v, thr, brake, ax, ay, load, cut, retard, spin, drs;
    double s;                      // distance travelled, m
    int gear;
    float blip = 0;                // 0-1 rev-match burst of a downshift
    float limit = 0;               // 0-1 rev limiter dropping cylinders
};
struct Shift { double t; int from, to; };
struct Click { double t; bool up, press; }; // paddle passing half travel
struct Zone {
    std::string id;
    enum Kind { Deck, Truss, Tunnel } kind;
    double x, y, heading, length, width, height;
    double openRight = 0, openLeft = 0, pierGap = 0, pierWidth = 0, pierWidthLeft = 0, pierFirst = 0, farWall = 0; // m; open... = column line to the back wall of a side bay, 0 = solid side
    double t, s, miss;             // solved: time, distance and lateral miss of closest pass
};
struct Bump { double s; float left, right; }; // road feature drawn in the picture: distance at the front axle, blow at each side
struct Observed { double t, v, rpm, thr; int reported, gear, brake, drs; };
// Pose stream from the picture solver. When present it owns every in-lap signal: rpm, gear,
// speed, pedals, paddles and position. The feed then only covers the pre-roll and tail.
struct ExtPose { double t, x, y, v, rpm, thr, brake, ax, ay, drs, paddleUp, paddleDown; int gear; };

struct Timeline {
    double t0 = -kPre;
    std::vector<Ctl> c;
    std::vector<Shift> shifts;
    std::vector<Click> clicks;
    std::vector<Zone> zones;
    std::vector<Bump> road;        // in order of distance; empty without the picture solver
    std::vector<Observed> obs;
    bool external = false;
    double deployed = 0;           // MJ already used by the crank motor at t0
    double t(size_t i) const { return t0 + double(i) / kCtl; }
    size_t samples() const { return (c.size() - 1) * size_t(kRate / kCtl); }
    Ctl at(double time) const;
};
// Part of a lap for quick previews. Levels match the lap; noise detail differs from the full render.
Timeline slice(const Timeline&, double from, double to);
double deployShare(const Ctl&); // 0-1 of full crank-motor drive
// Structures marked visible=0 have no model in the picture and stay silent unless hidden=true.
Timeline buildTimeline(const std::string& dataDir, const std::string& zoneFile, const std::vector<ExtPose>& ext = {}, bool hidden = false);

struct PowerOut { Buf exhaust, intake, block, turbo, ers, gears; };
// clean=true removes noise and cycle-to-cycle variation; used to measure aliasing.
PowerOut renderPower(const Timeline&, uint64_t seed, bool clean = false);
Buf renderImpacts(const Timeline&, uint64_t seed); // gear-change blows

struct Stereo { Buf l, r; void resize(size_t n) { l.assign(n, 0.f); r.assign(n, 0.f); } };
Stereo renderSampledEngine(const Timeline&, const std::string& dir, uint64_t seed);
Stereo renderSampledImpacts(const Timeline&, const std::string& dir, uint64_t seed);
enum class BodyPath { Outside, Airbox, Structure };
struct BodyResponse { Buf l, r; };
BodyResponse makeBody(BodyPath, uint64_t seed);
Stereo through(const Buf&, const BodyResponse&);
Stereo renderPaddles(const Timeline&, uint64_t seed);
struct ChassisOut { Stereo wind, tyres, scrub; Buf brakes, body; };
ChassisOut renderChassis(const Timeline&, uint64_t seed);

struct SpaceOut { Stereo walls, overhead, underpass; };
SpaceOut renderSpace(const Timeline&, const Buf& dry, uint64_t seed);

enum Stem { ENGINE, TURBO_ERS, DRIVELINE, PADDLES, WIND, TYRES_BRAKES, SPACE, STEMS };
extern const char* const kStemNames[STEMS];
struct Mix {
    std::array<Stereo, STEMS> stems;   // sum of stems == pre-limiter mix
    Stereo master;
    double gainDb = 0, lapGainDb = 0, lufs = 0, truePeakDb = 0, maxReductionDb = 0, limitedPct = 0;
};
// normalise=false applies the stored lap gain, so a slice keeps its place in the lap's dynamics.
Mix renderMix(const Timeline&, uint64_t seed, double targetLufs, double ceilingDb, double paddleDb = 0, bool normalise = true, const std::string& recordings = "assets"); // empty = all procedural

double loudness(const Stereo&, size_t from, size_t count); // BS.1770 gated integrated
double truePeak(const Stereo&, size_t from, size_t count); // linear, 4x oversampled
void writeWav24(const std::string& path, const Stereo&, size_t from, size_t count, size_t fade, uint64_t seed);
void writeWavF32(const std::string& path, const Stereo&, size_t from, size_t count);
} // namespace apexsound
