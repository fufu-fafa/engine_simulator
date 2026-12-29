#pragma once
#include <array>
#include <string>
#include "../core/engine.h"
#include "../core/layout.h"
#include "sdf.h"

namespace geo {

using v10::EngineSpec;
using v10::kCyl;
using v10::kThrows;

inline Vec3 v3(v10::P3 p) { return {float(p.x), float(p.y), float(p.z)}; }

// Channels of the lumped-temperature row in the live-data texture.
namespace lump {
constexpr int kHead = 0;        // + bank * 8 + throw (front to rear)
constexpr int kBlock = 16;      // + bank * 8 + throw
constexpr int kPiston = 32;     // + cylinder * 2 (doubled so interpolation never mixes neighbours)
constexpr int kExValve = 56;    // + cylinder * 2
constexpr int kLiner = 80;      // + cylinder * 2
constexpr int kHot = 104;       // + 0..23 coolant to the radiators
constexpr int kCold = 136;      // + 0..23 and back
constexpr int kOilTank = 168, kOilGallery = 170, kOilReturn = 172, kPumpIn = 174, kMix = 176, kAmbient = 178, kRadOut = 180 /* + side * 2 */;
constexpr int kCount = 190;
}  // namespace lump

// Every datum the parts need, derived from the spec alone.
struct Datums {
    explicit Datums(const EngineSpec& s);
    float a, B, R, L, pitch, stag, deck, half;        // half bank angle, bore, crank radius, rod, spacing, bank stagger, deck height, half length
    float cylX(int i) const { return float(2 - i / 2) * pitch + (i % 2 ? -0.5f : 0.5f) * stag; }
    // Bank frame: local x along the crank, y up the bores, z outboard. Left-bank frames are turned half round about
    // the bore axis so that they stay right-handed.
    Xform bank(int b) const;
    Xform cyl(int i) const { Xform m = bank(i % 2); m.T.x = cylX(i); return m; }
    // Mirror image frame used for the left-hand castings.
    Xform bankMirror(int b) const;
    // Valves in cylinder coordinates: k = 0/1 intake pair, 2/3 exhaust pair.
    struct Valve { Vec3 seat, axis, tip, out, pivot, cam; };
    Valve valve(int k) const;
    float inAng, exAng, stemLen = 0.104f, finger = 0.040f, padOff = 0.015f, camR = 0.016f, padH = 0.0055f, ratio;
    float roof = 0.0115f;                              // height of the combustion chamber roof above the deck
    Vec3 inFlange, inDir, exFlange, exDir;             // port exits in cylinder coordinates
    float railU = 0.112f;                              // cover joint above the deck
    float frontX, rearX;
};

enum class Anim : uint8_t { Static, Crank, Rod, Piston, Valve, Spring, Finger, Cam, Plate, Fan, Accessory, Chain, Belt, Shaft, HalfShaft, Flap, Engine };

enum Group : int { gBlock, gHeads, gCovers, gFront, gRotating, gValvetrain, gIntake, gExhaust, gCooling, gOil, gDrive, gStand, gFloor, gGroups };

enum class Fit : uint8_t { Always, Stock, Straight };      // which exhaust a part belongs to; the model carries both

struct Part {
    std::string name;
    int mesh = 0;
    Anim anim = Anim::Static;
    int idx = 0, sub = 0;                   // cylinder or side, and valve / instance selector
    int count = 1;                          // instances (chain links)
    uint32_t flags = 0;                     // gfx::DrawFlags
    int cap = -1;                           // section style
    int group = 0;
    Xform rest;                             // static transform, or rest frame of an animated part
    Vec3 explode;                           // direction and distance in exploded view
    float ratio = 1;                        // speed relative to the crank for rotating accessories
    bool hidden = false;                    // fully enclosed by closed castings
    Fit fit = Fit::Always;
    size_t tris = 0;
};

struct ChainLoop { Path path; int links = 0; float pitch = 0; };

struct Assembly {
    std::vector<Mesh> meshes;
    std::vector<Part> parts;
    std::vector<ChainLoop> chains;          // timing chains, one per bank
    std::array<std::vector<Vec3>, kCyl> headers;    // routed primary centrelines
    float headerLen[kCyl]{};                // achieved developed lengths, m
    float headerGap = 0, headerBend = 0, pipeBend = 0, pipeLen = 0, openTail = 0;   // routing quality
    int add(Mesh m) { meshes.push_back(std::move(m)); return int(meshes.size()) - 1; }
    Part& part(const char* name, Mesh m, int group, uint32_t flags = 0, int cap = -1) {
        Part p; p.name = name; p.mesh = add(std::move(m)); p.group = group; p.flags = flags; p.cap = cap; parts.push_back(p); return parts.back();
    }
    size_t tris() const { size_t n = 0; for (auto& p : parts) n += p.tris; return n; }
};

// Section styles, in the order the renderer receives them.
enum Cap : int { cAlu, cHead, cCover, cSteel, cResin, cThin, cCount };

struct BuildContext {
    const EngineSpec& s;
    const v10::Engine& e;                   // for the mapping between pipes and gas cells
    Datums d;
    v10::Layout lay;
    Assembly& a;
    // Binds a sweep parameterised by arc length to the cells of a simulated pipe section.
    std::function<float(const Vertex&)> cells(int pipe, float sFrom, float sTo, float pipeFrom, float pipeTo) const;
};

void buildBlock(BuildContext& c);
void buildRotating(BuildContext& c);
void buildIntake(BuildContext& c);
float airCleanerBase(const BuildContext& c);      // height of the underside of the air cleaners, for the stand
void buildExhaust(BuildContext& c);
void buildSystems(BuildContext& c);

// Generates the whole machine. progress receives 0..1 and a short description of the current step.
Assembly buildAssembly(const EngineSpec& s, const v10::Engine& e, const std::function<void(float, const char*)>& progress = nullptr);

}  // namespace geo
