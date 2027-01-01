#pragma once
#include <array>
#include <string>
#include "../core/engine.h"
#include "../core/layout.h"
#include "sdf.h"

namespace geo {

using v10::EngineSpec;
using v10::Machine;
using v10::kMaxCyl;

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
    int cylinders, banks, throws;
    float a, B, R, L, pitch, stag, deck, half;        // half bank angle, bore, crank radius, rod, spacing, bank stagger (0 in line), deck height, half length
    float rodW, mid;                                  // big-end width; the throw in the middle, counted from the front
    float throwX(int t) const { return (mid - float(t)) * pitch; }
    float mainX(int j) const { return (mid + 0.5f - float(j)) * pitch; }      // main bearing j = 0 .. throws
    float cylX(int i) const { return throwX(i / banks) + (i % 2 ? -0.5f : 0.5f) * stag; }
    // Bank frame: local x along the crank, y up the bores, z outboard. Left-bank frames are turned half round about
    // the bore axis so that they stay right-handed.
    Xform bank(int b) const;
    Xform cyl(int i) const { Xform m = bank(i % banks); m.T.x = cylX(i); return m; }
    // Mirror image frame used for the left-hand castings.
    Xform bankMirror(int b) const;
    // Valves in cylinder coordinates: k = 0/1 intake pair, 2/3 exhaust pair. A lever pushes each one open: on the LFA a
    // finger that pivots outboard of the valve, on the K24 a rocker on a shaft near the spark plugs. out points from the
    // valve towards the pivot, pad is where the cam presses. The Ducati has fingers like the LFA's to open the valves, and
    // no springs: a second rocker with a fork under the valve's collar follows a lobe of its own and pulls the valve shut.
    // The BMW has fingers like the LFA's too, and two lobes side by side for every intake valve. The Cosworth has them as well, and
    // its valves also lean apart along the crank, as if set on a sphere.
    struct Valve { Vec3 seat, axis, tip, out, pivot, cam; };
    Valve valve(int k) const;
    bool rockers = false, desmo = false;
    // Closing rocker, seen from its pivot: along the valve and towards it
    struct Closer { float armY = 0, armZ = 0, padY = 0, padZ = 0, padR = 0; } closer;      // fork under the collar; pad on the lobe
    Vec3 closerPivot(const Valve& v) const { return v.tip - v.out * closer.armZ - v.axis * 0.0020f; }
    float closerAngle(float lift) const {              // how far it has turned when the valve is open that far
        const float r = std::hypot(closer.armZ, closer.armY);
        return std::atan2(closer.armY, closer.armZ) + std::asin(clampf((lift - closer.armY) / r, -1, 1));
    }
    float inAng, exAng, stemLen = 0.104f, finger = 0.040f, padOff = 0.015f, camR = 0.016f, padH = 0.0055f, ratio;
    float roof = 0.0115f;                              // height of the combustion chamber roof above the deck
    Vec3 inFlange, inDir, exFlange, exDir;             // port exits in cylinder coordinates
    float railU = 0.112f;                              // cover joint above the deck
    float frontX, rearX;
    float springAt = 0.0578f, springLen = 0.0347f;     // valve springs: seat, metres up the stem from the valve's face, and length with the valve shut
    float splay = 0;                                   // how far each valve leans away from its twin along the crank, rad
    float slide = 0;                                   // ShiftCam: how far its sleeves move along the shaft, which is how far a valve's two lobes are apart
    bool turned = false;                               // the exhaust side is at -Z, not at +Z: the one bank stands as a left-hand one would
    float camEnd = 0.011f;                             // the last cam bearings sit this far inside the ends of the head
};

enum class Anim : uint8_t { Static, Crank, Rod, Piston, Valve, Spring, Finger, HighRocker, Closer, Cam, Sleeve, Plate, Horn, Fan, Accessory, Chain, Belt, Shaft, HalfShaft, Flap, Engine, ClutchHub, Output, Propeller };

enum Group : int { gBlock, gHeads, gCovers, gFront, gRotating, gValvetrain, gIntake, gExhaust, gCooling, gOil, gDrive, gStand, gFloor, gGroups };

// Which exhausts a part belongs to; the model carries all of them. A bit for each v10::ExhaustFit behind the headers the engine was
// sold with, and three more for the same behind headers made to match. Whoever draws an exhaust need not care which headers it hangs on
enum class Fit : uint8_t { Stock = 1 | 8, Race = 2 | 16, Straight = 4 | 32, Silenced = Stock | Race, Modified = Race | Straight, Always = 63 };
inline bool fits(Fit f, v10::ExhaustFit e, bool matched) { return int(f) >> (int(e) + (matched ? 3 : 0)) & 1; }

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
    bool onEngine = false;                  // shakes with the engine although its group does not
    Fit fit = Fit::Always;
    size_t tris = 0;
};

struct ChainLoop {
    Path path; int links = 0; float pitch = 0;
    float teeth = 23;                       // links that pass for every turn of the crank; 0: this one goes to the rear wheel,
    float sprocket = 0;                     // and so many pass for every turn of the gearbox's output shaft, negative: against the path
};

// How well one set of headers and the exhausts behind it could be laid out
struct Routing {
    std::array<std::vector<Vec3>, kMaxCyl> headers; // routed primary centrelines
    float headerLen[kMaxCyl]{};             // achieved developed lengths, m
    float headerGap = 0, headerBend = 0, pipeBend = 0, pipeLen = 0, openTail = 0, secondaryLen = 0, raceTail = 0, raceLink = 0;   // routing quality
    float bendMargin = 1e9f, selfGap = 1e9f;        // motorcycles: the worst of all its exhaust tubes, see router.h
};

struct Assembly : Routing {                 // of the headers the engine was sold with
    Routing matched[3];                     // of those made for each exhaust
    std::vector<Mesh> meshes;
    std::vector<Part> parts;
    std::vector<ChainLoop> chains;          // timing chains, one per bank; and on the motorcycles the one to the rear wheel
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

void buildRotating(BuildContext& c);              // crank, rods, pistons, valve gear, cams, chains: any engine
void buildBlock(BuildContext& c);                 // LFA
void buildIntake(BuildContext& c);
float airCleanerBase(const BuildContext& c);      // height of the underside of the air cleaners, for the stand
void buildExhaust(BuildContext& c);
void buildSystems(BuildContext& c);
void buildMiataBlock(BuildContext& c);
void buildMiataIntake(BuildContext& c);
void buildMiataExhaust(BuildContext& c);
void buildMiataSystems(BuildContext& c);
void buildV4rRotating(BuildContext& c);
void buildV4rBlock(BuildContext& c);
void buildV4rExhaust(BuildContext& c);
void buildV4rSystems(BuildContext& c);
void buildBikeIntake(BuildContext& c);            // both motorcycles
void buildS1000rrRotating(BuildContext& c);
void buildS1000rrBlock(BuildContext& c);
void buildS1000rrExhaust(BuildContext& c);
void buildS1000rrSystems(BuildContext& c);
void buildCa2006Rotating(BuildContext& c);
void buildCa2006Block(BuildContext& c);
void buildCa2006Intake(BuildContext& c);
void buildCa2006Exhaust(BuildContext& c);
void buildCa2006Systems(BuildContext& c);
void floorPart(BuildContext& c);                  // what everything stands on

// The engine s with the headers made for exhaust f. It serves as a map of its pipes only: they have their own lengths, but the cells
// of those of ref, an engine s as it was sold, so that one picture of the gas fits every set of headers
std::unique_ptr<v10::Engine> matchedPipes(const EngineSpec& s, const v10::Engine& ref, v10::ExhaustFit f);

// Generates the whole machine. progress receives 0..1 and a short description of the current step.
Assembly buildAssembly(const EngineSpec& s, const v10::Engine& e, const std::function<void(float, const char*)>& progress = nullptr);

}  // namespace geo
