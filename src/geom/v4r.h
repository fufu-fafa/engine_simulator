#pragma once
#include "assembly.h"
#include "../core/kinematics.h"

// Where things are in and around the Desmosedici Stradale R, for all its part families. X points to the left of the
// bike, Z ahead. The primary drive and the front bank's timing chain are on the right, the rear bank's chain and the
// alternator on the left, as Ducati describes them; the sizes are drawn to fit.
namespace geo {

struct V4rLines {
    // Primary drive: crank, idler and clutch gear, straight cut, 1 to 1.80. The idler makes up for the crank turning
    // backwards. Behind the clutch shaft lies the gearbox's output shaft with the sprocket for the rear wheel
    static constexpr int kPinion = 30, kIdler = 34, kClutch = 54;
    static constexpr float kModule = 0.0023f;
    Vec3 idler{0, -0.0180f, -0.0714f}, clutch{0, 0.0220f, -0.1644f}, out{0, -0.0120f, -0.2209f};
    float gearW = 0.0085f;                                  // half width of the primary gears
    float xR, xL;                                           // ends of the crankcase, right and left
    float camGear, chainAt;                                 // outward from either end: middle of the camshaft gears, of the timing chain
    float xPinion, xBasket0, xBasket1;                      // middle of the primary gears; the dry clutch from its inner to its outer end
    float xRotor0, xRotor1;                                 // alternator
    float xSprocket;                                        // of the final chain, on the left
    Vec3 rear{0, -0.0650f, -0.7050f};                       // the big sprocket's axis
    static constexpr float kDrivePitch = 0.015875f;         // a 520 chain, 15 to 42 teeth
    static constexpr int kSmall = 15, kBig = 42;
    float sumpTop = -0.0560f, sumpBottom = -0.1480f;
    explicit V4rLines(const Datums& d) : xR(d.rearX), xL(d.frontX) {
        camGear = 0.0060f; chainAt = 0.0165f;
        xPinion = xR - 0.0340f; xBasket0 = xR - 0.0510f; xBasket1 = xR - 0.1080f;
        xRotor0 = xL + 0.0300f; xRotor1 = xL + 0.0680f;
        xSprocket = xL + 0.0120f;
    }
    // The end of bank b that its timing chain is on, and the way out from there
    float end(int b) const { return b ? xL : xR; }
    static float away(int b) { return b ? 1.0f : -1.0f; }
    static bool chainDrives(int b, int exhaust) { return b ? exhaust != 0 : exhaust == 0; }      // front: the intake cam; rear: the exhaust cam
};

// Outlines given as (y, z), extruded along +X
inline const Xform kAlongX{{0, 1, 0}, {0, 0, 1}, {1, 0, 0}, {}};
std::vector<Vec2> spur(int teeth, float module, float phase);                       // straight-cut gear with a tooth at the angle phase
float meshPhase(int teethA, float phaseA, int teethB, Vec2 a, Vec2 b);              // phase of gear B at b that lets it mesh with A at a
// Outline of a closing lobe in the camshaft's own frame, at theta = 0, as (y, z): wherever the closing rocker's pad has to be
// for the opening lobe to have its way, the lobe reaches just up to it. at: shaft angle of full lift; turn: 1 or -1, its sense
std::vector<Vec2> closingOutline(const Datums& d, const v10::CamProfile& cam, bool exhaust, const Xform& bank, float at, float turn);

}  // namespace geo
