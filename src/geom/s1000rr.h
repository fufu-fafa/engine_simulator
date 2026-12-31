#pragma once
#include "bike.h"
#include "../core/kinematics.h"

// Where things are in and around the BMW's engine, for all its part families. X points to the right of the bike, Z to the
// rear, and the cylinders lean ahead. The timing chain and the clutch are on the right [P], the alternator and the chain to
// the rear wheel on the left; the sizes are drawn to fit.
namespace geo {

struct S1000rrLines {
    // Primary drive: 46 teeth cut into the outer web of the first crank throw, 76 on the clutch, which so turns against the
    // crank. The gearbox's output shaft lies below and behind the clutch shaft and turns with the wheels again
    static constexpr int kPinion = 46, kClutch = 76;
    Vec3 clutch{0, 0.0460f, 0.1087f}, out{0, -0.0060f, 0.1445f};
    float module;                                           // from the distance between crank and clutch shaft
    float web = 0.0125f, pinHalf;                           // of the crank: thickness of a web, half length of a pin
    float xR, xL;                                           // ends of the crankcase, right and left
    float xPinion, gearW = 0.0062f;                         // middle of the primary gears, half their width
    float xBasket0, xBasket1;                               // the clutch, from its gear outward
    float xChain, xTunnel;                                  // timing chain; the outer end of the shaft it runs in
    float xRotor0, xRotor1, xSprocket;                      // alternator; final chain, on the left
    Vec3 rear{0, -0.0500f, 0.7000f};                        // the big sprocket's axis
    static constexpr float kDrivePitch = 0.015875f;         // a 525 chain, 17 to 45 teeth [P]
    static constexpr int kSmall = 17, kBig = 45;
    static constexpr int kChainTeeth = 19;                  // on the crank; twice as many on either camshaft
    float sumpTop = -0.0560f, sumpBottom = -0.1500f;
    explicit S1000rrLines(const Datums& d) : pinHalf(0.5f * d.rodW + 0.0006f), xR(d.frontX), xL(d.rearX) {
        module = 2 * length(clutch) / float(kPinion + kClutch);
        xPinion = d.throwX(0) + pinHalf + 0.5f * web;
        xBasket0 = xPinion + 0.0120f; xBasket1 = xPinion + 0.0560f;
        xChain = xR + 0.0115f; xTunnel = xR + 0.0235f;
        xRotor0 = xL - 0.0120f; xRotor1 = xL - 0.0460f;
        xSprocket = xL - 0.0120f;
    }
};

}  // namespace geo
