#pragma once
#include "spec.h"

// Placement of the powertrain in world space, shared by the geometry generator and the acoustics.
// X points forward, Y up, Z to the right of the car; the origin is the crank axis at the middle throw.
// Engine front-mid, torque tube above the exhaust pipes, transaxle on the rear axle, main muffler behind
// it and one radiator behind each rear wheel, as published.
namespace v10 {

struct P3 { double x, y, z; };

struct Layout {
    double floorY = -0.56;
    double rearAxleX;                 // from the published 2,605 mm wheelbase
    P3 tip[kTips];                    // outlet centres, stacked trio
    P3 snorkel[2];                    // intake mouths, right / left
    P3 plenum, block;
    P3 radiator[2];                   // core centres, right / left
    double radiatorYaw = 0.62;        // cores toe in to face the side scoops, rad
    P3 muffler, subMuffler, oilTank, oilCooler, transaxle;

    explicit Layout(const EngineSpec& s) {
        rearAxleX = 0.45 - 2.605;
        muffler = {rearAxleX - 0.62, -0.02, 0};
        const double tx = muffler.x - 0.14 - s.tipLen;
        tip[0] = {tx, muffler.y + 0.055, 0.052};
        tip[1] = {tx, muffler.y + 0.055, -0.052};
        tip[2] = {tx, muffler.y - 0.040, 0};
        snorkel[0] = {1.05, 0.44, 0.26};
        snorkel[1] = {1.05, 0.44, -0.26};
        plenum = {0, 0.50, 0};
        block = {0, 0.12, 0};
        for (int k = 0; k < 2; ++k) radiator[k] = {rearAxleX - 0.42, 0.10, (k ? -1 : 1) * 0.66};
        subMuffler = {-1.25, -0.10, 0};
        oilTank = {0.42, 0.10, -0.42};
        oilCooler = {0.98, -0.02, 0};
        transaxle = {rearAxleX + 0.02, 0.03, 0};
    }
};

}  // namespace v10
