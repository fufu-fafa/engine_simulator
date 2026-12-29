#pragma once
#include "spec.h"

// Placement of the powertrain in world space, shared by the geometry generator and the acoustics.
// Y points up; the origin is the crank axis at the middle of the engine, and X always runs along the crank towards the
// timing chain, so that everything inside the engine is described alike in every car.
//   LFA: X points forward, Z to the right of the car. Engine front-mid, torque tube above the exhaust pipes, transaxle on
//   the rear axle, main muffler behind it and one radiator behind each rear wheel, as published.
//   Civic: the engine lies across the car, timing chain on the right. X points to the right of the car and Z to its rear.
//   Intake manifold and radiator in front, gearbox to the left, exhaust down behind the engine and back under the floor.
namespace v10 {

struct P3 { double x, y, z; };

struct Layout {
    double floorY = -0.56;
    double rearAxleX = 0;             // LFA: from the published 2,605 mm wheelbase
    P3 tip[kMaxTips];                 // outlet centres; a stacked trio on the LFA
    P3 out{-1, 0, 0};                 // the way the exhaust leaves them
    P3 snorkel[2];                    // intake mouths, right / left; the Civic has one
    P3 plenum, block;
    P3 radiator[2];                   // core centres, right / left; the Civic has one
    double radiatorYaw = 0.62;        // LFA: cores toe in to face the side scoops, rad
    P3 muffler, subMuffler, oilTank, oilCooler, transaxle;
    P3 vent;                          // where steam escapes from the coolant tank

    explicit Layout(const EngineSpec& s) {
        if (s.machine == Machine::Civic) {
            muffler = {0.34, -0.28, 3.09};      // behind the rear axle, on the right
            subMuffler = {-0.02, -0.30, 1.55};
            for (P3& t : tip) t = {muffler.x, muffler.y, muffler.z + 0.5 * s.mufLen + (s.pipeLen - s.mufStart - s.mufLen) + s.tipLen};
            out = {0, 0, 1};
            snorkel[0] = snorkel[1] = {-0.585, -0.10, -0.47};
            plenum = {0, 0.14, -0.27};
            block = {0, 0.12, 0};
            radiator[0] = radiator[1] = {0.03, 0.05, -0.55};
            oilTank = {0, -0.13, 0};
            oilCooler = {0.09, 0.02, 0.17};
            transaxle = {-0.38, -0.045, 0.165};  // differential, on the axis of the front wheels
            vent = {-0.62, 0.32, 0.02};
            return;
        }
        rearAxleX = 0.45 - s.wheelbase;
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
        vent = {-0.47, 0.37, 0.345};
    }
};

}  // namespace v10
