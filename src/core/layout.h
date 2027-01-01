#pragma once
#include "spec.h"

// Placement of the powertrain in world space, shared by the geometry generator and the acoustics.
// Y points up; the origin is the crank axis at the middle of the engine, and X always runs along the crank towards the
// timing chain, so that everything inside the engine is described alike in every car.
//   LFA: X points forward, Z to the right of the car. Engine front-mid, torque tube above the exhaust pipes, transaxle on
//   the rear axle, main muffler behind it and one radiator behind each rear wheel, as published.
//   Miata: laid out like the LFA, X forward and Z to the right. Engine lengthwise behind the front axle, its gearbox behind
//   it, a propeller shaft to the differential between the rear wheels. Intake on the left with the throttle at the front,
//   header down on the right and the exhaust back under the floor, one radiator in the nose.
//   Panigale: the engine lies across the bike as well. X points to its left, Z ahead. Front cylinders lean forward, rear
//   ones back, air box above and between them, exhaust collected behind the sump, one outlet on either side.
//   BMW: across the bike too, but with X to its right and Z to the rear, for its timing chain is on the right. Cylinders lean
//   ahead, throttles and air box behind and above them, exhaust down in front and back under the sump, one outlet on the right.
//   Williams: laid out like the LFA, but behind the driver. The engine carries the gearbox, and that the rear axle; the air box reaches
//   forward to the roll hoop, the headers sweep up and back to an outlet on either side, a radiator stands in each side pod.
namespace v10 {

struct P3 { double x, y, z; };

struct Layout {
    double floorY = -0.56;
    double rearAxleX = 0;             // LFA: from the published 2,605 mm wheelbase
    P3 tip[kMaxTips];                 // outlet centres; a stacked trio on the LFA
    P3 openTip{0, 0, 0};              // motorcycles: mouth of the straight pipe, further back than the silencer's outlets
    P3 raceTip[kMaxTips];             // outlets of the racing exhaust; in the cars they are where the others are
    P3 fork{0, 0, 0};                 // Ducati: where its pipe has forked into two
    P3 out{-1, 0, 0};                 // the way the exhaust leaves them
    P3 snorkel[2];                    // intake mouths, right / left; the Miata has one
    P3 plenum, block;
    P3 radiator[2];                   // core centres, right / left; only the LFA has two
    double radiatorYaw = 0.62;        // LFA: cores toe in to face the side scoops, rad
    P3 muffler, subMuffler, oilTank, oilCooler, transaxle;
    P3 rearDiff{0, 0, 0};             // Miata: differential, on the axis of the rear wheels
    double mufflerDepth = 0, mufflerHeight = 0;      // motorcycles: of the silencer under the engine, which is as wide as the spec says
    P3 vent;                          // where steam escapes from the coolant tank

    bool ownOpenTip = false;
    // Where the gas of outlet k comes out of either exhaust
    P3 outlet(int k, ExhaustFit f) const { return !ownOpenTip || f == ExhaustFit::Stock ? tip[k] : f == ExhaustFit::Race ? raceTip[k] : openTip; }

    explicit Layout(const EngineSpec& s) {
        if (s.machine == Machine::V4r) {
            mufflerHeight = 0.104;
            mufflerDepth = s.mufflerVol / (s.mufflerWidth * mufflerHeight);
            muffler = {0, -0.215, -0.295 - 0.5 * mufflerDepth};      // under the gearbox
            subMuffler = muffler;
            for (int k = 0; k < kMaxTips; ++k) tip[k] = {(k == 1 ? 1 : -1) * 0.38 * s.mufflerWidth, muffler.y + 0.012, muffler.z - 0.5 * mufflerDepth - 0.055};
            ownOpenTip = true;
            openTip = {-0.130, muffler.y + 0.030, muffler.z + 0.5 * mufflerDepth - 0.925 * (s.throughLen + s.openTailLen)};      // as far as its length reaches in a gentle bend
            out = {0, 0.10, -0.995};
            fork = {0, 0.330, -0.590};                                       // under the seat, above where the rear wheel would be
            const double l = s.race.tailLen - 0.0090;                        // what is left of it after a slight bend outward
            for (int k = 0; k < kMaxTips; ++k) raceTip[k] = {(k == 1 ? 1 : -1) * 0.062, fork.y + l * out.y, fork.z + l * out.z};
            for (int k = 0; k < 2; ++k) snorkel[k] = {(k ? 1 : -1) * 0.110, 0.330, 0.640};       // in the nose, right / left
            plenum = {0, 0.400, 0.020};
            block = {0, 0.10, 0};
            radiator[0] = radiator[1] = {0, 0.075, 0.455};
            radiatorYaw = 0;
            oilTank = {0, -0.13, 0};
            oilCooler = {0, -0.150, 0.385};
            transaxle = {0.126, -0.012, -0.221};     // gearbox sprocket
            rearAxleX = 0;
            vent = {-0.160, 0.230, 0.330};
            return;
        }
        if (s.machine == Machine::S1000rr) {
            mufflerHeight = 0.112;
            mufflerDepth = s.mufflerVol / (s.mufflerWidth * mufflerHeight);
            const double front = 0.165;                                      // where it begins
            muffler = {0, -0.215, front + 0.5 * mufflerDepth};               // under the gearbox
            subMuffler = muffler;
            out = {0.22, 0.20, 0.955};                                       // the short silencer on the right, turned outward and up a little
            const double z1 = muffler.z + 0.5 * mufflerDepth, l = s.tipLen - 0.150;      // its pipe bends evenly over the first 150 mm and is straight from there
            for (P3& t : tip) t = {0.42 * s.mufflerWidth + 0.0166 + l * out.x, muffler.y + 0.0150 + l * out.y, z1 + 0.1478 + l * out.z};
            ownOpenTip = true;
            openTip = {0.150, muffler.y + 0.065, 0};
            openTip.z = front + std::sqrt(sqr(0.985 * (s.throughLen + s.openTailLen)) - sqr(openTip.x) - sqr(0.065));
            for (P3& t : raceTip) t = {0.205, muffler.y + 0.115, front + 0.640};           // on the right, higher than the stock one
            for (int k = 0; k < 2; ++k) snorkel[k] = {(k ? -1 : 1) * 0.060, 0.335, -0.660};       // one opening in the nose, parted by the steering head
            plenum = {0, 0.430, 0.040};
            block = {0, 0.10, -0.05};
            radiator[0] = radiator[1] = {0, 0.070, -0.425};
            radiatorYaw = 0;
            oilTank = {0, -0.13, 0};
            oilCooler = {0, -0.150, -0.365};
            transaxle = {-0.200, -0.006, 0.1445};     // gearbox sprocket
            rearAxleX = 0;
            vent = {0.215, 0.230, -0.290};
            return;
        }
        if (s.machine == Machine::Ca2006) {
            rearAxleX = -0.700;                                              // [E] at the far end of the gearbox
            out = {-0.900, 0.436, 0};
            for (int k = 0; k < kMaxTips; ++k) tip[k] = {-0.4110 - (k == 1 ? s.rodWidth : 0.0), 0.2270, (k == 1 ? -1 : 1) * 0.2915};      // the left bank stands that much further back
            snorkel[0] = snorkel[1] = {0.560, 0.545, 0};                      // the roll hoop's mouth
            plenum = {0, 0.330, 0};
            block = {0, 0.08, 0};
            for (int k = 0; k < 2; ++k) radiator[k] = {0.520, 0.020, (k ? -1 : 1) * 0.520};
            radiatorYaw = 0.50;
            muffler = subMuffler = {-0.35, 0.18, 0};                         // there is none
            oilTank = {0.395, 0.120, 0};
            oilCooler = {0.300, -0.115, 0.520};
            transaxle = {rearAxleX, 0.012, 0};
            vent = {0.300, 0.330, -0.330};
            return;
        }
        if (s.machine == Machine::Miata) {
            const double axle = 0.17 - s.wheelbase;                      // [E] the front axle runs under cylinders 1 and 2
            muffler = {axle - 0.445, -0.17, 0.34};                       // behind the rear axle, on the right
            subMuffler = {-1.32, -0.20, 0.10};
            for (P3& t : tip) t = {muffler.x - 0.5 * s.mufLen - (s.pipeLen - s.mufStart - s.mufLen) - s.tipLen, muffler.y, muffler.z};
            snorkel[0] = snorkel[1] = {0.70, 0.0, -0.43};
            plenum = {0, 0.10, -0.24};
            block = {0, 0.12, 0};
            radiator[0] = radiator[1] = {0.57, 0.05, 0.03};
            oilTank = {0, -0.13, 0};
            oilCooler = {0.09, 0.02, 0.17};
            transaxle = {-0.98, -0.012, 0};      // where the gearbox ends and the propeller shaft begins
            rearDiff = {axle, -0.035, 0};
            vent = {0.36, 0.26, 0.36};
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
