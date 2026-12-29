#pragma once
#include "spec.h"

namespace v10 {

class Engine;

// Engine management: drive-by-wire throttles, idle control, fuelling with film compensation and lambda
// feedback, ignition with CA50 and knock feedback, dual VVT-i, intake and muffler flaps, fans, limiter.
struct Ecu {
    // Actuator commands and positions
    double throttleCmd = 0, throttle = 0;       // plate opening, 0..1
    double idleTrim = 0.010, idleTarget = 950;
    double idleLoan = 0;                        // extra plate opening while the clutch drags on the idling engine
    double spark[kCyl]{}, sparkBase = 15, trim[kCyl]{}, knockRetard[kCyl]{};
    double fuelCmd[kCyl]{};                     // kg for the next injection of each cylinder
    double lambdaTarget = 1.0, lambdaTrim[2] = {1, 1}, lambdaMeas[2] = {1, 1};
    double inPhase = 125, exPhase = 125, inTarget = 125, exTarget = 125;   // lobe centres, crank degrees
    double exhaustFlap = 0, intakeFlap = 0;     // 0 closed .. 1 open
    double fanCmd[2] = {0, 0};
    bool fuelCut = false, limiter = false, overrun = false, running = false;
    double load = 0;                            // trapped air relative to a full cylinder
    double torqueCut = 1.0;                     // gearbox and traction intervention
    double airPump = 0;                         // secondary air after a cold start, kg/s per bank
    double sinceStart = 0, crankTime = 0;       // seconds running, seconds on the starter
    double rpmPrev = 0, rpmRate = 0, trend = 0; // rpm, rpm/s, and the same averaged over the firing pulses
    int cranking = 0;

    void step(Engine& e, double dt);
    void onCycle(Engine& e, int cyl);           // after each combustion event
    double plannedFuel(const Engine& e, int cyl) const;
    static double plateArea(double open);       // open-area fraction of a butterfly plate
    static double airMap(double open, double rpm);   // steady trapped air / full cylinder
    double airLearn[kCyl];                      // slow per-cylinder correction of the map
    Ecu() { for (double& a : airLearn) a = 1.0; }
};

}  // namespace v10
