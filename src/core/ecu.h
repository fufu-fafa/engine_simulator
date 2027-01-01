#pragma once
#include "spec.h"

namespace v10 {

class Engine;

// Engine management: drive-by-wire throttles, idle control, fuelling with film compensation and lambda
// feedback, ignition with CA50 and knock feedback, variable cam timing, VTEC, intake and muffler flaps, fans, limiter.
struct Ecu {
    // Actuator commands and positions
    double throttleCmd = 0, throttle = 0;       // plate opening, 0..1
    double idleTrim = 0.010, idleTarget = 950;
    double idleLoan = 0;                        // extra plate opening while the clutch drags on the idling engine
    double shutFor = 0;                         // s since the driver has let go of the throttle
    double spark[kMaxCyl]{}, sparkBase = 15, trim[kMaxCyl]{}, knockRetard[kMaxCyl]{};
    double fuelCmd[kMaxCyl]{};                     // kg for the next injection of each cylinder
    double lambdaTarget = 1.0, lambdaTrim[2] = {1, 1}, lambdaMeas[2] = {1, 1};
    double inPhase = 125, exPhase = 125, inTarget = 125, exTarget = 125;   // lobe centres, crank degrees
    double exhaustFlap = 0, intakeFlap = 0;     // 0 closed .. 1 open
    bool vtec = false;                          // oil pressure on the pins that bring in the big lobes
    double manifold = 1, manifoldRate = 0;      // mean pressure in the plenum over ambient, and its change per second
    double fanCmd[2] = {0, 0};
    bool sparkCut = false;                      // no ignition for the few milliseconds in which a seamless gearbox has the next gear in and the engine still turns too fast for it
    bool fuelCut = false, limiter = false, overrun = false, running = false, idles = false;
    double load = 0;                            // trapped air relative to a full cylinder
    double torqueCut = 1.0;                     // gearbox and traction intervention
    double airPump = 0;                         // secondary air after a cold start, kg/s per bank
    double sinceStart = 0, crankTime = 0;       // seconds running, seconds on the starter
    double rpmPrev = 0, rpmRate = 0, trend = 0; // rpm, rpm/s, and the same averaged over the firing pulses
    double strideAt = 0, strideRpm = 0, strideClimb = 0;       // the crank timed from firing to firing: s, rpm, rpm/s
    double fired[9]{};                          // s: the last firings, latest first, for a crank that every bang jerks along
    double limiterBand = 160;                   // rpm below the limit at which the fuel returns
    int cranking = 0;

    void step(Engine& e, double dt);
    void onCycle(Engine& e, int cyl);           // after each combustion event
    double plannedFuel(const Engine& e, int cyl) const;
    double speed(const Engine& e) const;        // rpm: that of the crank, or its mean over a cycle where the firing jerks it about too much
    static double plateArea(double open);       // open-area fraction of a butterfly plate
    // Steady trapped air / full cylinder; load is a throttle opening or a manifold pressure, as the map has it. The second
    // is the LFA's
    static double airMap(const EcuMap& m, double load, double rpm);
    static double airMap(double open, double rpm) { return airMap(kLfaMap, open, rpm); }
    static double airOf(const EngineSpec& s, double load, double rpm);       // the map of this engine, matched to its exhaust or not
    double airLearn[kMaxCyl];                   // slow per-cylinder correction of the map
    double airLearnIdle[kMaxCyl];               // the same with the throttles all but closed, where the map has it learned apart
    static double nearIdle(double open) { return clampv((0.020 - open) / 0.010, 0.0, 1.0); }       // which of the two counts, 1 = the latter
    double bestSpark[kMaxCyl];                  // the advance that would have served each cylinder's last burn best, degrees before TDC
    Ecu() { for (double& a : airLearn) a = 1.0; for (double& a : airLearnIdle) a = 1.0; for (double& b : bestSpark) b = 60.0; }
};

}  // namespace v10
