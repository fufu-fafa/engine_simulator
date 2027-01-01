#pragma once
#include "spec.h"

namespace v10 {

// Longitudinal vehicle model: single-clutch automated gearbox, driven-wheel spin with a slip-based tyre
// curve, load transfer to the rear axle, aerodynamic drag and rolling resistance.
struct Vehicle {
    double v = 0, wheel = 0;            // m/s, rad/s of the driven wheels
    double distance = 0;
    int gear = 0;                       // 0 = neutral
    int target = 0;
    bool up = false;                    // the last change was from one gear to a higher one
    double shiftT = 1e9;                // time since the shift began
    double clutch = 0;                  // 0 open .. 1 closed
    double clutchPedal = 0;             // the driver's own foot, 0 off .. 1 pressed: opens the clutch further than the gearbox does
    bool manualClutch = false;          // the gearbox works the clutch for a gear change only: pulling away is up to the driver, and so is stalling
    double slip = 0, accel = 0;
    double brake = 0;                   // 0..1
    double clutchTorque = 0;
    double pull = 0;                    // the same, averaged over the pulses of the engine; negative while the car drives the engine
    double wing = 0;                    // rear wing, 0 retracted .. 1 raised
    double traction = 1;                // share of torque the slip controller allows
    bool staged = false;                // held on the brake, ready to launch
    double airDrag = 0;                 // N, rolling resistance included
    bool wheelie = false;               // the front wheel all but off the ground
    bool launching = false;             // pulling away: grip is metered with the clutch, engine held at launch speed
    bool caught = false;                // the anti-stall holds the clutch open until the revs have recovered
    double shiftTime = 0.20;            // s a gear change takes; as given in the spec
    int gears = 6;                      // forward ones; likewise

    double ratio(const EngineSpec& s) const { return gear > 0 ? s.primaryGear * s.gears[gear - 1] * s.finalDrive : 0.0; }
    bool shifting() const { return shiftT < shiftTime; }
    void request(int g) { if (g != gear && !shifting() && g >= 0 && g <= gears) { up = gear > 0 && g > gear; target = g; shiftT = 0; } }

    // The electronics of a seamless gearbox turn down a gear that would take the engine past its limit
    bool refuses(const EngineSpec& s, int g) const { return s.seamless && g > 0 && g < gear && g <= s.gearCount && wheel * s.primaryGear * s.gears[g - 1] * s.finalDrive > s.fuelCut * kRpm; }

    // Returns the torque the driveline takes from the flywheel.
    double step(const EngineSpec& s, double engineW, double pedal, double Tamb, double pAmb, double dt) {
        const bool was = shifting(), swift = s.seamless && up;           // seamless: on the way up, the next gear is in before the last has let go,
        shiftT += dt;
        if (was && (swift || shiftT >= 0.45 * shiftTime) && gear != target) gear = target;
        const double i = ratio(s), wg = wheel * i;
        // Clutch: opens for a shift, otherwise closes with engine speed so the car can pull away.
        double want = gear == 0 ? 0.0 : 1.0;
        if (gear > 0 && wg < s.gripRpm * kRpm && !manualClutch) {
            const double bite = s.biteRpm + s.biteRise * pedal;           // slip the clutch around this speed
            want = clampv((engineW / kRpm - 0.72 * bite) / (0.40 * bite), 0.0, 1.0);
            if (pedal < 0.02 && wg < s.dragRpm * kRpm) want = 0.0;
        }
        // ... and the clutch stays shut: it slips until the engine has come down to the new speed, and what the engine gives up on the way drives the car
        if (shifting() && !swift) want = std::min(want, shiftT < 0.30 * shiftTime ? 0.0 : clampv((shiftT / shiftTime - 0.50) / 0.5, 0.0, 1.0));
        staged = !manualClutch && gear == 1 && brake > 0.4 && pedal > 0.4 && v < 1.0;         // brake and throttle together: hold at launch speed
        if (staged) want = 0.0;
        want = std::min(want, 1.0 - clutchPedal);
        // Braked wheels can drag a light engine down faster than a clutch opens
        caught = s.antiStall > 0 && !manualClutch && engineW < (s.antiStall + (caught ? 300.0 : 0.0)) * kRpm;
        if (caught) want = 0.0;
        // So can standing ones, when the throttle is shut just as the clutch bites
        const bool quick = caught || (s.deft && !manualClutch && !shifting() && want < clutch && wg < s.gripRpm * kRpm);
        clutch = lag(clutch, want, dt, quick ? 0.004 : 0.018);
        const bool was2 = launching;
        launching = staged || (!manualClutch && gear == 1 && !shifting() && wg < 0.93 * engineW && wg < (s.launchRpm - 100) * kRpm && pedal > 0.4 && clutchPedal < 0.5);
        if (was2 && !launching) traction = std::max(traction, 0.80);
        const double cap = s.clutchTorque * clutch * (launching ? traction : 1.0);
        clutchTorque = clampv(220.0 * (engineW - wg), -cap, cap);
        // Tyre force from longitudinal slip.
        const double G = 9.81, rad = s.tyreRadius;
        const double thin = pAmb / 101325.0, rho = 353.0 / Tamb * thin;      // up a mountain there is less air to push aside, and to press the car down
        double moved = s.mass * accel * s.cgHeight / s.wheelbase;     // accelerating leans on the rear axle
        if (s.wheelies) moved += airDrag * s.cgHeight / s.wheelbase;   // and so does the wind on something as tall and short as a motorcycle
        double N = s.mass * G * s.rearWeight + moved + s.downforce * thin * v * v;
        double front = 1.0;                                 // share of its load at rest that the front wheel still carries
        if (s.wheelies) { front = clampv(1.0 - moved / (s.mass * G * (1.0 - s.rearWeight)), 0.0, 2.0); N = std::min(N, s.mass * G); }
        const double vw = wheel * rad, denom = std::max({std::fabs(v), std::fabs(vw), 2.0});
        slip = (vw - v) / denom;
        const double Fx = s.tyreGrip * std::max(0.0, N) * std::sin(1.5 * std::atan(11.0 * slip));
        wing = clampv(wing + (v > (wing > 0.5 ? 40 / 3.6 : 80 / 3.6) ? dt : -dt) / 1.5, 0.0, 1.0);
        const double drag = 0.5 * rho * lerpv(s.cd, s.cdWing, wing) * s.frontal * v * v + (v > 0.05 ? (0.011 + 9.0e-7 * v * v) * s.mass * G : 0.0);
        airDrag = drag;
        const double Fb = brake * 1.15 * s.mass * G;
        const double wheelBrake = s.drivenBrake * Fb * rad * (wheel > 0.5 ? 1.0 : wheel / 0.5);
        const double otherBrake = (1.0 - s.drivenBrake) * Fb * (v > 0.3 ? 1.0 : v / 0.3);
        const double Jw = 2 * s.wheelInertia + s.gearInertia * i * i;
        // What the gears lose is lost to whichever end does the driving: coasting, the wheels have to make up for it. Which end that is
        // goes by the mean torque, as between two bangs a light crank hangs back even at full throttle
        pull = lag(pull, clutchTorque, dt, 0.05);
        const double toWheel = clutchTorque * i * (pull >= 0 ? s.driveline : 1.0 / s.driveline);
        wheel = std::max(0.0, wheel + dt * (toWheel - Fx * rad - wheelBrake) / Jw);
        // Slip controller: integral action around the tyre's best slip. Near standstill it regulates slip speed.
        double err = (std::max(0.125 * vw, 0.9) - (vw - v)) / std::max(vw, 4.0);
        // Wheelie control: power is taken back before the front wheel leaves the ground
        if (s.wheelies) { wheelie = front < 0.12; err = std::min(err, 0.6 * (front - 0.08)); }
        if (staged) traction = 0.50;
        else traction = clampv(traction + dt * err * (err < 0 ? 40.0 : slip < 0.07 ? 60.0 : 20.0), 0.10, 1.0);
        const double a = (Fx - drag - otherBrake) / s.mass;
        accel = lag(accel, a, dt, 0.05);
        v = std::max(0.0, v + dt * a);
        distance += v * dt;
        return clutchTorque;
    }
};

}  // namespace v10
