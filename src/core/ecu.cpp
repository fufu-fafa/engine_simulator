#include "engine.h"

namespace v10 {

double Ecu::plateArea(double open) {
    // Butterfly in a round bore: closed at 7 degrees, shaft and plate block part of the bore when open.
    const double a = (7.0 + 81.0 * clampv(open, 0.0, 1.0)) * kDeg;
    return 0.0007 + 0.905 * std::max(0.0, 1.0 - std::cos(a) / std::cos(7.0 * kDeg));
}

double Ecu::airMap(double open, double rpm) {
    // Measured by tools/airmap.cpp. At the smallest openings above 2,000 rpm the engine misfires and the reading counts
    // unburned air twice, so those corner values are smoothed by hand.
    static const double R[] = {700, 1000, 1500, 2200, 3200, 4500, 6000, 7500, 9000};
    static const double O[] = {0.0, 0.004, 0.010, 0.022, 0.045, 0.085, 0.15, 0.28, 0.55, 1.0};
    static const double M[9][10] = {
        {0.119, 0.190, 0.267, 0.336, 0.491, 0.749, 0.822, 0.824, 0.825, 0.825},
        {0.090, 0.136, 0.218, 0.297, 0.403, 0.615, 0.804, 0.814, 0.814, 0.813},
        {0.064, 0.093, 0.150, 0.261, 0.343, 0.489, 0.743, 0.835, 0.840, 0.840},
        {0.066, 0.086, 0.106, 0.197, 0.300, 0.400, 0.582, 0.840, 0.845, 0.845},
        {0.060, 0.082, 0.098, 0.130, 0.259, 0.342, 0.474, 0.785, 0.893, 0.897},
        {0.055, 0.072, 0.088, 0.112, 0.201, 0.302, 0.408, 0.643, 0.983, 0.970},
        {0.060, 0.076, 0.089, 0.102, 0.152, 0.272, 0.350, 0.533, 0.955, 1.021},
        {0.070, 0.080, 0.090, 0.104, 0.130, 0.239, 0.315, 0.490, 0.890, 1.058},
        {0.066, 0.076, 0.086, 0.098, 0.130, 0.207, 0.286, 0.438, 0.795, 1.007}};
    rpm = clampv(rpm, R[0], R[8] - 1e-6);
    open = clampv(open, 0.0, 1.0 - 1e-9);
    int i = 0, j = 0;
    while (rpm >= R[i + 1]) ++i;
    while (open >= O[j + 1]) ++j;
    const double u = (rpm - R[i]) / (R[i + 1] - R[i]), v = (open - O[j]) / (O[j + 1] - O[j]);
    return lerpv(lerpv(M[i][j], M[i][j + 1], v), lerpv(M[i + 1][j], M[i + 1][j + 1], v), u);
}

double Ecu::plannedFuel(const Engine& e, int c) const {
    if (fuelCut || !e.ctl.ignition || e.ctl.cylOff[c]) return 0.0;
    const double full = e.ctl.pAmb / (kRAir * e.ctl.Tamb) * e.spec.sweptVol(), rpm = std::max(120.0, e.rpm());
    // Where will the plates be when this cylinder's intake valves close?
    const double t = wrapPos(555.0 * kDeg - e.cyl[c].phi, 4 * kPi) / kDeg / (6.0 * rpm);
    const double move = (throttleCmd - throttle) * (1.0 - std::exp(-t / 0.018));
    const double ahead = throttle + clampv(move, -t / 0.085, t / 0.085);
    double air = full * airMap(ahead, rpm) * airLearn[c];
    if (cranking > 0) air = 0.85 * full * std::min(1.0, airMap(ahead, 700) + 0.35);
    const double cold = clampv((330.0 - e.thermal.head[c]) / 60.0, 0.0, 1.0);
    const double want = air / (kAFs * lambdaTarget) * lambdaTrim[e.cyl[c].bank];
    // Film compensation: deposit fraction X, evaporation already on its way out of the film.
    const double X = 0.10 + 0.22 * cold, period = 120.0 / rpm, tau = 0.09 + 0.5 * cold;
    const double evap = e.film[c] * (1.0 - std::exp(-period / tau));
    // The film term above already covers wall wetting, so cranking needs only a little extra, soon withdrawn.
    const double prime = cranking > 0 ? 1.10 + 0.20 * cold * std::exp(-crankTime / 0.7) : 1.0;
    return clampv((want * prime - evap) / (1.0 - X), 0.0, 90e-6);
}

void Ecu::onCycle(Engine& e, int i) {
    const auto& L = e.cyl[i].last;
    if (running && std::fabs(throttleCmd - throttle) < 0.004 && std::fabs(rpmRate) < 1500 && L.air > 0) {
        const double full = e.ctl.pAmb / (kRAir * e.ctl.Tamb) * e.spec.sweptVol();
        airLearn[i] += 0.12 * (clampv(L.air / (full * airMap(throttle, e.rpm())), 0.6, 1.6) - airLearn[i]);
    }
    if (L.knock) knockRetard[i] = std::min(14.0, knockRetard[i] + 1.6);
    else knockRetard[i] = std::max(0.0, knockRetard[i] - 0.035);
    // Hold combustion phasing: 50 % burned near 8 degrees after TDC gives best torque.
    if (!L.misfire && L.ca50 != 0 && running && L.fuel > 0) {
        const double target = 8.0 + (load < 0.32 ? 20.0 * (0.32 - load) / 0.32 : 0.0);
        trim[i] = clampv(trim[i] + 0.16 * clampv(L.ca50 - target, -12.0, 12.0), -25.0, 25.0);
    }
}

void Ecu::step(Engine& e, double dt) {
    const Controls& u = e.ctl;
    const EngineSpec& s = e.spec;
    const double rpm = e.rpm(), Tc = e.thermal.mixT;
    const double cold = clampv((345.0 - Tc) / 55.0, 0.0, 1.0);
    running = u.ignition && rpm > 520;
    cranking = u.starter && rpm < 520 ? 1 : 0;
    crankTime = cranking ? crankTime + dt : 0.0;
    if (running) sinceStart += dt;
    else if (rpm < 250 || cranking || !u.ignition) sinceStart = 0.0;       // an engine that is lugged down and recovers was not started anew

    // --- Limiter and overrun fuel cut ----------------------------------------------------------
    const double lim = u.limiter > 0 ? u.limiter : s.fuelCut;
    rpmRate = lag(rpmRate, (rpm - rpmPrev) / dt, dt, 0.006);
    rpmPrev = rpm;
    trend = lag(trend, rpmRate, dt, 0.12);
    // Fuel already in the ports burns for another cycle or two, so the cut anticipates the overshoot.
    const double ahead = rpm + clampv(rpmRate, 0.0, 16000.0) * (0.004 + 150.0 / std::max(rpm, 1000.0));
    if (ahead > lim) limiter = true;
    if (rpm < lim - 160) limiter = false;
    const bool closed = u.pedal < 0.012 && (u.mode == LoadMode::Neutral || u.mode == LoadMode::Road);
    // Fuel returns early enough for the air and the wall film to recover before the engine reaches idle speed.
    const double resume = 1350 + 450 * cold + 0.24 * clampv(-rpmRate, 0.0, 6000.0);
    if (closed && rpm > resume + 450 && sinceStart > 1.0) overrun = true;
    if (!closed || rpm < resume) overrun = false;
    fuelCut = limiter || overrun || torqueCut < 0.05;

    // --- Throttles --------------------------------------------------------------------------------
    idleTarget = s.idleRpm + 620.0 * cold + 350.0 * std::exp(-sinceStart / 1.5) * (sinceStart > 0 ? 1 : 0);
    const double err = idleTarget - rpm;
    const bool idling = closed && running && rpm < idleTarget + 900 && !overrun;
    // Once the clutch bites, the wheels have a say in the revs, and only what holds steady is worth learning from.
    const bool dragged = u.mode == LoadMode::Road && e.car.gear > 0 && e.car.clutch > 0.02;
    const bool settled = idling && std::fabs(trend) < (dragged ? 40.0 : err > -260.0 ? 900.0 : 200.0);     // a steady high idle must come down too
    // Integral action sets the air; a term on acceleration damps the lag between air and torque.
    // Revs already on their way down need no less air: learned away here, it is missing when they arrive.
    const bool falling = err < 0 && trend < -200.0;
    if (settled && !falling) idleTrim = clampv(idleTrim + 9.0e-5 * clampv(err, -250.0, 250.0) * dt, 0.001, 0.16);
    // Air against the drag of the clutch is lent, not learned: it goes back as soon as the revs are up again, or the
    // engine would drive the car on by itself.
    if (dragged && running) idleLoan = clampv(idleLoan + (err > 0 ? 9.0e-5 : 3.0e-4) * clampv(err, -250.0, 250.0) * dt, 0.0, 0.05);
    else idleLoan = lag(idleLoan, 0.0, dt, 0.10);
    // Thick oil needs air of its own: feed-forward from the viscosity on the cylinder walls.
    const double thick = 0.052 * std::min(1.0, std::sqrt(ThermalSystem::oilViscosity(e.thermal.liner[4]) / 2.4)) - 0.004;
    const double idleOpen = clampv(std::max(0.0, thick) + idleTrim + idleLoan + 2.6e-5 * clampv(err, -110.0, 700.0) - 3.0e-6 * clampv(rpmRate, -2000.0, 2000.0), 0.0, 0.25);
    const double pedal = clampv(u.pedal, 0.0, 1.0);
    double cmd = cranking || (sinceStart < 0.12 && running) ? 0.055 + 0.05 * cold : idleOpen;
    cmd = std::max(cmd, idleOpen + (1.0 - idleOpen) * std::pow(pedal, 1.75));
    if (u.mode == LoadMode::DynoSweep) cmd = 1.0;
    if (!u.ignition) cmd = 0.0;
    if (u.mode == LoadMode::Road && torqueCut < 0.99) cmd = e.car.shifting() ? std::min(cmd, 0.10 + cmd * 0.5) : cmd * lerpv(0.12, 1.0, std::pow(torqueCut, 1.6));
    if (u.throttleHold >= 0) cmd = u.throttleHold;
    throttleCmd = cmd;
    const double rateMax = dt / 0.085;            // full stroke in 85 ms
    throttle += clampv((throttleCmd - throttle) * (1.0 - std::exp(-dt / 0.018)), -rateMax, rateMax);

    // --- Load and mixture ---------------------------------------------------------------------------
    double air = 0;
    for (const auto& c : e.cyl) air += c.last.air / kCyl;
    const double full = u.pAmb / (kRAir * u.Tamb) * s.sweptVol();
    load = lag(load, air / full, dt, 0.03);
    double lt = 1.0;
    if (load > 0.72) lt = 1.0 - 0.125 * smooth01((load - 0.72) / 0.16);
    if (rpm > 7500 && load > 0.6) lt -= 0.015 * smooth01((rpm - 7500) / 1000);
    lt -= 0.10 * cold;
    lambdaTarget = u.lambda > 0 ? u.lambda : lt;
    for (int b = 0; b < 2; ++b) {
        // Oxygen sensors: closed loop once hot and in steady running.
        double m = 0; int n = 0;
        for (const auto& c : e.cyl) if (c.bank == b && c.last.fuel > 1e-7) { m += c.last.lambda; ++n; }
        if (n) lambdaMeas[b] = lag(lambdaMeas[b], m / n, dt, 0.06);
        if (running && !fuelCut && n == kThrows && sinceStart > 2.0 && std::fabs(throttleCmd - throttle) < 0.01 && std::fabs(rpmRate) < 2500)
            lambdaTrim[b] = clampv(lambdaTrim[b] + dt * 1.1 * clampv(lambdaMeas[b] - lambdaTarget, -0.15, 0.15), 0.75, 1.3);
        else lambdaTrim[b] = lag(lambdaTrim[b], 1.0, dt, 3.0);
    }

    // --- Ignition --------------------------------------------------------------------------------------
    static const double rs[] = {500, 1000, 2000, 3000, 4500, 6000, 7500, 9000, 11000};
    static const double as[] = {8, 14, 20, 23, 25, 27, 29, 31, 32};
    sparkBase = interp(rs, as, rpm) + 16.0 * clampv(0.75 - load, 0.0, 0.6);
    for (int i = 0; i < kCyl; ++i) {
        double a = sparkBase + trim[i] - knockRetard[i] + u.sparkTrim;
        if (idling) a = clampv(a + 0.045 * clampv(err, -300.0, 300.0) - 0.0035 * clampv(rpmRate, -3000.0, 3000.0), 0.0, 42.0);
        if (cranking) a = clampv(-3.0 + 0.045 * (rpm - 80.0), -3.0, 10.0);       // at cranking speed the charge burns within a few degrees
        if (torqueCut < 1.0) a = lerpv(-10.0, a, 0.3 + 0.7 * torqueCut);
        spark[i] = clampv(a, -15.0, 58.0);
        fuelCmd[i] = plannedFuel(e, i);
    }

    // --- Dual VVT-i: hydraulic phasers need oil pressure and slew at a finite rate ---------------------
    static const double vr[] = {1000, 2000, 3000, 4000, 5000, 6000, 7000, 8000, 9000};
    static const double vi[] = {112, 108, 98, 92, 92, 100, 108, 113, 118};   // from tools/calibrate.cpp
    static const double ve[] = {120, 120, 119, 114, 110, 117, 116, 108, 108};
    const double hi = smooth01((load - 0.25) / 0.35);
    inTarget = lerpv(s.inPhaseMax - 4, interp(vr, vi, rpm), hi);
    exTarget = lerpv(s.exPhaseMax - 4, interp(vr, ve, rpm), hi);
    if (rpm < 1300) { inTarget = lerpv(s.inPhaseMax, inTarget, hi); exTarget = lerpv(s.exPhaseMax, exTarget, hi); }
    if (u.inPhase > 0) inTarget = u.inPhase;
    if (u.exPhase > 0) exTarget = u.exPhase;
    inTarget = clampv(inTarget, s.inPhaseMin, s.inPhaseMax);
    exTarget = clampv(exTarget, s.exPhaseMin, s.exPhaseMax);
    const double slew = 230.0 * clampv((e.oilPressure - 0.8e5) / 2.0e5, 0.0, 1.0) * dt;
    inPhase += clampv(inTarget - inPhase, -slew, slew);
    exPhase += clampv(exTarget - exPhase, -slew, slew);

    // --- Flaps ------------------------------------------------------------------------------------------
    static_assert(kBanks == 2);
    double fx = exhaustFlap > 0.5 ? (rpm > s.exhaustValveRpm - 250) : (rpm > s.exhaustValveRpm);
    double fi = intakeFlap > 0.5 ? (rpm > s.secondaryPortRpm - 250) : (rpm > s.secondaryPortRpm);
    if (u.exhaustFlap >= 0) fx = u.exhaustFlap;
    exhaustFlap = clampv(exhaustFlap + clampv(fx - exhaustFlap, -dt / 0.25, dt / 0.25), 0.0, 1.0);
    intakeFlap = clampv(intakeFlap + clampv(fi - intakeFlap, -dt / 0.25, dt / 0.25), 0.0, 1.0);

    // --- Fans, secondary air --------------------------------------------------------------------------
    const double fc = u.fans >= 0 ? double(u.fans) : smooth01((Tc - 366.0) / 9.0);
    fanCmd[0] = fanCmd[1] = u.ignition || u.fans == 1 ? fc : 0.0;
    airPump = running && cold > 0.3 && sinceStart < 40.0 ? 4.0e-3 : 0.0;
}

}  // namespace v10
