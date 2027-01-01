// Validation of the Cosworth CA2006: its geometry and forces against what is published, the engine against Cosworth's power and torque, whether it
// behaves like a flat-crank V8 on gas springs, and what the car around it can do.
#include <chrono>
#include <cstdio>
#include "../tools/bench.h"
using namespace bench;

static int fails = 0;
static void check(const char* name, double got, double want, double tol, const char* unit = "") {
    const bool ok = std::fabs(got - want) <= tol;
    if (!ok) ++fails;
    std::printf("  %s %-70s %10.4g  expected %9.4g +- %-7.3g %s\n", ok ? "PASS" : "FAIL", name, got, want, tol, unit);
}

static std::unique_ptr<Engine> running(double rpm, LoadMode mode, const EngineSpec& s = cosworthCA2006()) {
    auto e = std::make_unique<Engine>(s);
    e->ctl.ignition = true; e->ctl.mode = mode; e->ctl.dynoRpm = rpm;
    for (double& o : e->om) o = rpm * kRpm;
    return e;
}

int main() {
    const auto t0 = std::chrono::steady_clock::now();
    const EngineSpec s = cosworthCA2006();
    using C = Ca2006Data;
    const double top = 20000 * kRpm, g = 9.80665;
    std::printf("Geometry\n");
    check("displacement", s.displacement() * 1e6, 2399, 1, "cc");
    check("mean piston speed at 19,250 rpm", 2 * s.stroke * 19250 / 60, 25.51, 0.01, "m/s");
    {
        const SliderCrank k(s);
        check("compression ratio", (k.Vc + k.Ap * s.stroke) / k.Vc, 13.3, 1e-9);
        const int order[8] = {1, 5, 2, 6, 4, 8, 3, 7};             // as Cosworth counts
        double off = 0, up = 0, flat = 0;
        for (int i = 0; i < 8; ++i) {
            const CylLayout c = cylLayout(s, i);
            for (int n = 0; n < 8; ++n) if (order[n] == s.number(i)) off = std::max(off, std::fabs(fireAngle(s, i) / kDeg - 90.0 * n));
            up = std::max(up, std::fabs(wrapSym(pinAngle0(s, c.thr) + fireAngle(s, i) - (c.bank ? 45 : -45) * kDeg, 2 * kPi)));
            flat = std::max(flat, std::fabs(std::sin(pinAngle0(s, c.thr) - pinAngle0(s, 0))));
        }
        check("fires every 90 degrees, 1-5-2-6-4-8-3-7; worst deviation", off, 0, 1e-9, "deg");
        check("crank pin in line with the bore at every firing", up, 0, 1e-9, "rad");
        check("all pins in one plane", flat, 0, 1e-9);
        // Independent of one another: the first follows from stroke and rod alone, the second from the weighed parts and one estimated ring and bolt set
        const double a = k.at(0).ddx * top * top;
        check("piston's acceleration at 20,000 rpm", a / g, C::pistonG, 10, "g");
        check("pull of one piston and its rod at the crank pin there", (s.recipMass() * a + s.rotMass() * s.crankR() * top * top) / g, C::pinLoad, 60, "kg");
        check("pull of a piston on its rod at 18,000 rpm (Cosworth: about 2.5 tons)", (s.pistonMass + s.wristMass) * C::pullG, C::pull, 120, "kg");
    }
    {
        const auto open = [](const ValveSpec& v, double c) { double y, dy; CamProfile(v).eval(c * kDeg, y, dy); return y * 1e3; };
        check("at dead centre the intake valves are open by", open(s.intake, s.inPhaseMin), 3.0, 0.4, "mm");
        check("  and the exhaust valves by", open(s.exhaust, s.exPhaseMin), 3.0, 0.4, "mm");
        const double shut = s.intake.preload / (circArea(0.030) - circArea(s.intake.stem)), full = shut * std::pow(s.gasSpring / (s.gasSpring - s.intake.lift), 1.4);
        check("pressure under a valve's piston with the valve shut", shut * 1e-5, 10, 2.5, "bar");
        check("  and with it open", full * 1e-5, 20, 4, "bar");
    }

    // Independent engine runs, executed in parallel
    double peakP = 0, peakPAt = 0, peakT = 0, peakTAt = 0, low = 1e9, start = 0, misfires = 0, idle = 0, idleSq = 0, revT = 0, most = 0, sag = 0, held = 0, t100 = 0, t200 = 0, t300 = 0, vTop = 0, rpmTop = 0;
    double water = 0, oil = 0, boils = 0, motored = 0, cold = 0, books = 0, lag = 0, force[4] = {}, gap = 0, gapCut = 0, gearCut = 0, spark = 0, synced = 0;
    int floats[4] = {};
    Result r[3];
    const double pts[3] = {12000, C::torqueRpm, C::powerRpm};
    parallel(17, 4, [&](size_t k) {
        if (k < 3) { Setup u; u.spec = s; u.settle = 0.9; u.measure = 0.25; r[k] = measure(u, pts[k]); if (k == 2) spark = r[k].spark; }
        else if (k == 3) {       // full-load sweep, as the app runs it
            auto e = running(10500, LoadMode::DynoSweep);
            e->ctl.sweepFrom = 10500; e->ctl.sweepTo = s.sweepTop(); e->ctl.sweepRate = 2200; e->ctl.pedal = 1;
            while (!e->sweepDone && e->time < 7) e->step();
            const auto curve = [&](double rpm, bool power) { double w = 0, p = 0; for (const DynoPoint& d : e->dyno) { const double q = std::exp(-sqr((d.rpm - rpm) / 150)); w += q; p += q * double(power ? d.power : d.torque); } return w > 0.5 ? p / w : 0.0; };
            for (double n = 10900; n < s.sweepTop() - 60; n += 50) { const double p = curve(n, true), t = curve(n, false); if (p > peakP) { peakP = p; peakPAt = n; } if (t > peakT) { peakT = t; peakTAt = n; } if (n > 15500) low = std::min(low, t); }
        } else if (k == 4) {     // turned by the starter, then left to idle
            auto e = std::make_unique<Engine>(s); e->ctl.ignition = e->ctl.starter = true;
            while (e->rpm() < s.startedRpm && e->time < 4) e->step();
            start = e->time; e->ctl.starter = false; e->run(1.5);
            double was[8]; const int n = 48000 * 4;
            for (int i = 0; i < n; ++i) { for (int c = 0; c < 8; ++c) was[c] = e->cyl[c].phi; e->step(); idle += e->rpm() / n; idleSq += e->rpm() * e->rpm() / n; for (int c = 0; c < 8; ++c) if (was[c] < kPi && e->cyl[c].phi >= kPi) misfires += e->cyl[c].last.misfire; }
        } else if (k == 5) {     // throttle snapped open from idle, held on the limiter, let go
            auto e = running(4500, LoadMode::Neutral); e->run(2.0); e->ctl.pedal = 1; const double t = e->time;
            while (e->rpm() < 19000 && e->time - t < 3) e->step();
            revT = e->time - t;
            for (long n = long(0.6 / e->dt); n > 0; --n) { e->step(); most = std::max(most, e->rpm()); }
            e->ctl.pedal = 0;
            for (long n = long(2.5 / e->dt); n > 0; --n) { e->step(); sag = std::max(sag, e->ecu.idleTarget - e->ecu.speed(*e)); }
        } else if (k == 6) {     // standing start: brake and throttle together, then release
            auto e = running(5000, LoadMode::Road); e->run(1.2); e->ctl.brake = 1; e->ctl.pedal = 1; e->run(0.8); held = e->rpm(); e->ctl.brake = 0;
            const double t = e->time;
            while (e->time - t < 13 && !t300) { e->step(); const double v = e->car.v * 3.6; if (!t100 && v > 100) t100 = e->time - t; if (!t200 && v > 200) t200 = e->time - t; if (v > 300) t300 = e->time - t; }
        } else if (k == 7) {     // seventh gear, flat out
            auto e = running(19300, LoadMode::Road); e->ctl.autoShift = false; e->ctl.pedal = 1; e->car.gear = e->car.target = 7; e->car.clutch = 1; e->car.v = 334 / 3.6; e->car.wheel = e->car.v / s.tyreRadius * 1.02;
            e->run(5.0); vTop = e->car.v * 3.6; rpmTop = e->rpm();
        } else if (k == 8 || k == 9) {     // an upshift under full load, and the same with a gearbox that has to open the clutch for it: how much of the drive is left meanwhile?
            EngineSpec q = s; if (k == 9) { q.seamless = false; q.shiftTime = 0.10; }
            auto e = running(18000, LoadMode::Road, q); e->ctl.autoShift = false; e->ctl.pedal = 1; e->car.gear = e->car.target = 4; e->car.clutch = 1; e->car.wheel = 18000 * kRpm / e->car.ratio(q); e->car.v = e->car.wheel * q.tyreRadius * 0.985;
            double before = 0, during = 0; e->run(0.15); for (int n = 0; n < 48 * 50; ++n) { e->step(); before += e->car.clutchTorque / (48 * 50); }
            e->car.request(5); for (int n = 0; n < 48 * 100; ++n) { e->step(); during += e->car.clutchTorque / (48 * 100); if (k == 8 && !synced && e->car.gear == 5 && e->om[q.fly()] < 1.02 * e->car.wheel * e->car.ratio(q)) synced = n / 48.0; }
            (k == 8 ? gap : gapCut) = during / before;
        } else if (k == 10) {    // heat balance at full power, and the drag of the dead engine
            auto e = running(18000, LoadMode::DynoHold); e->ctl.pedal = 1; e->ctl.thermalRate = 60; e->run(2.2); water = e->thermal.mixT - 273.15; oil = e->thermal.oilGallery - 273.15; boils = e->thermal.tsat - 273.15;
            auto d = running(10000, LoadMode::DynoHold); d->ctl.pedal = 1; for (bool& b : d->ctl.cylOff) b = true; d->run(0.5); motored = d->metrics.torque;
        } else if (k == 11) {    // cold metal, as no team would start it
            auto e = std::make_unique<Engine>(s); e->ctl.Tamb = 283.15; e->reset(false); e->ctl.ignition = true;
            for (int n = 0; n < 5000; ++n) { e->ctl.starter = n < 3000 && e->rpm() < s.startedRpm && cold == 0; if (e->rpm() >= s.startedRpm) cold = 1; e->run(0.001); }
            cold = e->ecu.speed(*e);
        } else if (k == 12) {    // on the gas springs at the limit, over-revved, far beyond; and with the steel springs of a road car
            for (int j = 0; j < 4; ++j) {
                EngineSpec q = s; if (j == 3) { q.gasSpring = 0; for (ValveSpec* v : {&q.intake, &q.exhaust}) { v->springRate = 21.5e3; v->preload = 175; } }
                const double rpm[4] = {20000, 22000, 25000, 20000};
                auto e = running(rpm[j], LoadMode::DynoHold, q); e->ctl.pedal = 1; e->ctl.limiter = 60000; e->run(0.05);
                for (int n = 0; n < 4800; ++n) { e->step(); for (const auto& c : e->cylinders()) { floats[j] += c.inV.floating || c.exV.floating; if (!j) lag = std::max({lag, c.inV.y - std::max(0.0, c.inCam), c.exV.y - std::max(0.0, c.exCam)}); } }
            }
        } else if (k == 13) {    // the limiter under load
            auto e = running(19000, LoadMode::Road); e->ctl.autoShift = false; e->ctl.pedal = 1; e->car.gear = e->car.target = 3; e->car.clutch = 1; e->car.wheel = 19000 * kRpm / e->car.ratio(s); e->car.v = e->car.wheel * s.tyreRadius;
            e->run(0.8); for (int n = 0; n < 24000; ++n) { e->step(); gearCut = std::max(gearCut, e->rpm()); }
        } else if (k == 14) {    // where the fuel's energy goes at peak power
            auto e = running(C::powerRpm, LoadMode::DynoHold); e->ctl.pedal = 1; e->ctl.thermalRate = 25; e->run(1.0);
            const double full = e->ctl.pAmb / (kRAir * e->ctl.Tamb) * s.sweptVol(), turns = 60;
            for (int n = 0; n < turns; ++n) {
                e->run(120.0 / C::powerRpm); const Metrics& m = e->metrics; double air = 0; for (const auto& c : e->cylinders()) air += c.last.air / full / s.cylinders;
                const double kept = air / m.ve * m.airflow / (m.fuelflow * kAFs) / m.lambda, burned = kept * std::min(1.0, m.lambda) * (1 - e->comb.crevice);
                books += ((m.powerKW * 1e3 + m.qCool + m.qExhaust + m.fmep * s.displacement() * m.rpm / 120) / m.qFuel + 1 - burned) / turns;
            }
        } else if (k == 15) {    // shaking forces: up and down, and from side to side, once and twice a turn
            auto e = running(12000, LoadMode::DynoHold); e->ctl.pedal = 0.5; e->run(0.3);
            double c[4]{}, w[4]{}; const int n = 9600;
            for (int i = 0; i < n; ++i) { e->step(); for (int j = 0; j < 4; ++j) { const double f = e->mount.force[1 + j % 2]; c[j] += f * std::cos((1 + j / 2) * e->theta); w[j] += f * std::sin((1 + j / 2) * e->theta); } }
            for (int j = 0; j < 4; ++j) force[j] = 2 * std::hypot(c[j], w[j]) / n / (s.recipMass() * s.crankR() * sqr(12000 * kRpm));
        }
    });

    std::printf("Engine against the published figures (ports, trumpets, headers and cam timing were fitted to these)\n");
    for (int k = 0; k < 3; ++k) if (!r[k].error.empty()) { ++fails; std::printf("  FAIL %.0f rpm: %s\n", pts[k], r[k].error.c_str()); }
    check("torque at 17,000 rpm", r[1].m.torque, C::torqueNm, 0.03 * C::torqueNm, "N m");
    check("power at 19,250 rpm (755 hp)", r[2].m.powerKW, C::powerKW, 0.03 * C::powerKW, "kW");
    check("  mean effective pressure there", r[2].m.bmep > 0 ? r[2].m.bmep * 1e-5 : r[2].m.torque * 4 * kPi / s.displacement() * 1e-5, C::bmep * 1e-5, 0.45, "bar");
    check("highest torque anywhere, against that published", peakT / C::torqueNm, 1.0, 0.04);
    check("  at", peakTAt, C::torqueRpm, 1500, "rpm");
    check("highest power anywhere, against that published", peakP / C::powerKW, 1.0, 0.035);
    check("  at (up there the curve is all but flat)", peakPAt, C::powerRpm, 650, "rpm");
    check("least torque from 15,500 rpm to the limiter, against the most", low / peakT, 0.95, 0.05);
    std::printf("Plausibility against general engine data\n");
    check("volumetric efficiency at 17,000 rpm", r[1].m.ve, 1.22, 0.07);
    check("brake specific fuel consumption at peak power", r[2].m.bsfc, 285, 25, "g/kWh");
    check("friction mean effective pressure at 19,250 rpm", r[2].m.fmep * 1e-5, 2.8, 0.5, "bar");
    check("exhaust temperature at peak power", r[2].m.egt, 1290, 130, "K");
    check("peak cylinder pressure at 17,000 rpm, in terms of the mean one", r[1].m.pMax / r[1].m.imep, 6.0, 0.9);
    check("spark at peak power (around 50 degrees, as is said of such engines)", spark, 50, 7, "deg");
    check("first-law balance at peak power", books, 1.0, 0.035);
    {
        double worst = 0; for (const Result& q : r) worst = std::max(worst, std::fabs((q.m.imep + q.m.pmep - q.m.fmep) / (q.m.torque * 4 * kPi / s.displacement()) - 1) * 100);
        check("work balance from gas to shaft, worst speed", worst, 0, 1.0, "%");
    }
    check("motored mean effective pressure at 10,000 rpm", -motored * 4 * kPi / s.displacement() * 1e-5, 2.2, 0.7, "bar");
    std::printf("Flat crank: whole up and down it is in balance, from side to side the second order of both banks adds up (shares of one cylinder's first order)\n");
    check("once a turn, up and down", force[0], 0, 0.02);
    check("  from side to side", force[1], 0, 0.02);
    check("twice a turn, up and down", force[2], 0, 0.03);
    { const double l = s.crankR() / s.rodLength; check("  from side to side, against the exact sum", force[3], 4 * std::sqrt(2.0) * (l + l * l * l / 4), 0.03); }
    std::printf("Gas springs\n");
    check("at 20,000 rpm, furthest a valve gets ahead of its cam", lag * 1e3, 0.07, 0.08, "mm");
    check("  steps with a valve afloat", floats[0], 0, 0);
    check("at 22,000 rpm likewise", floats[1], 0, 200);
    check("at 25,000 rpm valves float", floats[2] > 500, 1, 0);
    check("with the steel springs of a road car they do at 20,000 rpm", floats[3] > 500, 1, 0);
    std::printf("Transients\n");
    check("starter to running", start, 0.5, 0.45, "s");
    check("idle speed", idle, s.idleRpm, 150, "rpm");
    check("  its standard deviation", std::sqrt(std::max(0.0, idleSq - idle * idle)), 50, 50, "rpm");
    check("  misfires in four seconds", misfires, 0, 2);
    check("started with everything at 10 C: running after 5 s", cold, 4300, 700, "rpm");
    check("idle to 19,000 rpm, free revving", revT, 0.16, 0.08, "s");
    check("limiter holds the free-revving engine", most, s.fuelCut, 350, "rpm");
    check("off the limiter to idle, lowest below the idle asked for", sag, 0, 700, "rpm");
    check("highest speed on the limiter in third gear", gearCut, s.fuelCut, 250, "rpm");
    std::printf("Car (of a 2006 Renault R26 1.7, 3.8 and 8.6 s are quoted; no tyre of that year gives the first of these with 605 kg and two driven wheels)\n");
    check("engine speed held for launch", held, s.launchRpm, 900, "rpm");
    check("0 to 100 km/h", t100, 2.2, 0.3, "s");
    check("0 to 200 km/h", t200, C::to200, 0.8, "s");
    check("0 to 300 km/h", t300, C::to300, 1.2, "s");
    check("top speed with little wing", vTop, 340, 8, "km/h");
    check("  engine speed there", rpmTop, 19700, 400, "rpm");
    check("seamless upshift at 18,600 rpm: drive over 100 ms, of that before", gap, 1.05, 0.25);
    check("  the engine has come down to the new speed after", synced, 5, 3, "ms");
    check("  and with a gearbox that opens the clutch", gapCut, 0.35, 0.3);
    check("coolant temperature after minutes at 18,000 rpm", water, 105, 14, "C");
    check("  short of boiling by", boils - water, 30, 18, "C");
    check("oil temperature after minutes at 18,000 rpm", oil, 95, 16, "C");
    std::printf(fails ? "\n%d FAILED" : "\nAll CA2006 tests passed", fails);
    std::printf("  (%.1f s)\n", std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    return fails ? 1 : 0;
}
