// Validation of the complete engine model: kinematics, published performance, energy balance, transients.
#include <chrono>
#include <cstdio>
#include <mutex>
#include "../tools/bench.h"
using namespace bench;

static int fails = 0;
static std::mutex mu;
static void check(const char* name, double got, double want, double tol, const char* unit = "") {
    std::lock_guard<std::mutex> l(mu);
    const bool ok = std::fabs(got - want) <= tol;
    if (!ok) ++fails;
    std::printf("  %s %-58s %10.4g  expected %9.4g +- %-7.3g %s\n", ok ? "PASS" : "FAIL", name, got, want, tol, unit);
}

static std::unique_ptr<Engine> running(double rpm, LoadMode mode) {
    auto e = std::make_unique<Engine>(EngineSpec{});
    e->ctl.ignition = true; e->ctl.mode = mode;
    for (int m = 0; m < Engine::kMass; ++m) e->om[m] = rpm * kRpm;
    return e;
}

int main() {
    const auto t0 = std::chrono::steady_clock::now();
    const EngineSpec s;
    std::printf("Geometry\n");
    check("displacement", s.displacement() * 1e6, 4805, 1, "cc");
    check("mean piston speed at 9,000 rpm", 2 * s.stroke * 150, 23.7, 0.1, "m/s");
    {
        const SliderCrank k(s);
        double worst = 0;
        for (double a = 0.05; a < 6.2; a += 0.1) {
            const auto m = k.at(a), p = k.at(a + 1e-5), q = k.at(a - 1e-5);
            worst = std::max({worst, std::fabs((p.x - q.x) / 2e-5 - m.dx), std::fabs((p.dx - q.dx) / 2e-5 - m.ddx)});
        }
        check("slider-crank derivatives against finite differences", worst, 0, 1e-8);
        check("compression ratio", (k.Vc + k.Ap * s.stroke) / k.Vc, 12, 1e-9);
        double gap = 0;
        for (int i = 0; i < s.cylinders; ++i) {
            const double a = fireAngle(s, s.firingOrder[i] - 1), b = i + 1 < s.cylinders ? fireAngle(s, s.firingOrder[i + 1] - 1) : 4 * kPi;
            gap = std::max(gap, std::fabs((b - a) / kDeg - 72));
        }
        check("firing interval deviation from 72 degrees", gap, 0, 1e-9, "deg");
        // The piston must be at TDC when its pin points along its own bank.
        double err = 0;
        for (int i = 0; i < s.cylinders; ++i) {
            const CylLayout c = cylLayout(s, i);
            err = std::max(err, std::fabs(wrapSym(pinAngle0(s, c.thr) + fireAngle(s, i) - (c.bank ? 0.5 : -0.5) * s.bankAngle * kDeg, 2 * kPi)));
        }
        check("crank pin on the bank axis at every firing TDC", err, 0, 1e-9, "rad");
    }

    std::printf("Valve gear\n");
    {   // Valves held to their cams only by springs, against the same model at 4 MHz: breathing area, the work the
        // camshaft gives away (a spring returns what it takes) and the speed at which the valves start to float.
        struct Ride { double area = 0, work = 0, gap = 0; };
        auto ride = [&](const ValveSpec& v, double rpm, double rate) {
            const CamProfile cam(v); const double om = rpm * kRpm, dt = 1 / rate, end = cam.half * 1.3; PoppetValve q; Ride r;
            for (double phi = -end; phi < end;) {
                phi += om * dt; double y, dy; cam.eval(phi, y, dy);
                q.step(v, y, dy * om, 0.0, dt);
                r.area += PoppetValve::flowArea(v, q.y) * dt; r.work += q.contact * dy * om * dt; if (y > 0) r.gap = std::max(r.gap, q.y - y);
            }
            return r;
        };
        double area = 0, work = 0;
        for (const ValveSpec& v : {s.intake, s.exhaust}) for (double rate : {48000.0, 32000.0}) for (double rpm : {3000.0, 6800.0, 9000.0}) {
            const Ride a = ride(v, rpm, rate), b = ride(v, rpm, 2e6);
            area = std::max(area, std::fabs(a.area / b.area - 1) * 100); work = std::max(work, std::fabs(a.work - b.work) * 40 / (4 * kPi));
        }
        double onset = 9000; while (onset < 20000 && std::max(ride(s.intake, onset, 48000).gap, ride(s.exhaust, onset, 48000).gap) < 0.15e-3) onset += 50;
        check("breathing area against a fine reference", area, 0, 0.2, "%");
        check("camshaft work against a fine reference", work, 0, 0.5, "N m");
        check("valve float begins", onset, 11000, 700, "rpm");
    }

    std::printf("Losses, thin air and mounts\n");
    {   // Work passed through the gears in third at 40 m/s, on tyres without grip, so that the wheels' speed tells what they gave or took
        const auto share = [&](double push, double pulse) {
            EngineSpec q = s; q.tyreGrip = 0;
            Vehicle c; c.gear = c.target = 3; c.v = 40; c.wheel = c.v / q.tyreRadius; c.clutch = 1;
            const double dt = 1 / 48000.0, i = c.ratio(q), Jw = 2 * q.wheelInertia + q.gearInertia * i * i, w0 = c.wheel;
            double engine = 0;
            for (int n = 0; n < 4800; ++n) { const double crank = c.wheel * i + push + pulse * std::sin(2 * kPi * 400 * n * dt); engine += c.step(q, crank, 0.0, 298.15, 101325.0, dt) * crank * dt; }
            const double wheels = 0.5 * Jw * (c.wheel * c.wheel - w0 * w0);
            return push > 0 ? wheels / engine : engine / wheels;
        };
        check("pulling: share of the engine's work that reaches the wheels", share(0.3, 0), s.driveline, 0.002);
        check("likewise with pulses that turn the torque around", share(0.3, 0.6), s.driveline, 0.002);
        check("coasting: share of the wheels' work that reaches the engine", share(-0.3, 0), s.driveline, 0.002);
    }
    {   // 4,000 m up there is 61 % of the air
        const auto drag = [&](double p) { auto e = running(950, LoadMode::Road); e->ctl.pAmb = p; e->car.v = 80; e->run(0.01); return e->car.airDrag; };
        Vehicle c; c.v = 80; c.step(s, 100, 0.0, 298.15, 0.0, 1 / 48000.0);          // with no air at all, what is left is the rolling resistance
        check("drag 4,000 m up against that at sea level", (drag(61640) - c.airDrag) / (drag(101325) - c.airDrag), 0.608, 0.005);
        const auto cooled = [&](double p) { RadiatorCore r; r.reset(363); for (int n = 0; n < 4000; ++n) r.step(s, 0.005, 3e-3, 363, 298.15, p, 12, 1040.0 * 3600.0); return r.heat; };
        // Less air to warm up, 61 %, but each part of it gets warmer: heat transfer falls by only 24 %. The truth lies between the two
        check("heat a radiator gives off up there, likewise", cooled(61640) / cooled(101325), 0.685, 0.070);
        const auto oiled = [&](double p) { ThermalSystem t(s); t.reset(363, 393, 298.15); ThermalInputs in; in.rpm = 8000; in.pAmb = p; in.airSpeed = 60; in.oilFlow = 1e-3; t.step(in, 0.005); return t.qOilAir; };
        check("  and the oil cooler", oiled(61640) / oiled(101325), 0.813, 0.010);
    }
    {   // Nothing that shakes one engine may depend on another that is simulated by the same thread
        const auto shaken = [&](bool company) {
            auto e = running(6000, LoadMode::DynoHold); e->ctl.pedal = 1; e->ctl.dynoRpm = 6000;
            auto other = running(3000, LoadMode::DynoHold); other->ctl.dynoRpm = 3000;
            double most = 0;
            for (int n = 0; n < 4800; ++n) { e->step(); if (company) other->step(); if (n > 2400) most = std::max(most, std::fabs(e->mount.moment[0])); }
            return most;
        };
        auto fresh = running(6000, LoadMode::Neutral);          // put together at speed, as when Build makes a new engine out of a running one
        double jolt = 0;
        for (int n = 0; n < 480; ++n) { fresh->step(); jolt = std::max(jolt, std::fabs(fresh->mount.rot[0]) / kDeg); }
        check("roll of an engine that begins at 6,000 rpm", jolt, 0, 0.3, "deg");
        const double alone = shaken(false);
        check("moment on the mounts with a second engine running", shaken(true) / alone, 1, 1e-9);
    }

    // Independent engine runs, executed in parallel.
    const double pts[] = {3700, 5000, 6800, 8700, 9000};
    Result r[5];
    Setup su; su.settle = 1.3; su.measure = 0.35;
    double revT = 0, idle = 0, idleLo = 0, idleHi = 0, restart = 0, motored = 0, cut = 0, t100 = 0, staged = 0, vTop = 0, boilT = 0, rad = 0, low = 1e9, lowAt = 0, peakAt = 0;
    double sagStart = 0, sagLift = 0, misfires = 0, rub[2]{};
    // How far the revs drop below the idle the ECU is asking for, over the next seconds
    const auto sag = [](Engine& e, double seconds) {
        double worst = 0;
        for (long n = long(seconds / e.dt); n > 0; --n) { e.step(); worst = std::max(worst, e.ecu.idleTarget - e.rpm()); }
        return worst;
    };
    auto jobs = [&](size_t k) {
        if (k < 5) { r[k] = measure(su, pts[k]); return; }
        if (k == 5) {            // free revving, warm engine, throttle snapped open from idle
            auto e = running(950, LoadMode::Neutral);
            e->run(3.0);
            e->ctl.pedal = 1;
            const double t = e->time;
            while (e->rpm() < 9000 && e->time - t < 3) e->step();
            revT = e->time - t;
            double top = 0;
            for (long n = long(1.0 / e->dt); n > 0; --n) { e->step(); top = std::max(top, e->rpm()); }
            cut = top;
            e->ctl.pedal = 0;                      // and let go: it has to come down to idle, not through it
            sagLift = sag(*e, 3.5);
        } else if (k == 6) {     // start from rest on the starter, settle to idle
            auto e = std::make_unique<Engine>(EngineSpec{});
            e->ctl.ignition = true; e->ctl.starter = true;
            while (e->rpm() < 520 && e->time < 4) e->step();
            restart = e->time;
            e->ctl.starter = false;
            e->run(0.5);
            for (int n = 0; n < 45; ++n) { sagStart = std::max(sagStart, sag(*e, 0.1)); for (const auto& c : e->cyl) misfires += c.last.misfire; }
            double lo = 1e9, hi = 0, sum = 0; const int N = 48000;
            for (int n = 0; n < N; ++n) { e->step(); const double v = e->rpm(); lo = std::min(lo, v); hi = std::max(hi, v); sum += v / N; }
            idle = sum; idleLo = lo; idleHi = hi;
        } else if (k == 8) {     // standing start with launch control: brake and throttle together, then release
            auto e = running(950, LoadMode::Road);
            e->run(1.5);
            e->ctl.brake = 1; e->ctl.pedal = 1;
            e->run(1.5);
            staged = e->rpm();
            e->ctl.brake = 0;
            const double t = e->time;
            while (e->car.v < 100 / 3.6 && e->time - t < 8) e->step();
            t100 = e->time - t;
        } else if (k == 9) {     // sixth gear, flat out, starting near the published top speed
            auto e = running(8700, LoadMode::Road);
            e->ctl.autoShift = false; e->ctl.pedal = 1;
            e->car.gear = e->car.target = 6; e->car.clutch = 1; e->car.wing = 1;
            e->car.v = 325 / 3.6; e->car.wheel = e->car.v / e->spec.tyreRadius * 1.03;
            e->run(9.0);
            vTop = e->car.v * 3.6;
        } else if (k == 10) {    // heat balance at full power: the cooling system has to cope
            auto e = running(8000, LoadMode::DynoHold);
            e->ctl.dynoRpm = 8000; e->ctl.pedal = 1; e->ctl.thermalRate = 60;
            e->run(4.0);
            boilT = e->thermal.mixT - 273.15; rad = e->thermal.qRad * 1e-3;
        } else if (k == 11) {    // the maker claims 90 % of peak torque everywhere from 3,700 to 9,000 rpm
            auto e = running(3300, LoadMode::DynoSweep);
            e->ctl.sweepFrom = 3300; e->ctl.sweepTo = 9100; e->ctl.sweepRate = 1000; e->ctl.pedal = 1; e->comb.cyclic = 0;
            while (!e->sweepDone && e->time < 12) e->step();
            double top = 0;
            for (const DynoPoint& p : e->dyno) { if (p.rpm > 3700 && p.rpm < 9000 && p.torque < low) { low = p.torque; lowAt = p.rpm; } if (p.torque > top) { top = p.torque; peakAt = p.rpm; } }
        } else if (k >= 12) {    // friction torque of the engine as it is, and with narrower cylinders
            Setup q = su; q.settle = 1.6; if (k == 13) q.spec.bore = 0.078;
            rub[k - 12] = measure(q, 6000, [](Engine& e) { e.comb.cyclic = 0; e.ctl.thermalRate = 60; }).m.fmep * q.spec.displacement();
        } else {                 // no fuel, no spark: the dyno has to drive it
            auto e = running(3000, LoadMode::DynoHold);
            e->ctl.dynoRpm = 3000; e->ctl.pedal = 1;
            for (bool& b : e->ctl.cylOff) b = true;
            e->run(1.0);
            motored = e->metrics.torque;
        }
    };
    parallel(14, 4, jobs);

    std::printf("Published performance\n");
    for (int k = 0; k < 5; ++k) if (!r[k].error.empty()) { ++fails; std::printf("  FAIL %.0f rpm: %s\n", pts[k], r[k].error.c_str()); }
    check("torque at 6,800 rpm", r[2].m.torque, PublishedData::torqueNm, 0.04 * 480, "N m");
    check("power at 8,700 rpm", r[3].m.powerKW, PublishedData::powerKW, 0.04 * 412, "kW");
    check("90 % torque at 3,700 rpm (432 or more)", std::min(r[0].m.torque, 432.0), 432, 13, "N m");
    check("90 % torque at 9,000 rpm (432 or more)", std::min(r[4].m.torque, 432.0), 432, 13, "N m");
    check("lowest torque from 3,700 to 9,000 rpm (432 or more)", std::min(low, 432.0), 432, 13, "N m");
    std::printf("       found at %.0f rpm; torque peaks at %.0f rpm (published 6,800)\n", lowAt, peakAt);
    check("idle to 9,000 rpm, free revving", revT, PublishedData::idleToRedline, 0.12, "s");

    std::printf("Plausibility against general engine data\n");
    check("volumetric efficiency at peak torque", r[2].m.ve, 1.02, 0.08);
    check("brake specific fuel consumption at peak power", r[3].m.bsfc, 295, 25, "g/kWh");
    check("friction mean effective pressure at 9,000 rpm", r[4].m.fmep * 1e-5, 2.0, 0.4, "bar");
    check("exhaust temperature at peak power", r[3].m.egt, 1250, 130, "K");
    check("peak cylinder pressure at peak torque", r[2].m.pMax * 1e-5, 88, 14, "bar");
    {   // Where the fuel energy goes: shaft, cylinder walls, exhaust (sensible + unburned), friction and pumping
        const Metrics& m = r[3].m;
        const double unburned = std::max(0.0, 1 - std::min(1.0, m.lambda)) + 0.018;
        const double fric = m.fmep * EngineSpec{}.displacement() * m.rpm / 120;
        check("first-law balance at peak power", (m.powerKW * 1e3 + m.qCool + m.qExhaust + fric) / m.qFuel + unburned, 1.0, 0.035);
    }

    double gap = 0;       // work done by the gas, less pumping and friction, must be what arrives at the shaft
    for (const Result& q : r) gap = std::max(gap, std::fabs((q.m.imep + q.m.pmep - q.m.fmep) / (q.m.torque * 4 * kPi / s.displacement()) - 1) * 100);
    check("work balance from gas to shaft, worst speed", gap, 0, 1.0, "%");

    std::printf("Transients\n");
    check("starter to first sustained running", restart, 0.6, 0.5, "s");
    check("after the start, lowest below the idle asked for", sagStart, 0, 60, "rpm");
    check("after the start, misfires", misfires, 0, 0);
    check("off the limiter to idle, lowest below the idle asked for", sagLift, 0, 80, "rpm");
    check("idle speed", idle, s.idleRpm, 60, "rpm");
    check("idle swing", idleHi - idleLo, 60, 60, "rpm");
    check("limiter holds the free-revving engine", cut, s.fuelCut, 150, "rpm");
    // Smaller rings and skirts rub less; bearings, pumps and valve gear stay as they are
    check("friction with a bore of 78 mm against that with 88", rub[1] / rub[0], 0.955, 0.030);
    // Friction, pumping and compression losses of a warm gasoline engine at 3,000 rpm: 1.3 to 1.9 bar.
    check("motored mean effective pressure at 3,000 rpm", -motored * 4 * kPi / s.displacement() * 1e-5, 1.6, 0.3, "bar");
    std::printf("Car\n");
    check("engine speed held for launch", staged, s.launchRpm, 500, "rpm");
    check("0 to 100 km/h", t100, PublishedData::zeroTo100, 0.35, "s");
    check("top speed", vTop, PublishedData::topSpeed, 6, "km/h");
    check("first gear at 9,000 rpm", 9000 * kRpm / (s.primaryGear * s.gears[0] * s.finalDrive) * s.tyreRadius * 3.6, PublishedData::firstGearMax, 1.5, "km/h");
    std::printf("Cooling\n");
    check("coolant temperature after minutes at 8,000 rpm", boilT, 95, 14, "C");
    check("heat given off by the radiators", rad, 190, 60, "kW");
    std::printf(fails ? "\n%d FAILED" : "\nAll engine tests passed", fails);
    std::printf("  (%.1f s)\n", std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    return fails ? 1 : 0;
}
