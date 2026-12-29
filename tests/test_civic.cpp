// Validation of the K24A2 in the Civic: the engine as Honda built it against its rating, the race engine against what was
// published about Dave Pratte's car, and whether it behaves like a four-cylinder with a single throttle and VTEC.
#include <chrono>
#include <cstdio>
#include <mutex>
#include "../tools/bench.h"
using namespace bench;

static int fails = 0;
static void check(const char* name, double got, double want, double tol, const char* unit = "") {
    const bool ok = std::fabs(got - want) <= tol;
    if (!ok) ++fails;
    std::printf("  %s %-62s %10.4g  expected %9.4g +- %-7.3g %s\n", ok ? "PASS" : "FAIL", name, got, want, tol, unit);
}

// The engine of the 2004 Acura TSX. Camshafts from MotoIQ's measurements (210 and 212 degrees at 0.050 inch, 11.45 and
// 11.5 mm); what the car breathes through is estimated: air box, cast manifold, catalyst, a 57 mm pipe, two silencers
static EngineSpec asHondaBuiltIt() {
    EngineSpec s = civicK24();
    s.intake.lift = 0.01145; s.intake.duration = 269; s.exhaust.lift = 0.0115; s.exhaust.duration = 271.5;
    s.intake.springRate = s.exhaust.springRate = 32e3;
    s.intakeLow = {0.0089, 262}; s.exhaustLow = {0.0088, 262}; s.vtecRpm = 6000; s.fuelCut = 7600;
    s.inPhaseMin = 95; s.inPhaseMax = 120; s.exPhaseMin = s.exPhaseMax = 113;
    s.trumpetLen = 0.310; s.plenumVol = 0.00165;                // the manifold's own dimensions
    s.intake.flowMax = 0.80; s.exhaust.flowMax = 0.685;
    s.ductDia = 0.066; s.ductLen = 0.6; s.filterDrag = 5000;
    s.primaryLen = 0.32; s.secondaryLen = 0.20; s.primaryDia = s.primaryDia2 = 0.041; s.secondaryDia = 0.045; s.collectorDia = 0.052; s.pipeDia = s.tipDia = 0.053;
    s.subHoles = 0.12;
    return s;
}
static void catalyst(Engine& e) {
    const Pipe& q = e.net.pipes[size_t(e.iExh[0])];
    for (int k = 0; k < q.n; ++k) if (const double x = (k + 0.5) * q.dx; x > 0.45 && x < 0.57) e.net.lin[q.o + k] = 1500;
}

static std::unique_ptr<Engine> running(double rpm, LoadMode mode) {
    auto e = std::make_unique<Engine>(civicK24());
    e->ctl.ignition = true; e->ctl.mode = mode;
    for (double& o : e->om) o = rpm * kRpm;
    return e;
}

int main() {
    const auto t0 = std::chrono::steady_clock::now();
    const EngineSpec s = civicK24();
    std::printf("Geometry\n");
    check("displacement", s.displacement() * 1e6, 2354, 1, "cc");
    check("height of the deck above the crank", s.deckHeight() * 1e3, 231.5, 0.01, "mm");
    {
        const SliderCrank k(s);
        check("compression ratio", (k.Vc + k.Ap * s.stroke) / k.Vc, 10.5, 1e-9);
        double gap = 0, err = 0;
        for (int i = 0; i < s.cylinders; ++i) {
            const double a = fireAngle(s, s.firingOrder[i] - 1), b = i + 1 < s.cylinders ? fireAngle(s, s.firingOrder[i + 1] - 1) : 4 * kPi;
            gap = std::max(gap, std::fabs((b - a) / kDeg - 180));
            err = std::max(err, std::fabs(wrapSym(pinAngle0(s, cylLayout(s, i).thr) + fireAngle(s, i), 2 * kPi)));
        }
        check("firing interval deviation from half a turn", gap, 0, 1e-9, "deg");
        check("crank pin upright at every firing TDC", err, 0, 1e-9, "rad");
        check("cylinders 1 and 4 rise together", std::fabs(wrapSym(pinAngle0(s, 0) - pinAngle0(s, 3), 2 * kPi)), 0, 1e-9, "rad");
        // The lobes have to be the published ones where their maker measured them
        const auto at1mm = [](const ValveSpec& v) { const CamProfile c(v); double a = 0, y = 1, dy; while (y > 1e-3) { a += 0.01 * kDeg; c.eval(a, y, dy); } return 2 * a / kDeg; };
        check("intake lobe open at 1 mm (Skunk2: 278)", at1mm(s.intake), 278, 0.3, "deg");
        check("exhaust lobe open at 1 mm (Skunk2: 282)", at1mm(s.exhaust), 282, 0.3, "deg");
    }

    // Independent engine runs, executed in parallel
    double honda[2] = {0, 0}, peak = 0, peakAt = 0, shape = 0, shapeAt = 0, dip = 0, best = 0, start = 0, sagStart = 0, misfires = 0, idle = 0, idleLo = 1e9, idleHi = 0;
    double revT = 0, top = 0, sagLift = 0, motored = 0, held = 0, t100 = 0, vTop = 0, water = 0, rad = 0, cold = 0, engaged = 0, released = 0, mixed = 0, tip = 0, books = 0, lost = 0;
    Result r[3];
    const double pts[3] = {4500, 6800, 7600};
    std::string bad;
    const auto sag = [](Engine& e, double seconds) { double worst = 0; for (long n = long(seconds / e.dt); n > 0; --n) { e.step(); worst = std::max(worst, e.ecu.idleTarget - e.rpm()); } return worst; };
    parallel(15, 4, [&](size_t k) {
        if (k < 2) {             // as Honda built it, each speed with the best of four cam angles, as the factory's own map would have
            const double rpm = k ? 6800 : 4500;
            for (double in : {96.0, 104.0, 112.0, 119.0}) { Setup u; u.spec = asHondaBuiltIt(); u.settle = 0.6; u.measure = 0.15; u.inP = in; honda[k] = std::max(honda[k], measure(u, rpm, catalyst).m.torque); }
        } else if (k < 5) { Setup u; u.spec = civicK24(); u.settle = 1.0; u.measure = 0.3; r[k - 2] = measure(u, pts[k - 2]);
        } else if (k == 5) {     // full-load sweep, as the app runs it
            auto e = running(3300, LoadMode::DynoSweep);
            e->ctl.sweepFrom = 3300; e->ctl.sweepTo = s.sweepTop(); e->ctl.sweepRate = 900; e->ctl.pedal = 1; e->comb.cyclic = 0;
            while (!e->sweepDone && e->time < 9) e->step();
            const auto power = [&](double rpm) { double w = 0, p = 0; for (const DynoPoint& q : e->dyno) { const double g = std::exp(-sqr((q.rpm - rpm) / 90)); w += g; p += g * q.power; } return w > 0.5 ? p / w : 0.0; };
            for (double n = 3500; n < s.sweepTop(); n += 25) { if (const double p = power(n); p > peak) { peak = p; peakAt = n; } if (n > 3700 && n < 7700) { double T = power(n) * 1e3 / (n * kRpm); best = std::max(best, T); dip = dip ? std::min(dip, T) : T; } }
            for (int j = 0; j < 7; ++j) { const double d = power(CivicData::rpm[j]) / peak - CivicData::wheel[j] / 233.0; if (std::fabs(d) > std::fabs(shape)) { shape = d; shapeAt = CivicData::rpm[j]; } }
        } else if (k == 6) {     // start on the starter, settle to idle
            auto e = std::make_unique<Engine>(civicK24()); e->ctl.ignition = e->ctl.starter = true;
            while (e->rpm() < 520 && e->time < 4) e->step();
            start = e->time; e->ctl.starter = false; e->run(1.5);
            for (int n = 0; n < 40; ++n) { sagStart = std::max(sagStart, sag(*e, 0.1)); if (n > 9) for (const auto& c : e->cylinders()) misfires += c.last.misfire; }
            for (int n = 0; n < 48000; ++n) { e->step(); const double v = e->rpm(); idleLo = std::min(idleLo, v); idleHi = std::max(idleHi, v); idle += v / 48000; }
        } else if (k == 7) {     // throttle snapped open from idle, held on the limiter, let go
            auto e = running(950, LoadMode::Neutral); e->run(3.0); e->ctl.pedal = 1; const double t = e->time;
            while (e->rpm() < s.redline && e->time - t < 3) e->step();
            revT = e->time - t;
            for (long n = long(1.0 / e->dt); n > 0; --n) { e->step(); top = std::max(top, e->rpm()); }
            e->ctl.pedal = 0; sagLift = sag(*e, 3.5);
        } else if (k == 8) {     // standing start: brake and throttle together, then release
            auto e = running(950, LoadMode::Road); e->run(1.5); e->ctl.brake = 1; e->ctl.pedal = 1; e->run(1.5); held = e->rpm(); e->ctl.brake = 0; const double t = e->time;
            while (e->car.v < 100 / 3.6 && e->time - t < 9) e->step();
            t100 = e->time - t;
        } else if (k == 9) {     // sixth gear, flat out
            auto e = running(7600, LoadMode::Road); e->ctl.autoShift = false; e->ctl.pedal = 1; e->car.gear = e->car.target = 6; e->car.clutch = 1; e->car.v = 215 / 3.6; e->car.wheel = e->car.v / s.tyreRadius * 1.03;
            e->run(7.0); vTop = e->car.v * 3.6;
        } else if (k == 10) {    // heat balance at full power; and the drag of the dead engine
            auto e = running(7500, LoadMode::DynoHold); e->ctl.dynoRpm = 7500; e->ctl.pedal = 1; e->ctl.thermalRate = 60; e->run(3.5); water = e->thermal.mixT - 273.15; rad = e->thermal.qRad * 1e-3;
            auto d = running(3000, LoadMode::DynoHold); d->ctl.dynoRpm = 3000; d->ctl.pedal = 1; for (bool& b : d->ctl.cylOff) b = true; d->run(1.0); motored = d->metrics.torque;
        } else if (k == 11) {    // cold start in the frost
            auto e = std::make_unique<Engine>(civicK24()); e->ctl.Tamb = 253.15; e->reset(false); e->ctl.ignition = true;
            for (int n = 0; n < 7000; ++n) { e->ctl.starter = n < 4000 && e->rpm() < 560; e->run(0.001); }
            cold = e->rpm();
        } else if (k == 12) {    // VTEC: when it comes and goes, never half way through a lift
            auto e = running(5000, LoadMode::DynoHold); e->ctl.pedal = 1; bool was = false;
            const auto drive = [&](double from, double to) { for (int n = 0; n < 48000 * 2 && bad.empty(); ++n) { e->ctl.dynoRpm = lerpv(from, to, std::min(1.0, n / 90000.0)); const bool a[4] = {e->cyl[0].inHigh, e->cyl[1].inHigh, e->cyl[2].exHigh, e->cyl[3].exHigh}; const double y[4] = {e->cyl[0].inV.y, e->cyl[1].inV.y, e->cyl[2].exV.y, e->cyl[3].exV.y};
                e->step(); const bool b[4] = {e->cyl[0].inHigh, e->cyl[1].inHigh, e->cyl[2].exHigh, e->cyl[3].exHigh}; for (int j = 0; j < 4; ++j) if (a[j] != b[j] && y[j] > 1e-4) ++mixed;
                if (e->ecu.vtec != was) { (e->ecu.vtec ? engaged : released) = e->rpm(); was = e->ecu.vtec; } if (n % 32 == 0) bad = audit(*e); } };
            drive(5000, 7000); drive(7000, 5000);
        } else if (k == 13) {    // throttle snapped open at a light load: the plenum fills later than the plate opens
            auto e = running(2500, LoadMode::DynoHold); e->ctl.dynoRpm = 2500; e->ctl.pedal = 0.16; e->run(2.0); e->ctl.pedal = 1;
            for (int n = 0; n < 48000; ++n) { double was[4]; for (int j = 0; j < 4; ++j) was[j] = e->cyl[j].phi; e->step(); for (int j = 0; j < 4; ++j) if (was[j] < kPi && e->cyl[j].phi >= kPi) tip += e->cyl[j].last.misfire; }
        } else {                 // where the fuel's energy goes at peak power. With so much overlap some of the mixture leaves unburned
            auto e = running(7600, LoadMode::DynoHold); e->ctl.dynoRpm = 7600; e->ctl.pedal = 1; e->ctl.thermalRate = 25; e->run(1.2);
            const double full = e->ctl.pAmb / (kRAir * e->ctl.Tamb) * s.sweptVol(), turns = 40;
            for (int n = 0; n < turns; ++n) {
                e->run(120.0 / 7600); const Metrics& m = e->metrics; double air = 0; for (const auto& c : e->cylinders()) air += c.last.air / full / s.cylinders;
                const double kept = air / m.ve * m.airflow / (m.fuelflow * kAFs) / m.lambda, burned = kept * std::min(1.0, m.lambda) * (1 - e->comb.crevice);
                lost += (1 - kept) / turns; books += ((m.powerKW * 1e3 + m.qCool + m.qExhaust + m.fmep * s.displacement() * m.rpm / 120) / m.qFuel + 1 - burned) / turns;
            }
        }
    });

    std::printf("As Honda built it (rated 200 hp at 6,800 and 225 N m at 4,500 rpm); nothing was fitted to this\n");
    check("torque at 4,500 rpm", honda[0], 225, 0.04 * 225, "N m");
    check("power at 6,800 rpm", honda[1] * 6800 * kRpm * 1e-3, 149, 0.05 * 149, "kW");
    std::printf("Dave Pratte's car\n");
    for (int k = 0; k < 3; ++k) if (!r[k].error.empty()) { ++fails; std::printf("  FAIL %.0f rpm: %s\n", pts[k], r[k].error.c_str()); }
    check("power at the wheels (his Dynojet: 248)", peak * 1e3 / CivicData::hp * CivicData::wheelShare, CivicData::wheelHp, 0.05 * 248, "hp");
    std::printf("       %.0f kW at the crank, at %.0f rpm\n", peak, peakAt);
    check("shape of the curve against another K24A2's, worst place", shape, 0, 0.12, "of peak power");
    std::printf("       found at %.0f rpm\n", shapeAt);
    check("lowest torque from 3,700 to 7,700 rpm, share of the highest", dip / best, 0.93, 0.07);
    std::printf("Plausibility against general engine data\n");
    check("volumetric efficiency at 6,800 rpm", r[1].m.ve, 1.12, 0.08);
    check("brake specific fuel consumption at peak power", r[2].m.bsfc, 290, 25, "g/kWh");
    check("friction mean effective pressure at 7,600 rpm", r[2].m.fmep * 1e-5, 1.7, 0.4, "bar");
    check("exhaust temperature at peak power", r[2].m.egt, 1270, 130, "K");
    check("peak cylinder pressure at 6,800 rpm", r[1].m.pMax * 1e-5, 88, 14, "bar");
    check("first-law balance at peak power", books, 1.0, 0.035);
    check("share of the fuel blown through in the overlap", lost, 0.05, 0.035);
    {
        double gap = 0; for (const Result& q : r) gap = std::max(gap, std::fabs((q.m.imep + q.m.pmep - q.m.fmep) / (q.m.torque * 4 * kPi / s.displacement()) - 1) * 100);
        check("work balance from gas to shaft, worst speed", gap, 0, 1.0, "%");
    }
    std::printf("VTEC\n");
    if (!bad.empty()) { ++fails; std::printf("  FAIL %s\n", bad.c_str()); }
    check("the big lobes come in", engaged, s.vtecRpm, 80, "rpm");
    check("and let go again", released, s.vtecRpm - 150, 80, "rpm");
    check("changed over with a valve open", mixed, 0, 0);
    std::printf("Transients\n");
    check("starter to first sustained running", start, 0.5, 0.4, "s");
    check("after the start, lowest below the idle asked for", sagStart, 0, 60, "rpm");
    check("after the start, misfires", misfires, 0, 0);
    check("20 degrees of frost: still running after 7 s", cold, 1500, 250, "rpm");
    check("throttle snapped open at 2,500 rpm, misfires", tip, 0, 0);
    check("idle to 7,800 rpm, free revving", revT, 0.6, 0.15, "s");
    check("limiter holds the free-revving engine", top, s.fuelCut, 220, "rpm");
    check("off the limiter to idle, lowest below the idle asked for", sagLift, 0, 80, "rpm");
    check("idle speed", idle, s.idleRpm, 60, "rpm");
    check("idle swing", idleHi - idleLo, 60, 60, "rpm");
    check("motored mean effective pressure at 3,000 rpm", -motored * 4 * kPi / s.displacement() * 1e-5, 1.7, 0.3, "bar");
    std::printf("Car\n");
    check("engine speed held for launch", held, s.launchRpm, 500, "rpm");
    check("0 to 100 km/h, front wheels scrabbling (no published figure)", t100, 5.2, 0.6, "s");
    check("top speed, on the limiter in sixth", vTop, s.fuelCut * kRpm / (s.primaryGear * s.gears[5] * s.finalDrive) * s.tyreRadius * 3.6, 9, "km/h");
    check("coolant temperature after minutes at 7,500 rpm", water, 95, 14, "C");
    check("heat given off by the radiator", rad, 105, 35, "kW");
    std::printf(fails ? "\n%d FAILED" : "\nAll Civic tests passed", fails);
    std::printf("  (%.1f s)\n", std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    return fails ? 1 : 0;
}
