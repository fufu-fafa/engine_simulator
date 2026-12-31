// Validation of the Panigale V4 R: its geometry against what is published, the engine against Ducati's figures and Cycle
// World's dynamometer, the motorcycle against MotoStatz's stopwatch, and whether it behaves like a desmodromic Twin Pulse V4.
#include <chrono>
#include <cstdio>
#include "../tools/bench.h"
using namespace bench;

static int fails = 0;
static void check(const char* name, double got, double want, double tol, const char* unit = "") {
    const bool ok = std::fabs(got - want) <= tol;
    if (!ok) ++fails;
    std::printf("  %s %-66s %10.4g  expected %9.4g +- %-7.3g %s\n", ok ? "PASS" : "FAIL", name, got, want, tol, unit);
}

static std::unique_ptr<Engine> running(double rpm, LoadMode mode, const EngineSpec& s = panigaleV4R()) {
    auto e = std::make_unique<Engine>(s);
    e->ctl.ignition = true; e->ctl.mode = mode; e->ctl.dynoRpm = rpm;
    for (double& o : e->om) o = rpm * kRpm;
    return e;
}

int main() {
    const auto t0 = std::chrono::steady_clock::now();
    const EngineSpec s = panigaleV4R();
    using P = V4rData;
    std::printf("Geometry\n");
    check("displacement", s.displacement() * 1e6, 998, 1, "cc");
    {
        const SliderCrank k(s);
        check("compression ratio", (k.Vc + k.Ap * s.stroke) / k.Vc, 14.0, 1e-9);
        const double want[4] = {0, 90, 290, 380};                  // front left, rear left, front right, rear right
        double off = 0, up = 0;
        for (int i = 0; i < 4; ++i) {
            off = std::max(off, std::fabs(fireAngle(s, i) / kDeg - want[i]));
            // Each pin has to point along the bore of the cylinder that fires: at its bank, on the side that bank leans to
            const int b = cylLayout(s, i).bank;
            up = std::max(up, std::fabs(wrapSym(pinAngle0(s, cylLayout(s, i).thr) + fireAngle(s, i) - (b ? 1 : -1) * 45 * kDeg, 2 * kPi)));
        }
        check("ignition points, worst deviation from 0, 90, 290, 380", off, 0, 1e-9, "deg");
        check("crank pin in line with the bore at every firing", up, 0, 1e-9, "rad");
        check("crank pins offset by", std::fabs(wrapSym(pinAngle0(s, 0) - pinAngle0(s, 1), 2 * kPi)) / kDeg, 70, 1e-9, "deg");
        // Turning from the front bank (+Z) over the top to the rear one, the crank goes against the wheels of a bike that rides towards +Z
        const double a = pinAngle0(s, 0) + fireAngle(s, 0), b = pinAngle0(s, 0) + fireAngle(s, 1);
        check("the pin sweeps from the front bank to the rear one", (b - a) / kDeg, 90, 1e-9, "deg");
        const auto edge = [](const ValveSpec& v, double centre, double side) { const CamProfile c(v); double x = 0, y = 1, dy; while (y > 0.3e-3) { x += 0.01 * kDeg; c.eval(x, y, dy); } return centre + side * x / kDeg; };
        check("intake opens before top dead centre", -edge(s.intake, s.inPhaseMin, -1), 18, 0.5, "deg");
        check("intake closes after bottom dead centre", edge(s.intake, s.inPhaseMin, 1) - 180, 57.5, 0.5, "deg");
        check("exhaust opens before bottom dead centre", edge(s.exhaust, s.exPhaseMin, 1) - 180, 60, 0.5, "deg");
        check("exhaust closes after top dead centre", -edge(s.exhaust, s.exPhaseMin, -1), 27, 0.5, "deg");
        check("speed in first at 5,000 rpm (MotoStatz: 28.8 mph)", 5000 * kRpm / (s.primaryGear * s.gears[0] * s.finalDrive) * s.tyreRadius * 2.23694, 28.8, 0.3, "mph");
        check("speed in sixth at 5,000 rpm (MotoStatz: 62.4 mph)", 5000 * kRpm / (s.primaryGear * s.gears[5] * s.finalDrive) * s.tyreRadius * 2.23694, 62.4, 0.6, "mph");
        check("air box, both sides of the filter", (s.plenumVol + s.airboxVol) * 1e3, 12.8, 1e-9, "l");
    }

    // Independent engine runs, executed in parallel
    double peakP = 0, peakPAt = 0, peakT = 0, peakTAt = 0, openKW = 0, openNm = 0, raceKW = 0, raceNm = 0, jump = 0, start = 0, misfires = 0, idle = 0, meanLo = 1e9, meanHi = 0;
    double revT = 0, top = 0, sag = 0, held = 0, t200 = 0, tq = 0, vq = 0, vTop = 0, rpmTop = 0, water = 0, oil = 0, motored = 0, cold = 0, coldLow = 1e9, books = 0, lag = 0, pull = 0, first = 0, second = 0, gearCut[2] = {0, 0};
    double knock = 0;
    int floats = 0, springs = 0; bool lifted = false;
    Result r[3];
    const double pts[3] = {8000, P::torqueRpm, P::powerRpm};
    parallel(16, 4, [&](size_t k) {
        if (k < 3) { Setup u; u.spec = s; u.settle = 1.0; u.measure = 0.25; r[k] = measure(u, pts[k]);
            if (k == 1) { auto e = running(pts[1], LoadMode::DynoHold); e->ctl.pedal = 1; e->ctl.thermalRate = 25; e->run(1.5); for (int c = 0; c < 4; ++c) knock += e->ecu.knockRetard[c] / 4; }      // 14 to 1 on 98 octane: at the edge, not beyond
        } else if (k == 3 || k == 4 || k == 15) {     // full-load sweep, as the app runs it; with the straight pipe; with the racing exhaust
            EngineSpec q = s; q.exhaustFit = k == 3 ? ExhaustFit::Stock : k == 4 ? ExhaustFit::Straight : ExhaustFit::Race;
            auto e = running(k == 3 ? 9500 : 10500, LoadMode::DynoSweep, q);
            e->ctl.sweepFrom = k == 3 ? 9500 : 10500; e->ctl.sweepTo = s.sweepTop(); e->ctl.sweepRate = 1200; e->ctl.pedal = 1; e->comb.cyclic = 0;
            while (!e->sweepDone && e->time < 9) e->step();
            const auto curve = [&](double rpm, bool power) { double w = 0, p = 0; for (const DynoPoint& d : e->dyno) { const double g = std::exp(-sqr((d.rpm - rpm) / 120)); w += g; p += g * double(power ? d.power : d.torque); } return w > 0.5 ? p / w : 0.0; };
            for (double n = k == 3 ? 9800 : 10800; n < s.sweepTop(); n += 50) {
                const double p = curve(n, true), t = curve(n, false);
                if (k == 4) { openKW = std::max(openKW, p); openNm = std::max(openNm, t); continue; }
                if (k == 15) { raceKW = std::max(raceKW, p); raceNm = std::max(raceNm, t); continue; }
                if (p > peakP) { peakP = p; peakPAt = n; } if (t > peakT) { peakT = t; peakTAt = n; }
            }
            if (k == 3) jump = std::fabs(curve(s.hornRpm + 250, false) - curve(s.hornRpm - 250, false));
        } else if (k == 5) {     // start on the starter, settle to idle
            auto e = std::make_unique<Engine>(s); e->ctl.ignition = e->ctl.starter = true;
            while (e->rpm() < s.startedRpm && e->time < 4) e->step();
            start = e->time; e->ctl.starter = false; e->run(2.5);
            double was[4]; const int n = 48000 * 5;
            for (int i = 0; i < n; ++i) {
                for (int c = 0; c < 4; ++c) was[c] = e->cyl[c].phi;
                e->step(); idle += e->rpm() / n;
                for (int c = 0; c < 4; ++c) if (was[c] < kPi && e->cyl[c].phi >= kPi) { misfires += e->cyl[c].last.misfire; meanLo = std::min(meanLo, e->ecu.strideRpm); meanHi = std::max(meanHi, e->ecu.strideRpm); }
            }
        } else if (k == 6) {     // throttle snapped open from idle, held on the limiter, let go
            auto e = running(3000, LoadMode::Neutral); e->run(3.0); e->ctl.pedal = 1; const double t = e->time;
            while (e->rpm() < 15000 && e->time - t < 3) e->step();
            revT = e->time - t;
            for (long n = long(1.0 / e->dt); n > 0; --n) { e->step(); top = std::max(top, e->rpm()); }
            e->ctl.pedal = 0;
            for (long n = long(3.5 / e->dt); n > 0; --n) { e->step(); sag = std::max(sag, e->ecu.idleTarget - e->ecu.speed(*e)); }
        } else if (k == 7) {     // standing start: brake and throttle together, then release
            auto e = running(3000, LoadMode::Road); e->run(2.0); e->ctl.brake = 1; e->ctl.pedal = 1; e->run(1.0); held = e->rpm(); e->ctl.brake = 0;
            const double t = e->time, d0 = e->car.distance;
            while (e->time - t < 12 && !tq) { e->step(); const double v = e->car.v * 3.6; if (!t200 && v > 200) t200 = e->time - t; if (e->car.distance - d0 > 402.336) { tq = e->time - t; vq = v; } lifted |= e->car.wheelie; }
        } else if (k == 8) {     // sixth gear, flat out
            auto e = running(15800, LoadMode::Road); e->ctl.autoShift = false; e->ctl.pedal = 1; e->car.gear = e->car.target = 6; e->car.clutch = 1; e->car.v = 312 / 3.6; e->car.wheel = e->car.v / s.tyreRadius * 1.03;
            e->run(6.0); vTop = e->car.v * 3.6; rpmTop = e->rpm();
        } else if (k == 9) {     // heat balance at full power; and the drag of the dead engine
            auto e = running(14000, LoadMode::DynoHold); e->ctl.dynoRpm = 15000; e->ctl.pedal = 1; e->ctl.thermalRate = 60; e->run(2.5); water = e->thermal.mixT - 273.15; oil = e->thermal.oilGallery - 273.15;
            auto d = running(6000, LoadMode::DynoHold); d->ctl.pedal = 1; for (bool& b : d->ctl.cylOff) b = true; d->run(0.8); motored = d->metrics.torque;
        } else if (k == 10) {    // cold start in the frost
            auto e = std::make_unique<Engine>(s); e->ctl.Tamb = 253.15; e->reset(false); e->ctl.ignition = true;
            for (int n = 0; n < 7000; ++n) { e->ctl.starter = n < 4000 && e->time < 4 && (e->rpm() < s.startedRpm && cold == 0); if (e->rpm() >= s.startedRpm) cold = 1; e->run(0.001); if (n > 4000) coldLow = std::min(coldLow, e->ecu.speed(*e)); }
            cold = e->ecu.speed(*e);
        } else if (k == 11) {    // at its limit, then revved far beyond: the closing rockers hold on to the valves; the same engine with springs would not
            {
                auto e = running(s.topCut, LoadMode::DynoHold); e->ctl.pedal = 1; e->ctl.limiter = 30000; e->run(0.05);
                for (int n = 0; n < 9600; ++n) { e->step(); for (const auto& c : e->cylinders()) { lag = std::max(lag, std::max(c.inV.y - std::max(0.0, c.inCam), c.exV.y - std::max(0.0, c.exCam))); pull = std::min(pull, std::min(c.inV.contact, c.exV.contact)); } }
            }
            for (int spring = 0; spring < 2; ++spring) {
                EngineSpec q = s; if (spring) { q.desmo = false; q.intake.springRate = q.exhaust.springRate = 24e3; q.intake.preload = q.exhaust.preload = 190; }
                auto e = running(19000, LoadMode::DynoHold, q); e->ctl.pedal = 1; e->ctl.limiter = 30000;
                e->run(0.05);            // the crank was set spinning in an instant: let the valves settle
                for (int n = 0; n < 9600; ++n) { e->step(); for (const auto& c : e->cylinders()) { (spring ? springs : floats) += c.inV.floating || c.exV.floating; } }
            }
        } else if (k == 12) {    // the limit is 16,000 rpm in the lower gears and 16,500 in sixth
            for (int g = 0; g < 2; ++g) {
                auto e = running(15000, LoadMode::Road); e->ctl.autoShift = false; e->ctl.pedal = 1; e->car.gear = e->car.target = g ? 6 : 3; e->car.clutch = 1;
                e->car.wheel = 15000 * kRpm / e->car.ratio(s); e->car.v = e->car.wheel * s.tyreRadius; e->spec.cd = e->spec.cdWing = 0.2;
                e->run(2.5); for (int n = 0; n < 48000; ++n) { e->step(); gearCut[g] = std::max(gearCut[g], e->rpm()); }
            }
        } else if (k == 13) {    // where the fuel's energy goes at peak power
            auto e = running(P::powerRpm, LoadMode::DynoHold); e->ctl.pedal = 1; e->ctl.thermalRate = 25; e->run(1.2);
            const double full = e->ctl.pAmb / (kRAir * e->ctl.Tamb) * s.sweptVol(), turns = 60;
            for (int n = 0; n < turns; ++n) {
                e->run(120.0 / P::powerRpm); const Metrics& m = e->metrics; double air = 0; for (const auto& c : e->cylinders()) air += c.last.air / full / s.cylinders;
                const double kept = air / m.ve * m.airflow / (m.fuelflow * kAFs) / m.lambda, burned = kept * std::min(1.0, m.lambda) * (1 - e->comb.crevice);
                books += ((m.powerKW * 1e3 + m.qCool + m.qExhaust + m.fmep * s.displacement() * m.rpm / 120) / m.qFuel + 1 - burned) / turns;
            }
        } else {                 // first-order shaking force: a 90-degree V with the right counterweights has none
            auto e = running(9000, LoadMode::DynoHold); e->ctl.pedal = 0.5; e->run(0.4);
            double c1 = 0, s1 = 0, c2 = 0, s2 = 0; const int n = 9600;
            for (int i = 0; i < n; ++i) { e->step(); const double f = e->mount.force[2]; c1 += f * std::cos(e->theta); s1 += f * std::sin(e->theta); c2 += f * std::cos(2 * e->theta); s2 += f * std::sin(2 * e->theta); }
            const double mR = s.recipMass() * s.crankR() * sqr(9000 * kRpm);
            first = 2 * std::hypot(c1, s1) / n / mR; second = 2 * std::hypot(c2, s2) / n / mR;
        }
    });

    std::printf("Engine against Ducati's figures (the exhaust, ports and trumpets were fitted to these)\n");
    for (int k = 0; k < 3; ++k) if (!r[k].error.empty()) { ++fails; std::printf("  FAIL %.0f rpm: %s\n", pts[k], r[k].error.c_str()); }
    check("peak power", peakP, P::powerKW, 0.04 * P::powerKW, "kW");
    // Ducati has the peak at 15,250 rpm and Cycle World found it at 15,820. Here the top of the curve is flat and its highest
    // point comes later, so what counts is the power where Ducati's peak is, and how little is added beyond it
    check("power at 15,250 rpm", r[2].m.powerKW, P::powerKW, 0.03 * P::powerKW, "kW");
    check("  and the highest anywhere, against that", peakP / r[2].m.powerKW, 1.0, 0.025);
    std::printf("       found at %.0f rpm\n", peakPAt);
    check("peak torque", peakT, P::torqueNm, 0.05 * P::torqueNm, "N m");
    check("  at", peakTAt, P::torqueRpm, 900, "rpm");
    check("at the rear wheel (Cycle World: 152.1)", peakP * P::wheelShare, P::wheelKW, 0.05 * P::wheelKW, "kW");
    check("torque steps when the horns are raised by", jump, 0, 4, "N m");
    std::printf("With the racing exhaust, against Ducati's figures for its own, which has other headers and an engine map to go with it; nothing was fitted to this\n");
    check("peak power", raceKW, P::raceKW, 0.06 * P::raceKW, "kW");
    check("peak torque", raceNm, P::raceNm, 0.09 * P::raceNm, "N m");
    check("  more power than stock", raceKW - peakP, 7, 6, "kW");
    check("straight-piped, power against that", openKW, raceKW, 5, "kW");
    check("  and torque", openNm, raceNm, 6, "N m");
    std::printf("Plausibility against general engine data\n");
    check("volumetric efficiency at 11,500 rpm", r[1].m.ve, 1.13, 0.08);
    check("brake specific fuel consumption at peak power", r[2].m.bsfc, 295, 25, "g/kWh");
    check("friction mean effective pressure at 15,250 rpm", r[2].m.fmep * 1e-5, 2.9, 0.5, "bar");
    check("exhaust temperature at peak power", r[2].m.egt, 1270, 130, "K");
    check("peak cylinder pressure at 11,500 rpm, in terms of the mean one", r[1].m.pMax / r[1].m.imep, 5.5, 0.9);
    check("spark held back against knock at 11,500 rpm", knock, 4, 4, "deg");
    check("first-law balance at peak power", books, 1.0, 0.035);
    {
        double gap = 0; for (const Result& q : r) gap = std::max(gap, std::fabs((q.m.imep + q.m.pmep - q.m.fmep) / (q.m.torque * 4 * kPi / s.displacement()) - 1) * 100);
        check("work balance from gas to shaft, worst speed", gap, 0, 1.0, "%");
    }
    check("motored mean effective pressure at 6,000 rpm", -motored * 4 * kPi / s.displacement() * 1e-5, 2.4, 0.5, "bar");
    check("first-order shaking force, share of one cylinder's", first, 0, 0.03);
    check("second-order shaking force, share of one cylinder's", second, 0.38, 0.25);
    std::printf("Desmodromic valves\n");
    check("at 16,500 rpm, furthest a valve lags behind its opening lobe", lag * 1e3, 0.25, 0.20, "mm");
    check("  strongest pull of a closing rocker", -pull, 1200, 900, "N");
    check("at 19,000 rpm, steps with a valve afloat", floats, 0, 0);
    check("  with springs of a road engine instead, a valve floats", springs > 0, 1, 0);
    std::printf("Transients\n");
    check("starter to running", start, 0.6, 0.4, "s");
    check("idle speed", idle, s.idleRpm, 90, "rpm");
    check("idle swing from cycle to cycle", meanHi - meanLo, 300, 300, "rpm");
    check("idle misfires in five seconds", misfires, 0, 2);
    check("20 degrees of frost: running after 7 s", cold, 2200, 500, "rpm");
    check("  and never below", coldLow, 2000, 700, "rpm");
    check("idle to 15,000 rpm, free revving", revT, 0.35, 0.12, "s");
    check("limiter holds the free-revving engine", top, s.fuelCut, 350, "rpm");
    check("off the limiter to idle, lowest below the idle asked for", sag, 0, 450, "rpm");
    check("highest speed on the limiter in third gear", gearCut[0], s.fuelCut, 200, "rpm");
    check("highest speed on the limiter in sixth", gearCut[1], s.topCut, 200, "rpm");
    std::printf("Motorcycle (MotoStatz timed 7.09 s to 200 km/h and a quarter mile in 9.95 s at 159 mph; no rider launches like this)\n");
    check("engine speed held for launch", held, s.launchRpm, 700, "rpm");
    check("the front wheel gets light and the power is held back", lifted, 1, 0);
    check("0 to 200 km/h", t200, 6.3, 0.8, "s");
    check("quarter mile", tq, 9.7, 0.35, "s");
    check("  speed at its end (159 mph)", vq, 256, 6, "km/h");
    check("top speed (198 mph)", vTop, P::topSpeed, 6, "km/h");
    check("  engine speed there", rpmTop, 16200, 400, "rpm");
    check("coolant temperature after minutes at 15,000 rpm", water, 97, 12, "C");
    check("oil temperature after minutes at 15,000 rpm", oil, 105, 20, "C");
    std::printf(fails ? "\n%d FAILED" : "\nAll V4 R tests passed", fails);
    std::printf("  (%.1f s)\n", std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    return fails ? 1 : 0;
}
