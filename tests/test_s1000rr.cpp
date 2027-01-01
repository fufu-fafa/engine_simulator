// Validation of the S 1000 RR: its geometry against what is published, the engine against BMW's figures and Cycle World's
// dynamometer, the motorcycle against MotoStatz's stopwatch, and whether ShiftCam does what it is there for.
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

static std::unique_ptr<Engine> running(double rpm, LoadMode mode, const EngineSpec& s = bmwS1000RR()) {
    auto e = std::make_unique<Engine>(s);
    e->ctl.ignition = true; e->ctl.mode = mode; e->ctl.dynoRpm = rpm;
    for (double& o : e->om) o = rpm * kRpm;
    return e;
}

int main() {
    const auto t0 = std::chrono::steady_clock::now();
    const EngineSpec s = bmwS1000RR();
    using P = S1000rrData;
    std::printf("Geometry\n");
    check("displacement", s.displacement() * 1e6, 999, 1, "cc");
    {
        const SliderCrank k(s);
        check("compression ratio", (k.Vc + k.Ap * s.stroke) / k.Vc, 13.3, 1e-9);
        double uneven = 0, up = 0, at[4];
        for (int i = 0; i < 4; ++i) at[cylLayout(s, i).fireIndex] = fireAngle(s, i) / kDeg;
        for (int k2 = 0; k2 < 4; ++k2) uneven = std::max(uneven, std::fabs(at[k2] - 180.0 * k2));
        for (int i = 0; i < 4; ++i) up = std::max(up, std::fabs(wrapSym(pinAngle0(s, i) + fireAngle(s, i) - 32 * kDeg, 2 * kPi)));
        check("ignition points, worst deviation from every half turn", uneven, 0, 1e-9, "deg");
        // Angles count the way the crank turns, over the top towards -Z, which is ahead: so do the wheels, and so do the bores lean
        check("crank pin in line with a bore that leans 32 degrees ahead", up, 0, 1e-9, "rad");
        check("cylinders 1 and 4 rise together", std::fabs(wrapSym(pinAngle0(s, 0) - pinAngle0(s, 3), 2 * kPi)), 0, 1e-9, "rad");
        check("  half a turn after 2 and 3", std::fabs(wrapSym(pinAngle0(s, 0) - pinAngle0(s, 1), 2 * kPi)) / kDeg, 180, 1e-9, "deg");
        check("speed in first at 5,000 rpm (MotoStatz: 33 mph)", 5000 * kRpm / (s.primaryGear * s.gears[0] * s.finalDrive) * s.tyreRadius * 2.23694, 33.0, 0.3, "mph");
        check("speed in sixth at 5,000 rpm (MotoStatz: 69.2 mph)", 5000 * kRpm / (s.primaryGear * s.gears[5] * s.finalDrive) * s.tyreRadius * 2.23694, 69.2, 0.6, "mph");
    }

    // Independent engine runs, executed in parallel
    double peakP = 0, peakPAt = 0, peakT = 0, peakTAt = 0, least = 1e9, leastAt = 0, camJump = 0, hornJump = 0, openKW = 0, openNm = 0, raceKW = 0, raceNm = 0, start = 0, misfires = 0, idle = 0, meanLo = 1e9, meanHi = 0;
    double revT = 0, top = 0, sag = 0, held = 0, t100 = 0, t200 = 0, tq = 0, vq = 0, vTop = 0, rpmTop = 0, water = 0, oil = 0, motored = 0, lowest = 1e9, lost = 0, kept = 1e9, cold = 0, coldLow = 1e9, books = 0, engaged = 0, released = 0, step = 0, open = 0, knock = 0, shake = 0;
    double lobes[2][2]{};          // torque at 6,000 and 13,000 rpm with the partial-load lobes only, and with the full-load ones only
    int floats[2] = {0, 0}, stalls[2] = {0, 0}; bool lifted = false; std::string bad;
    Result r[3];
    const double pts[3] = {7000, P::torqueRpm, P::powerRpm};
    parallel(23, 4, [&](size_t k) {
        if (k < 3) { Setup u; u.spec = s; u.settle = 1.0; u.measure = 0.25; r[k] = measure(u, pts[k]);
            if (k == 1) { auto e = running(pts[1], LoadMode::DynoHold); e->ctl.pedal = 1; e->ctl.thermalRate = 25; e->run(1.5); for (int c = 0; c < 4; ++c) knock += e->ecu.knockRetard[c] / 4; }
        } else if (k == 3 || k == 4 || k == 18) {     // full-load sweep, as the app runs it; with the straight pipe; with the racing exhaust
            EngineSpec q = s; q.exhaustFit = k == 3 ? ExhaustFit::Stock : k == 4 ? ExhaustFit::Straight : ExhaustFit::Race;
            const double from = k == 3 ? 5000 : k == 4 ? 10000 : 8500;
            auto e = running(from, LoadMode::DynoSweep, q);
            e->ctl.sweepFrom = from; e->ctl.sweepTo = s.sweepTop(); e->ctl.sweepRate = 1200; e->ctl.pedal = 1; e->comb.cyclic = 0;
            while (!e->sweepDone && e->time < 11) e->step();
            const auto curve = [&](double rpm, bool power) { double w = 0, p = 0; for (const DynoPoint& d : e->dyno) { const double g = std::exp(-sqr((d.rpm - rpm) / 100)); w += g; p += g * double(power ? d.power : d.torque); } return w > 0.5 ? p / w : 0.0; };
            for (double n = from + 300; n < s.sweepTop(); n += 50) {
                const double p = curve(n, true), t = curve(n, false);
                if (k == 4) { openKW = std::max(openKW, p); openNm = std::max(openNm, t); continue; }
                if (k == 18) { raceKW = std::max(raceKW, p); raceNm = std::max(raceNm, t); continue; }
                if (p > peakP) { peakP = p; peakPAt = n; } if (t > peakT) { peakT = t; peakTAt = n; }
                if (n >= P::broadLo && n < P::broadHi - 50 && t < least) { least = t; leastAt = n; }
            }
            if (k == 3) { camJump = curve(s.vtecRpm + 200, false) - curve(s.vtecRpm - 200, false); hornJump = curve(s.hornRpm + 200, false) - curve(s.hornRpm - 200, false); }
        } else if (k == 5) {     // start on the starter, settle to idle
            auto e = std::make_unique<Engine>(s); e->ctl.ignition = e->ctl.starter = true;
            while (e->rpm() < s.startedRpm && e->time < 4) e->step();
            start = e->time; e->ctl.starter = false; e->run(3.0);
            double was[4]; const int n = 48000 * 5;
            for (int i = 0; i < n; ++i) {
                for (int c = 0; c < 4; ++c) was[c] = e->cyl[c].phi;
                e->step(); idle += e->rpm() / n;
                for (int c = 0; c < 4; ++c) if (was[c] < kPi && e->cyl[c].phi >= kPi) { misfires += e->cyl[c].last.misfire; meanLo = std::min(meanLo, e->ecu.strideRpm); meanHi = std::max(meanHi, e->ecu.strideRpm); }
            }
        } else if (k == 6) {     // throttle snapped open from idle, held on the limiter, let go
            auto e = running(3000, LoadMode::Neutral); e->run(3.0); e->ctl.pedal = 1; const double t = e->time;
            while (e->rpm() < 14000 && e->time - t < 3) e->step();
            revT = e->time - t;
            for (long n = long(1.0 / e->dt); n > 0; --n) { e->step(); top = std::max(top, e->rpm()); }
            e->ctl.pedal = 0;
            for (long n = long(3.5 / e->dt); n > 0; --n) { e->step(); sag = std::max(sag, e->ecu.idleTarget - e->ecu.strideRpm); }
        } else if (k == 7) {     // standing start: brake and throttle together, then release
            auto e = running(3000, LoadMode::Road); e->run(2.0); e->ctl.brake = 1; e->ctl.pedal = 1; e->run(1.0); held = e->rpm(); e->ctl.brake = 0;
            const double t = e->time, d0 = e->car.distance;
            while (e->time - t < 12 && !tq) { e->step(); const double v = e->car.v * 3.6; if (!t100 && v > 100) t100 = e->time - t; if (!t200 && v > 200) t200 = e->time - t; if (e->car.distance - d0 > 402.336) { tq = e->time - t; vq = v; } lifted |= e->car.wheelie; }
        } else if (k == 8) {     // sixth gear, flat out
            auto e = running(14000, LoadMode::Road); e->ctl.autoShift = false; e->ctl.pedal = 1; e->car.gear = e->car.target = 6; e->car.clutch = 1; e->car.v = 312 / 3.6; e->car.wheel = e->car.v / s.tyreRadius * 1.03;
            e->run(6.0); vTop = e->car.v * 3.6; rpmTop = e->rpm();
        } else if (k == 9) {     // heat balance at full power; and the drag of the dead engine
            auto e = running(13000, LoadMode::DynoHold); e->ctl.dynoRpm = 13500; e->ctl.pedal = 1; e->ctl.thermalRate = 60; e->run(2.5); water = e->thermal.mixT - 273.15; oil = e->thermal.oilGallery - 273.15;
            auto d = running(6000, LoadMode::DynoHold); d->ctl.pedal = 1; for (bool& b : d->ctl.cylOff) b = true; d->run(0.8); motored = d->metrics.torque;
        } else if (k == 10) {    // cold start in the frost
            auto e = std::make_unique<Engine>(s); e->ctl.Tamb = 253.15; e->reset(false); e->ctl.ignition = true;
            for (int n = 0; n < 7000; ++n) { e->ctl.starter = n < 4000 && e->time < 4 && (e->rpm() < s.startedRpm && cold == 0); if (e->rpm() >= s.startedRpm) cold = 1; e->run(0.001); if (n > 4000) coldLow = std::min(coldLow, e->ecu.strideRpm); }
            cold = e->ecu.strideRpm;
        } else if (k == 11) {    // up through the changeover and down again. No lobe may change under an open valve
            auto e = running(8000, LoadMode::DynoHold); e->ctl.pedal = 1; e->run(0.4);
            bool was = e->ecu.vtec, high[4]; double lift[4];
            for (int c = 0; c < 4; ++c) { high[c] = e->cyl[c].inHigh; lift[c] = e->cyl[c].inCam; }
            for (int n = 0; n < 48000 * 2; ++n) {
                e->ctl.dynoRpm = 8000 + 2000 * (n < 48000 ? n / 48000.0 : 2 - n / 48000.0);
                e->step();
                if (e->ecu.vtec != was) { (e->ecu.vtec ? engaged : released) = e->rpm(); was = e->ecu.vtec; }
                for (int c = 0; c < 4; ++c) { if (e->cyl[c].inHigh != high[c]) open = std::max({open, e->cyl[c].inV.y, lift[c]}); step = std::max(step, std::fabs(e->cyl[c].inCam - lift[c])); high[c] = e->cyl[c].inHigh; lift[c] = e->cyl[c].inCam; }
                if (n % 64 == 0 && bad.empty()) bad = audit(*e);
            }
        } else if (k == 12) {    // springs: enough for the limiter and a little more, not for anything
            for (int g = 0; g < 2; ++g) { auto e = running(g ? 19000 : 14900, LoadMode::DynoHold); e->ctl.pedal = 1; e->ctl.limiter = 30000; e->run(0.05); for (int n = 0; n < 9600; ++n) { e->step(); for (const auto& c : e->cylinders()) floats[g] += c.inV.floating || c.exV.floating; } }
        } else if (k == 13) {    // where the fuel's energy goes at peak power
            auto e = running(P::powerRpm, LoadMode::DynoHold); e->ctl.pedal = 1; e->ctl.thermalRate = 25; e->run(1.2);
            const double full = e->ctl.pAmb / (kRAir * e->ctl.Tamb) * s.sweptVol(), turns = 60;
            for (int n = 0; n < turns; ++n) {
                e->run(120.0 / P::powerRpm); const Metrics& m = e->metrics; double air = 0; for (const auto& c : e->cylinders()) air += c.last.air / full / s.cylinders;
                const double kept = air / m.ve * m.airflow / (m.fuelflow * kAFs) / m.lambda, burned = kept * std::min(1.0, m.lambda) * (1 - e->comb.crevice);
                books += ((m.powerKW * 1e3 + m.qCool + m.qExhaust + m.fmep * s.displacement() * m.rpm / 120) / m.qFuel + 1 - burned) / turns;
            }
        } else if (k == 19) {    // the throttle snapped open at any moment while it idles in the frost, out of gear behind a straight pipe: no weaker idle than that one
            EngineSpec q = s; q.exhaustFit = ExhaustFit::Straight; auto e = running(3000, LoadMode::Road, q); e->ctl.Tamb = 253.15; e->run(1.0); e->ctl.pedal = 0.45; e->run(0.5); e->ctl.pedal = 0;
            while (e->time < 7 && (e->car.clutch > 0.05 || e->rpm() > 1.08 * s.idleRpm)) e->step();
            for (int n = 0; n < 130; ++n, e->run(0.0117)) {
                auto x = std::make_unique<Engine>(*e); x->ctl.pedal = 0.55; bool was[4]; for (int c = 0; c < 4; ++c) was[c] = x->cyl[c].sparked;
                for (const double t = x->time; x->time - t < 0.4 && x->rpm() < 1.5 * s.idleRpm && x->rpm() > 0;) { x->step(); lowest = std::min(lowest, x->rpm()); for (int c = 0; c < 4; ++c) { lost += !was[c] && x->cyl[c].sparked && x->cyl[c].misfire; was[c] = x->cyl[c].sparked; } }
            }
        } else if (k == 20 || k == 21) {     // pulling away, and all but shutting the throttle as the clutch bites: the standing wheel drags the revs down
            auto e = running(3000, LoadMode::Road); e->run(2.5);
            for (int n = 0; n < 12; ++n) {
                auto x = std::make_unique<Engine>(*e); const double open = 0.10 + 0.08 * (n % 6), t = x->time; double low = 1e9;
                while (x->time - t < open + 0.9 && low > 350) { x->ctl.pedal = x->time - t < open ? (k == 20 ? 1.0 : 0.45) : n < 6 ? 0.025 : 0.06; x->run(0.001); low = std::min(low, x->rpm()); }
                stalls[k - 20] += low <= 350; e->run(0.013);
            }
        } else if (k == 22) {    // blips say nothing about how much air it takes to idle
            auto e = running(3000, LoadMode::Neutral); e->run(4.0); const double was = e->ecu.idleTrim;
            for (int soft = 0; soft < 2; ++soft) {
                auto x = std::make_unique<Engine>(*e);
                for (int n = 0; n < 6; ++n) { x->ctl.pedal = soft ? 0.12 : 0.20; x->run(soft ? 0.12 : 0.06); x->ctl.pedal = 0; x->run(0.5); }
                kept = std::min(kept, x->ecu.idleTrim / was);
            }
        } else if (k < 16) {     // either set of intake lobes at both ends of the range, the funnels as they always are
            Setup u; u.spec = s; u.settle = 0.9; u.measure = 0.2; u.spec.vtecRpm = k == 14 ? 30000 : 1000;
            for (int n = 0; n < 2; ++n) lobes[k - 14][n] = measure(u, n ? 13000 : 6000).m.torque;
        } else if (k == 16) {    // a flat crank shakes at twice its speed, along the bores, and hardly at once
            auto e = running(9000, LoadMode::DynoHold); e->ctl.pedal = 0.5; e->run(0.4);
            double c1 = 0, s1 = 0, c2 = 0, s2 = 0; const int n = 9600;
            for (int i = 0; i < n; ++i) { e->step(); const double f = e->mount.force[1] * std::cos(32 * kDeg) - e->mount.force[2] * std::sin(32 * kDeg); c1 += f * std::cos(e->theta); s1 += f * std::sin(e->theta); c2 += f * std::cos(2 * e->theta); s2 += f * std::sin(2 * e->theta); }
            const double mR = s.recipMass() * s.crankR() * sqr(9000 * kRpm), want = 4 * s.crankR() / s.rodLength;
            shake = std::hypot(c1, s1) > 0.05 * std::hypot(c2, s2) ? 0 : 2 * std::hypot(c2, s2) / n / mR / want;
        }
    });

    std::printf("Engine against BMW's figures (lobes, ports, funnels and exhaust were fitted to these)\n");
    for (int k = 0; k < 3; ++k) if (!r[k].error.empty()) { ++fails; std::printf("  FAIL %.0f rpm: %s\n", pts[k], r[k].error.c_str()); }
    check("peak power", peakP, P::powerKW, 0.03 * P::powerKW, "kW");
    check("power at 13,500 rpm", r[2].m.powerKW, P::powerKW, 0.03 * P::powerKW, "kW");
    std::printf("       highest at %.0f rpm\n", peakPAt);
    check("peak torque", peakT, P::torqueNm, 0.03 * P::torqueNm, "N m");
    check("torque at 11,000 rpm", r[1].m.torque, P::torqueNm, 0.04 * P::torqueNm, "N m");
    std::printf("       highest at %.0f rpm\n", peakTAt);
    check("least torque from 5,500 to 14,500 rpm (BMW: at least 100)", std::min(least, 100.0), P::broadNm, 6, "N m");
    std::printf("       %.1f N m at %.0f rpm\n", least, leastAt);
    check("at the rear wheel (Cycle World: 136.2)", r[2].m.powerKW * P::wheelShare, P::wheelKW, 0.04 * P::wheelKW, "kW");
    check("  torque there at 11,000 rpm (104.5)", r[1].m.torque * P::wheelShare, P::wheelNm, 0.06 * P::wheelNm, "N m");
    std::printf("ShiftCam\n");
    check("the full-load lobes come in", engaged, s.vtecRpm, 60, "rpm");
    check("and make way again", released, s.vtecRpm - 150, 60, "rpm");
    check("furthest a valve was open when its lobe changed", open * 1e3, 0, 1e-3, "mm");
    check("largest step of a cam from one instant to the next", step * 1e3, 0, 0.20, "mm");
    check("nothing unphysical meanwhile", !bad.empty(), 0, 0);
    if (!bad.empty()) std::printf("       %s\n", bad.c_str());
    check("at 6,000 rpm the partial-load lobes are the stronger by", lobes[0][0] - lobes[1][0], 8, 7.5, "N m");
    check("at 13,000 rpm the full-load lobes are, by", lobes[1][1] - lobes[0][1], 30, 26, "N m");
    check("torque changes at 9,000 rpm, with the lobes, by", camJump, 0, 6, "N m");
    check("torque changes at 9,500 rpm, with the funnels, by", hornJump, 0, 7, "N m");
    std::printf("With the racing exhaust (Bennetts, a complete Akrapovic system: hardly any more power, torque up by 3.5 %%); nothing was fitted to this\n");
    check("peak power, against stock", raceKW / peakP, 1.02, 0.04);
    check("peak torque, against stock", raceNm / peakT, 1.035, 0.05);
    std::printf("Without catalysts and silencers\n");
    check("peak power", openKW, P::powerKW, 0.10 * P::powerKW, "kW");
    check("peak torque", openNm, 1.035 * P::torqueNm, 0.10 * P::torqueNm, "N m");
    std::printf("Plausibility against general engine data\n");
    check("volumetric efficiency at 11,000 rpm", r[1].m.ve, 1.13, 0.08);
    check("brake specific fuel consumption at peak power", r[2].m.bsfc, 295, 25, "g/kWh");
    check("friction mean effective pressure at 13,500 rpm", r[2].m.fmep * 1e-5, 2.6, 0.5, "bar");
    check("exhaust temperature at peak power", r[2].m.egt, 1270, 130, "K");
    check("peak cylinder pressure at 11,000 rpm, in terms of the mean one", r[1].m.pMax / r[1].m.imep, 5.6, 0.9);
    check("spark held back against knock at 11,000 rpm", knock, 4, 4, "deg");
    check("first-law balance at peak power", books, 1.0, 0.035);
    {
        double gap = 0; for (const Result& q : r) gap = std::max(gap, std::fabs((q.m.imep + q.m.pmep - q.m.fmep) / (q.m.torque * 4 * kPi / s.displacement()) - 1) * 100);
        check("work balance from gas to shaft, worst speed", gap, 0, 1.0, "%");
    }
    check("motored mean effective pressure at 6,000 rpm", -motored * 4 * kPi / s.displacement() * 1e-5, 2.3, 0.5, "bar");
    check("second-order shaking force, against four times the textbook's", shake, 1.0, 0.05);
    std::printf("Valve springs\n");
    check("at 14,900 rpm, steps with a valve afloat", floats[0], 0, 0);
    check("at 19,000 rpm there are some", floats[1] > 0, 1, 0);
    std::printf("Transients\n");
    check("starter to running", start, 0.6, 0.4, "s");
    check("idle speed (BMW: 1,270 +- 50)", idle, 1270, 50, "rpm");
    check("idle swing from bang to bang", meanHi - meanLo, 200, 200, "rpm");
    check("idle misfires in five seconds", misfires, 0, 2);
    check("throttle snapped open at 130 moments of an idle in the frost: lowest", lowest, 900, 265, "rpm");
    check("  charges that did not burn", lost, 0, 2);
    check("pulling away and all but shutting the throttle again, stalls in 24", stalls[0] + stalls[1], 0, 0);
    check("idle air learned, after six soft blips against before", kept, 1.0, 0.20);
    check("20 degrees of frost: running after 7 s", cold, 1900, 400, "rpm");
    check("  and never below", coldLow, 1700, 600, "rpm");
    check("idle to 14,000 rpm, free revving", revT, 0.35, 0.12, "s");
    check("limiter holds the free-revving engine", top, s.fuelCut, 350, "rpm");
    check("off the limiter to idle, lowest below the idle asked for", sag, 0, 400, "rpm");
    std::printf("Motorcycle (MotoStatz timed 6.55 s to 200 km/h and a quarter mile in 10.12 s at 156 mph; no rider launches like this)\n");
    check("engine speed held for launch (BMW: 9,000)", held, 9000, 700, "rpm");
    check("the front wheel gets light and the power is held back", lifted, 1, 0);
    check("0 to 100 km/h (BMW: 3.1)", t100, 2.8, 0.45, "s");
    check("0 to 200 km/h", t200, 6.2, 0.7, "s");
    check("quarter mile", tq, 9.8, 0.4, "s");
    check("  speed at its end (156 mph)", vq, 251, 7, "km/h");
    // It runs into the rev limiter in sixth. The timed one went 2 % further on the same revs: its tyre grows with speed, this one does not
    check("top speed (197.4 mph without the 299 km/h limiter)", vTop, P::topSpeed, 9, "km/h");
    check("  engine speed there", rpmTop, 14500, 250, "rpm");
    check("coolant temperature after minutes at 13,500 rpm", water, 99, 12, "C");
    check("oil temperature after minutes at 13,500 rpm", oil, 105, 20, "C");
    std::printf(fails ? "\n%d FAILED" : "\nAll S 1000 RR tests passed", fails);
    std::printf("  (%.1f s)\n", std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    return fails ? 1 : 0;
}
