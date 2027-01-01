// Robustness: settings a curious user will try. Nothing may become unphysical, and the engine has to react the
// way a real one would.
#include <chrono>
#include <cstdio>
#include "../tools/bench.h"
using namespace bench;

struct Case {
    std::string name;
    std::function<void(Engine&)> setup;                    // before the run
    std::function<void(Engine&, double)> drive;             // every millisecond, with the time in seconds
    double seconds;
    std::function<std::string(Engine&, double maxRpm, int knocks, int floats)> verdict;     // empty = fine
    EngineSpec spec{};
};

static std::string need(bool ok, const char* what, double v) { char b[120]; std::snprintf(b, sizeof b, "%s (got %.3g)", what, v); return ok ? "" : b; }

int main(int argc, char** argv) {          // lfa, miata, v4r, s1000rr or ca2006: only that machine
    const std::string only = argc > 1 ? argv[1] : "", part = argc > 2 ? argv[2] : "";      // and "cases" or "swaps": only that half
    const auto t0 = std::chrono::steady_clock::now();
    auto at = [](Engine& e, double rpm, LoadMode m) { e.ctl.ignition = true; e.ctl.mode = m; e.ctl.dynoRpm = rpm; for (double& o : e.om) o = rpm * kRpm; };
    EngineSpec big; big.bore = 0.094; big.stroke = 0.092; big.borePitch = 0.103; big.compression = 15; big.primaryLen = 0.56; big.trumpetLen = 0.09;
    EngineSpec small; small.bore = 0.078; small.stroke = 0.060; small.compression = 8; small.primaryLen = 0.80; small.trumpetLen = 0.26; small.bankAngle = 60; small.intake.duration = 320; small.exhaust.duration = 310;
    EngineSpec open; open.exhaustFit = ExhaustFit::Straight;
    std::vector<Case> cs = {
        {"80 octane at full load knocks and is retarded", [&](Engine& e) { at(e, 3000, LoadMode::DynoHold); e.ctl.pedal = 1; e.spec.fuelRON = 80; }, nullptr, 3.0, [](Engine& e, double, int k, int) { double r = 0; for (double v : e.ecu.knockRetard) r += v / e.spec.cylinders; return need(k > 20 && r > 2, "expected knock and several degrees of retard", r); }},
        {"100 octane at the same point does not", [&](Engine& e) { at(e, 3000, LoadMode::DynoHold); e.ctl.pedal = 1; }, nullptr, 2.0, [](Engine&, double, int k, int) { return need(k < 25, "too much knock", k); }},
        {"limiter raised to 14,000 rpm floats the valves", [&](Engine& e) { at(e, 5000, LoadMode::Neutral); e.ctl.limiter = 14000; e.ctl.pedal = 1; }, nullptr, 2.5, [](Engine&, double m, int, int f) { return need(m > 10200 && f > 0, "expected valve float above 10,000 rpm", m); }},
        {"throttle slammed five times a second", [&](Engine& e) { at(e, 2000, LoadMode::Neutral); }, [](Engine& e, double t) { e.ctl.pedal = std::fmod(t, 0.2) < 0.1 ? 1 : 0; }, 3.0, nullptr},
        {"cold start at -20 C", [&](Engine& e) { e.ctl.Tamb = 253.15; e.reset(false); e.ctl.ignition = true; }, [](Engine& e, double t) { e.ctl.starter = t < 4 && e.rpm() < e.spec.startedRpm; }, 7.0, [](Engine& e, double, int, int) { return need(e.rpm() > 900, "did not keep running", e.rpm()); }},
        {"4,000 m altitude loses about 40 % of its torque", [&](Engine& e) { at(e, 6800, LoadMode::DynoHold); e.ctl.pedal = 1; e.ctl.pAmb = 61640; }, nullptr, 2.0, [](Engine& e, double, int, int) { return need(e.metrics.torque > 215 && e.metrics.torque < 315, "torque out of range", e.metrics.torque); }},
        {"mixture far too lean", [&](Engine& e) { at(e, 5000, LoadMode::DynoHold); e.ctl.pedal = 1; e.ctl.lambda = 1.4; }, nullptr, 2.0, [](Engine& e, double, int, int) { return need(e.metrics.torque < 400, "should be weak", e.metrics.torque); }},
        {"mixture far too rich", [&](Engine& e) { at(e, 5000, LoadMode::DynoHold); e.ctl.pedal = 1; e.ctl.lambda = 0.7; }, nullptr, 2.0, nullptr},
        {"ignition 20 degrees late makes a very hot exhaust", [&](Engine& e) { at(e, 6000, LoadMode::DynoHold); e.ctl.pedal = 1; e.ctl.sparkTrim = -20; e.ctl.thermalRate = 60; }, nullptr, 2.5, nullptr},
        {"four cylinders without spark", [&](Engine& e) { at(e, 5000, LoadMode::DynoHold); e.ctl.pedal = 1; for (int i : {0, 3, 6, 9}) e.ctl.cylOff[i] = true; }, nullptr, 2.0, [](Engine& e, double, int, int) { return need(e.metrics.torque > 130 && e.metrics.torque < 300, "torque out of range", e.metrics.torque); }},
        {"bouncing off the limiter", [&](Engine& e) { at(e, 8000, LoadMode::Neutral); e.ctl.pedal = 1; }, nullptr, 3.0, [](Engine&, double m, int, int) { return need(m < 9750, "overshot the limiter", m); }},
        {"radiator fans off, no cooling air: boils", [&](Engine& e) { at(e, 7000, LoadMode::DynoHold); e.ctl.pedal = 1; e.ctl.wind = 0; e.ctl.fans = 0; e.ctl.thermalRate = 60; }, nullptr, 3.5, [](Engine& e, double, int, int) { return need(e.thermal.mixT > 390, "should overheat", e.thermal.mixT - 273.15); }},
        {"6.4 litres, 15:1, short pipes", [&](Engine& e) { at(e, 7000, LoadMode::DynoHold); e.ctl.pedal = 1; }, nullptr, 2.0, [](Engine& e, double, int, int) { return need(e.metrics.torque > 480, "should be strong", e.metrics.torque); }, big},
        {"2.9 litres, 8:1, wild cams, 60 degrees", [&](Engine& e) { at(e, 8500, LoadMode::DynoHold); e.ctl.pedal = 1; }, nullptr, 2.0, [](Engine& e, double, int, int) { return need(e.metrics.torque > 100, "should run", e.metrics.torque); }, small},
        {"straight pipes, full power: stronger than stock", [&](Engine& e) { at(e, 8000, LoadMode::DynoHold); e.ctl.pedal = 1; e.ctl.thermalRate = 25; }, nullptr, 2.0, [](Engine& e, double, int, int) { return need(e.metrics.torque > 472 && e.metrics.torque < 515, "torque out of range", e.metrics.torque); }, open},
        {"straight pipes, bouncing off the limiter", [&](Engine& e) { at(e, 8000, LoadMode::Neutral); e.ctl.pedal = 1; }, nullptr, 3.0, [](Engine&, double m, int, int) { return need(m < 9750, "overshot the limiter", m); }, open},
        {"straight pipes, cold start at -20 C", [&](Engine& e) { e.ctl.Tamb = 253.15; e.reset(false); e.ctl.ignition = true; }, [](Engine& e, double t) { e.ctl.starter = t < 4 && e.rpm() < e.spec.startedRpm; }, 7.0, [](Engine& e, double, int, int) { return need(e.rpm() > 900, "did not keep running", e.rpm()); }, open},
        {"light solver, straight pipes", [&](Engine& e) { at(e, 8700, LoadMode::DynoHold); e.ctl.pedal = 1; }, nullptr, 1.5, nullptr, open},
        {"light solver, full power", [&](Engine& e) { at(e, 8700, LoadMode::DynoHold); e.ctl.pedal = 1; }, nullptr, 1.5, nullptr},
        {"clutch pressed at speed: revs free, then drives again", [&](Engine& e) { at(e, 4000, LoadMode::Road); e.ctl.autoShift = false; e.ctl.pedal = 0.6; e.car.gear = e.car.target = 3; e.car.clutch = 1; e.car.wheel = 4000 * kRpm / e.car.ratio(e.spec); e.car.v = e.car.wheel * e.spec.tyreRadius; },
         [](Engine& e, double t) { e.ctl.clutch = t > 0.5 && t < 1.5 ? 1 : 0; if (t > 1.4 && t < 1.5 && (e.rpm() < 8500 || e.car.accel > 0 || e.car.clutch > 0.01)) e.ctl.limiter = 1; }, 2.5,
         [](Engine& e, double, int, int) { const double lag = e.car.wheel * e.car.ratio(e.spec) / kRpm - e.rpm(); return e.ctl.limiter > 0 ? std::string("did not disconnect the engine") : need(e.car.accel > 0.5 && std::fabs(lag) < 60, "did not take up the drive again", lag); }},
        {"clutch dabbed in automatic: the gear stays", [&](Engine& e) { at(e, 6000, LoadMode::Road); e.ctl.pedal = 1; e.car.gear = e.car.target = 3; e.car.clutch = 1; e.car.wheel = 6000 * kRpm / e.car.ratio(e.spec); e.car.v = e.car.wheel * e.spec.tyreRadius; },
         [](Engine& e, double t) { e.ctl.clutch = t > 0.2 && t < 0.8 ? 1 : 0; }, 1.6, [](Engine& e, double top, int, int) { return need(e.car.gear == 3 && top > 9000 && e.rpm() < 8500, "changed gear on the free revs", e.car.gear); }},
        {"clutch held at a standstill in first, then let go", [&](Engine& e) { at(e, 950, LoadMode::Road); e.ctl.autoShift = false; e.ctl.clutch = 1; e.ctl.pedal = 0.3; e.car.request(1); },
         [](Engine& e, double t) { if (t > 1.4 && t < 1.5 && (e.car.v > 0.05 || e.rpm() < 3000)) e.ctl.limiter = 1; if (t > 1.5) e.ctl.clutch = std::max(0.0, 1 - (t - 1.5) / 0.5); }, 4.0,
         [](Engine& e, double, int, int) { return e.ctl.limiter > 0 ? std::string("crept or bogged with the clutch pressed") : need(e.car.v > 5 && e.rpm() > 700, "did not pull away", e.car.v); }},
        {"automatic: dabs of throttle from rest never stall it", [&](Engine& e) { at(e, 1000, LoadMode::Road); },
         [](Engine& e, double t) { const double u = std::fmod(t, 1.0), p[] = {0.03, 0.1, 0.25, 0.5}; e.ctl.pedal = t > 1 && u < 0.15 ? p[int(t) % 4] : 0; e.ctl.brake = u > 0.5 ? 0.6 : 0; if (t > 0.5 && e.rpm() < 500) e.ctl.limiter = 1; }, 6.0,
         [](Engine& e, double, int, int) { return e.ctl.limiter > 0 ? std::string("stalled") : need(e.rpm() > 800 && e.car.gear > 0, "did not keep idling", e.rpm()); }},
        {"manual: clutch dropped at idle stalls, then restarts", [&](Engine& e) { at(e, 1000, LoadMode::Road); e.ctl.autoShift = false; e.ctl.manualClutch = true; e.ctl.clutch = 1; e.car.request(1); },
         [](Engine& e, double t) { e.ctl.clutch = t > 1 && t < 2 ? 0 : 1; if (t > 1.9 && t < 2 && std::fabs(e.rpm()) > 50) e.ctl.limiter = 1; e.ctl.starter = t > 2.5 && t < 6 && e.rpm() < 560; }, 5.5,
         [](Engine& e, double, int, int) { return e.ctl.limiter > 0 ? std::string("did not stall") : need(e.rpm() > 800 && e.car.v < 0.1, "did not restart at a standstill", e.rpm()); }},
        {"manual: throttle and a careful clutch pull away", [&](Engine& e) { at(e, 1000, LoadMode::Road); e.ctl.autoShift = false; e.ctl.manualClutch = true; e.ctl.clutch = 1; e.car.request(1); },
         [](Engine& e, double t) { e.ctl.pedal = t > 0.4 ? 0.3 : 0; e.ctl.clutch = clampv(1 - (t - 0.8) / 1.5, 0.0, 1.0); }, 4.0, [](Engine& e, double, int, int) { return need(e.car.v > 7 && e.rpm() > 1500 && e.car.clutch > 0.99, "did not pull away", e.car.v); }},
        {"manual: creeping off without throttle, no surge", [&](Engine& e) { at(e, 1000, LoadMode::Road); e.ctl.autoShift = false; e.ctl.manualClutch = true; e.ctl.clutch = 1; e.car.request(1); },
         [](Engine& e, double t) {      // a clutch movement recorded from a user, in first gear
             static const double T[] = {0, 5.0, 5.1, 5.3, 5.5, 6.1, 6.2, 6.35, 99}, C[] = {1, 1, 0.96, 0.95, 0.93, 0.92, 0.12, 0, 0};
             int i = 0; while (i < 7 && t >= T[i + 1]) ++i;
             e.ctl.clutch = lerpv(C[i], C[i + 1], (t - T[i]) / (T[i + 1] - T[i]));
             if (t > 5 && (e.rpm() > 1400 || e.ecu.fuelCut)) e.ctl.limiter = 1;
         }, 12.0, [](Engine& e, double, int, int) { return e.ctl.limiter > 0 ? std::string("the revs ran away") : need(std::fabs(e.rpm() - e.spec.idleRpm) < 60 && e.car.v > 0.8 * e.spec.idleRpm * kRpm / e.car.ratio(e.spec) * e.spec.tyreRadius, "should creep at idle speed", e.rpm()); }},
        {"manual: stopping in gear without the clutch stalls", [&](Engine& e) { at(e, 2500, LoadMode::Road); e.ctl.autoShift = false; e.ctl.manualClutch = true; e.ctl.brake = 0.5; e.car.gear = e.car.target = 3; e.car.clutch = 1; e.car.wheel = 2500 * kRpm / e.car.ratio(e.spec); e.car.v = e.car.wheel * e.spec.tyreRadius; },
         nullptr, 3.5, [](Engine& e, double, int, int) { return need(std::fabs(e.rpm()) < 50 && e.car.v < 0.05, "should have stalled", e.rpm()); }},
        {"half a clutch slips under full load", [&](Engine& e) { at(e, 5000, LoadMode::Road); e.ctl.autoShift = false; e.ctl.pedal = 1; e.ctl.clutch = 0.6; e.car.gear = e.car.target = 4; e.car.clutch = 1; e.car.wheel = 5000 * kRpm / e.car.ratio(e.spec); e.car.v = e.car.wheel * e.spec.tyreRadius; }, nullptr, 1.0,
         [](Engine& e, double, int, int) { return need(e.rpm() - e.car.wheel * e.car.ratio(e.spec) / kRpm > 500 && e.car.clutchTorque > 200, "should slip and still pull", e.car.clutchTorque); }},
        {"stalled in gear, then restarted", [&](Engine& e) { at(e, 900, LoadMode::DynoHold); e.ctl.dynoRpm = 200; }, [](Engine& e, double t) { if (t > 1.0) { e.ctl.mode = LoadMode::Neutral; e.ctl.starter = e.rpm() < 560 && t < 5; } }, 5.5, [](Engine& e, double, int, int) { return need(e.rpm() > 700, "did not restart", e.rpm()); }},
    };
    // The Miata. Where the verdict does not depend on the engine it goes through the very same case
    const EngineSpec k24 = miataK24();
    EngineSpec k24open = k24, k24big = k24, k24small = k24; k24open.exhaustFit = ExhaustFit::Straight;
    k24big.bore = 0.090; k24big.stroke = 0.106; k24big.compression = 15; k24big.primaryLen = 0.42; k24big.secondaryLen = 0.345; k24big.trumpetLen = 0.20; k24big.plenumVol = 0.0016; k24big.vtecRpm = 4000;
    k24small.bore = 0.084; k24small.stroke = 0.080; k24small.compression = 8; k24small.primaryLen = 0.52; k24small.secondaryLen = 0.48; k24small.trumpetLen = 0.33; k24small.plenumVol = 0.0050; k24small.vtecRpm = 7500; k24small.intake.duration = 350; k24small.exhaust.duration = 355;
    const auto roll = [](Engine& e, int gear, double rpm) { e.ctl.autoShift = false; e.car.gear = e.car.target = gear; e.car.clutch = 1; e.car.wheel = rpm * kRpm / e.car.ratio(e.spec); e.car.v = e.car.wheel * e.spec.tyreRadius; };
    for (size_t k = 0, n = cs.size(); k < n; ++k)
        for (const char* same : {"throttle slammed", "cold start", "mixture far too rich", "ignition 20", "radiator fans off", "clutch held at", "automatic: dabs", "manual: throttle", "manual: creeping", "manual: stopping", "stalled in gear"})
            if (cs[k].name.find(same) == 0) { Case c = cs[k]; c.name = "Miata, " + c.name; c.spec = k24; cs.push_back(c); }
    const std::vector<Case> miata = {
        {"Miata, 80 octane at full load knocks and is retarded", [&](Engine& e) { at(e, 3000, LoadMode::DynoHold); e.ctl.pedal = 1; e.spec.fuelRON = 80; }, nullptr, 3.0, [](Engine& e, double, int k, int) { double r = 0; for (double v : e.ecu.knockRetard) r += v / e.spec.cylinders; return need(k > 8 && r > 2, "expected knock and several degrees of retard", r); }, k24},
        {"Miata, its own fuel at the same point does not", [&](Engine& e) { at(e, 3000, LoadMode::DynoHold); e.ctl.pedal = 1; }, nullptr, 2.0, [](Engine&, double, int k, int) { return need(k < 10, "too much knock", k); }, k24},
        {"Miata, limiter raised to 14,000 rpm floats the valves", [&](Engine& e) { at(e, 5000, LoadMode::Neutral); e.ctl.limiter = 14000; e.ctl.pedal = 1; }, nullptr, 2.5, [](Engine&, double m, int, int f) { return need(m > 10500 && f > 0, "expected valve float above 10,500 rpm", m); }, k24},
        {"Miata, 4,000 m altitude loses about 40 % of its torque", [&](Engine& e) { at(e, 6800, LoadMode::DynoHold); e.ctl.pedal = 1; e.ctl.pAmb = 61640; }, nullptr, 2.0, [](Engine& e, double, int, int) { return need(e.metrics.torque > 125 && e.metrics.torque < 175, "torque out of range", e.metrics.torque); }, k24},
        {"Miata, mixture far too lean", [&](Engine& e) { at(e, 5000, LoadMode::DynoHold); e.ctl.pedal = 1; e.ctl.lambda = 1.4; }, nullptr, 2.0, [](Engine& e, double, int, int) { return need(e.metrics.torque < 215, "should be weak", e.metrics.torque); }, k24},
        {"Miata, two cylinders without spark", [&](Engine& e) { at(e, 5000, LoadMode::DynoHold); e.ctl.pedal = 1; e.ctl.cylOff[0] = e.ctl.cylOff[2] = true; }, nullptr, 2.0, [](Engine& e, double, int, int) { return need(e.metrics.torque > 60 && e.metrics.torque < 140, "torque out of range", e.metrics.torque); }, k24},
        {"Miata, bouncing off the limiter", [&](Engine& e) { at(e, 7000, LoadMode::Neutral); e.ctl.pedal = 1; }, nullptr, 3.0, [](Engine&, double m, int, int) { return need(m < 8450, "overshot the limiter", m); }, k24},
        {"Miata, 2.7 litres, 15:1, short pipes, small plenum", [&](Engine& e) { at(e, 5500, LoadMode::DynoHold); e.ctl.pedal = 1; }, nullptr, 2.0, [](Engine& e, double, int, int) { return need(e.metrics.torque > 240, "should be strong", e.metrics.torque); }, k24big},
        {"Miata, 1.8 litres, 8:1, long pipes, late VTEC", [&](Engine& e) { at(e, 7800, LoadMode::DynoHold); e.ctl.pedal = 1; }, nullptr, 2.0, [](Engine& e, double, int, int) { return need(e.metrics.torque > 100, "should run", e.metrics.torque); }, k24small},
        {"Miata, straight pipe, full power", [&](Engine& e) { at(e, 7600, LoadMode::DynoHold); e.ctl.pedal = 1; e.ctl.thermalRate = 25; }, nullptr, 2.0, [](Engine& e, double, int, int) { return need(e.metrics.torque > 208 && e.metrics.torque < 248, "torque out of range", e.metrics.torque); }, k24open},
        {"Miata, straight pipe, bouncing off the limiter", [&](Engine& e) { at(e, 7000, LoadMode::Neutral); e.ctl.pedal = 1; }, nullptr, 3.0, [](Engine&, double m, int, int) { return need(m < 8450, "overshot the limiter", m); }, k24open},
        {"Miata, straight pipe, cold start at -20 C", [&](Engine& e) { e.ctl.Tamb = 253.15; e.reset(false); e.ctl.ignition = true; }, [](Engine& e, double t) { e.ctl.starter = t < 4 && e.rpm() < e.spec.startedRpm; }, 7.0, [](Engine& e, double, int, int) { return need(e.rpm() > 900, "did not keep running", e.rpm()); }, k24open},
        {"light solver, Miata, full power", [&](Engine& e) { at(e, 7600, LoadMode::DynoHold); e.ctl.pedal = 1; }, nullptr, 1.5, [](Engine& e, double, int, int) { return need(e.metrics.torque > 208 && e.metrics.torque < 248, "torque out of range", e.metrics.torque); }, k24},
        {"light solver, Miata, straight pipe", [&](Engine& e) { at(e, 7600, LoadMode::DynoHold); e.ctl.pedal = 1; }, nullptr, 1.5, nullptr, k24open},
        {"Miata, pedal lifted in second: fuel cut, then idle", [&](Engine& e) { at(e, 4500, LoadMode::Road); roll(e, 2, 4500); e.ctl.pedal = 1; }, [](Engine& e, double t) { e.ctl.pedal = t < 1.3 ? 1 : 0; e.ctl.brake = t > 2 ? 0.5 : 0; if (t > 1.6 && t < 2 && (!e.ecu.overrun || e.car.accel > -0.6)) e.ctl.limiter = 1; if (t > 2 && (e.rpm() < 1300 || t > 4.5)) e.ctl.clutch = 1; }, 8.0,
         [](Engine& e, double, int, int) { return e.ctl.limiter > 0 && e.ctl.limiter < 2 ? std::string("no engine braking") : need(std::fabs(e.rpm() - e.ecu.idleTarget) < 90, "should idle", e.rpm()); }, k24},
        {"Miata, clutch pressed at speed: revs free, then drives", [&](Engine& e) { at(e, 4000, LoadMode::Road); roll(e, 3, 4000); e.ctl.pedal = 0.6; },
         [](Engine& e, double t) { e.ctl.clutch = t > 0.5 && t < 1.5 ? 1 : 0; if (t > 1.4 && t < 1.5 && (e.rpm() < 7000 || e.car.accel > 0 || e.car.clutch > 0.01)) e.ctl.limiter = 1; }, 2.5,
         [](Engine& e, double, int, int) { const double lag = e.car.wheel * e.car.ratio(e.spec) / kRpm - e.rpm(); return e.ctl.limiter > 0 ? std::string("did not disconnect the engine") : need(e.car.accel > 0.5 && std::fabs(lag) < 60, "did not take up the drive again", lag); }, k24},
        {"Miata, clutch dropped at idle: lugs, never runs backwards", [&](Engine& e) { at(e, 1000, LoadMode::Road); e.ctl.autoShift = false; e.ctl.manualClutch = true; e.ctl.clutch = 1; e.car.request(1); }, [](Engine& e, double t) { e.ctl.clutch = t > 4 ? 0 : 1; if (e.rpm() < -60) e.ctl.limiter = 1; }, 9.0,
         [](Engine& e, double, int, int) { return e.ctl.limiter > 0 ? std::string("ran backwards") : need(std::fabs(e.rpm()) < 50 || std::fabs(e.rpm() - e.ecu.idleTarget) < 90, "should stall or creep", e.rpm()); }, k24},
        {"Miata, half a clutch slips under full load", [&](Engine& e) { at(e, 5000, LoadMode::Road); roll(e, 4, 5000); e.ctl.pedal = 1; e.ctl.clutch = 0.6; }, nullptr, 1.0,
         [](Engine& e, double, int, int) { return need(e.rpm() - e.car.wheel * e.car.ratio(e.spec) / kRpm > 500 && e.car.clutchTorque > 100, "should slip and still pull", e.car.clutchTorque); }, k24},
    };
    cs.insert(cs.end(), miata.begin(), miata.end());
    // The Panigale: more than twice the speed, hardly any flywheel, and no way for a valve to float
    const EngineSpec v4 = panigaleV4R();
    EngineSpec v4open = v4, v4big = v4, v4small = v4; v4open.exhaustFit = ExhaustFit::Straight;
    v4big.stroke = 0.0535; v4big.primaryLen = 0.425; v4big.compression = 15; v4small.bore = 0.077; v4small.stroke = 0.044; v4small.compression = 10; v4small.primaryLen = 0.49; v4small.intake.duration = 320; v4small.exhaust.duration = 330;
    const auto ride = [](Engine& e, int gear, double rpm) { e.ctl.autoShift = false; e.car.gear = e.car.target = gear; e.car.clutch = 1; e.car.wheel = rpm * kRpm / e.car.ratio(e.spec); e.car.v = e.car.wheel * e.spec.tyreRadius; };
    const auto idles = [](const Engine& e) { return std::fabs(e.ecu.speed(e) - e.ecu.idleTarget) < 350; };
    const std::vector<Case> bike = {
        {"V4 R, 80 octane at full load knocks and is retarded", [&](Engine& e) { at(e, 7000, LoadMode::DynoHold); e.ctl.pedal = 1; e.spec.fuelRON = 80; }, nullptr, 2.0, [](Engine& e, double, int k, int) { double r = 0; for (double v : e.ecu.knockRetard) r += v / e.spec.cylinders; return need(k > 8 && r > 2, "expected knock and several degrees of retard", r); }, v4},
        {"V4 R, its own fuel at the same point hardly does", [&](Engine& e) { at(e, 7000, LoadMode::DynoHold); e.ctl.pedal = 1; }, nullptr, 1.5, [](Engine& e, double, int, int) { double r = 0; for (double v : e.ecu.knockRetard) r += v / e.spec.cylinders; return need(r < 5, "too much knock", r); }, v4},
        {"V4 R, limiter raised to 22,000 rpm: no valve floats", [&](Engine& e) { at(e, 9000, LoadMode::Neutral); e.ctl.limiter = 22000; e.ctl.pedal = 1; }, nullptr, 1.5, [](Engine&, double m, int, int f) { return need(m > 18500 && f == 0, "the desmo gear should follow at any speed", f ? f : m); }, v4},
        {"V4 R, throttle slammed five times a second", [&](Engine& e) { at(e, 3000, LoadMode::Neutral); }, [](Engine& e, double t) { e.ctl.pedal = t > 1 && t < 4 && std::fmod(t, 0.2) < 0.1 ? 1 : 0; }, 6.5, [&](Engine& e, double, int, int) { return need(idles(e), "should be back at idle", e.rpm()); }, v4},
        {"V4 R, cold start at -20 C", [&](Engine& e) { e.ctl.Tamb = 253.15; e.reset(false); e.ctl.ignition = true; }, [](Engine& e, double t) { e.ctl.starter = t < 4 && e.rpm() < e.spec.startedRpm; if (e.rpm() > e.spec.startedRpm) e.ctl.sweepFrom = 1; }, 5.0, [](Engine& e, double, int, int) { return need(e.rpm() > 1200, "did not keep running", e.rpm()); }, v4},
        {"V4 R, 4,000 m altitude loses about 40 % of its torque", [&](Engine& e) { at(e, 11500, LoadMode::DynoHold); e.ctl.pedal = 1; e.ctl.pAmb = 61640; }, nullptr, 1.5, [](Engine& e, double, int, int) { return need(e.metrics.torque > 48 && e.metrics.torque < 74, "torque out of range", e.metrics.torque); }, v4},
        {"V4 R, mixture far too lean", [&](Engine& e) { at(e, 9000, LoadMode::DynoHold); e.ctl.pedal = 1; e.ctl.lambda = 1.4; }, nullptr, 1.5, [](Engine& e, double, int, int) { return need(e.metrics.torque < 78, "should be weak", e.metrics.torque); }, v4},
        {"V4 R, mixture far too rich", [&](Engine& e) { at(e, 9000, LoadMode::DynoHold); e.ctl.pedal = 1; e.ctl.lambda = 0.7; }, nullptr, 1.5, nullptr, v4},
        {"V4 R, ignition 20 degrees late makes a very hot exhaust", [&](Engine& e) { at(e, 12000, LoadMode::DynoHold); e.ctl.pedal = 1; e.ctl.sparkTrim = -20; e.ctl.thermalRate = 60; }, nullptr, 2.0, nullptr, v4},
        {"V4 R, two cylinders without spark", [&](Engine& e) { at(e, 9000, LoadMode::DynoHold); e.ctl.pedal = 1; e.ctl.cylOff[0] = e.ctl.cylOff[3] = true; }, nullptr, 1.5, [](Engine& e, double, int, int) { return need(e.metrics.torque > 20 && e.metrics.torque < 58, "torque out of range", e.metrics.torque); }, v4},
        {"V4 R, bouncing off the limiter", [&](Engine& e) { at(e, 13000, LoadMode::Neutral); e.ctl.pedal = 1; }, nullptr, 2.0, [](Engine&, double m, int, int) { return need(m < 16500, "overshot the limiter", m); }, v4},
        {"V4 R, radiator fans off, no cooling air: boils", [&](Engine& e) { at(e, 12000, LoadMode::DynoHold); e.ctl.pedal = 1; e.ctl.wind = 0; e.ctl.fans = 0; e.ctl.thermalRate = 60; }, nullptr, 2.5, [](Engine& e, double, int, int) { return need(e.thermal.mixT > 388, "should overheat", e.thermal.mixT - 273.15); }, v4},
        {"V4 R, stroked to 1,103 cc, 15:1", [&](Engine& e) { at(e, 10000, LoadMode::DynoHold); e.ctl.pedal = 1; }, nullptr, 1.5, [](Engine& e, double, int, int) { return need(e.metrics.torque > 100, "should be strong", e.metrics.torque); }, v4big},
        {"V4 R, 820 cc, 10:1, wild cams", [&](Engine& e) { at(e, 16000, LoadMode::DynoHold); e.ctl.pedal = 1; }, nullptr, 1.5, [](Engine& e, double, int, int) { return need(e.metrics.torque > 35, "should run", e.metrics.torque); }, v4small},
        {"V4 R, straight pipe, full power", [&](Engine& e) { at(e, 15000, LoadMode::DynoHold); e.ctl.pedal = 1; e.ctl.thermalRate = 25; }, nullptr, 1.5, [](Engine& e, double, int, int) { return need(e.metrics.torque > 94 && e.metrics.torque < 118, "torque out of range", e.metrics.torque); }, v4open},
        {"V4 R, straight pipe, bouncing off the limiter", [&](Engine& e) { at(e, 13000, LoadMode::Neutral); e.ctl.pedal = 1; }, nullptr, 2.0, [](Engine&, double m, int, int) { return need(m < 16500, "overshot the limiter", m); }, v4open},
        {"light solver, V4 R, full power", [&](Engine& e) { at(e, 15000, LoadMode::DynoHold); e.ctl.pedal = 1; }, nullptr, 1.2, [](Engine& e, double, int, int) { return need(e.metrics.torque > 90 && e.metrics.torque < 112, "torque out of range", e.metrics.torque); }, v4},
        {"light solver, V4 R, straight pipe", [&](Engine& e) { at(e, 15000, LoadMode::DynoHold); e.ctl.pedal = 1; }, nullptr, 1.2, nullptr, v4open},
        {"V4 R, pedal lifted in second: fuel cut, then idle", [&](Engine& e) { at(e, 9000, LoadMode::Road); ride(e, 2, 9000); e.ctl.pedal = 1; }, [](Engine& e, double t) { e.ctl.pedal = t < 0.8 ? 1 : 0; e.ctl.brake = t > 1.5 ? 0.4 : 0; if (t > 1.1 && t < 1.5 && (!e.ecu.overrun || e.car.accel > -0.6)) e.ctl.limiter = 1; if (t > 1.5 && (e.rpm() < 3000 || t > 4.5)) e.ctl.clutch = 1; }, 7.0,
         [&](Engine& e, double, int, int) { return e.ctl.limiter > 0 && e.ctl.limiter < 2 ? std::string("no engine braking") : need(idles(e), "should idle", e.rpm()); }, v4},
        {"V4 R, clutch pulled at speed: revs free, then drives", [&](Engine& e) { at(e, 8000, LoadMode::Road); ride(e, 3, 8000); e.ctl.pedal = 0.6; }, [](Engine& e, double t) { e.ctl.clutch = t > 0.4 && t < 1.2 ? 1 : 0; if (t > 1.1 && t < 1.2 && (e.rpm() < 14000 || e.car.accel > 0 || e.car.clutch > 0.01)) e.ctl.limiter = 1; }, 2.2,
         [](Engine& e, double, int, int) { const double lag = e.car.wheel * e.car.ratio(e.spec) / kRpm - e.rpm(); return e.ctl.limiter > 0 ? std::string("did not disconnect the engine") : need(e.car.accel > 0.5 && std::fabs(lag) < 120, "did not take up the drive again", lag); }, v4},
        {"V4 R, half a clutch slips under full load", [&](Engine& e) { at(e, 10000, LoadMode::Road); ride(e, 4, 10000); e.ctl.pedal = 1; e.ctl.clutch = 0.72; }, nullptr, 0.8, [](Engine& e, double, int, int) { return need(e.rpm() - e.car.wheel * e.car.ratio(e.spec) / kRpm > 500 && e.car.clutchTorque > 40, "should slip and still pull", e.car.clutchTorque); }, v4},
        {"V4 R, automatic: dabs of throttle from rest never stall it", [&](Engine& e) { at(e, 3000, LoadMode::Road); }, [](Engine& e, double t) { const double u = std::fmod(t, 1.0), p[] = {0.03, 0.1, 0.2, 0.35}; e.ctl.pedal = t > 2 && u < 0.15 ? p[int(t) % 4] : 0; e.ctl.brake = u > 0.5 ? 0.4 : 0; if (t > 0.5 && e.rpm() < 500) e.ctl.limiter = 1; }, 7.0,
         [](Engine& e, double, int, int) { return e.ctl.limiter > 0 ? std::string("stalled") : need(e.rpm() > 1000 && e.car.gear > 0, "did not keep idling", e.rpm()); }, v4},
        {"V4 R, manual: clutch dropped at idle stalls, then restarts", [&](Engine& e) { at(e, 3000, LoadMode::Road); e.ctl.autoShift = false; e.ctl.manualClutch = true; e.ctl.clutch = 1; e.car.request(1); }, [](Engine& e, double t) { e.ctl.clutch = t > 2.5 && t < 3.5 ? 0 : 1; if (t > 3.4 && t < 3.5 && std::fabs(e.rpm()) > 80) e.ctl.limiter = 1; e.ctl.starter = t > 4 && t < 7 && e.rpm() < e.spec.startedRpm; if (e.car.v > 0.2) e.ctl.brake = 0.2; }, 8.0,
         [](Engine& e, double, int, int) { return e.ctl.limiter > 0 ? std::string("did not stall") : need(e.rpm() > 1100, "did not restart", e.rpm()); }, v4},
        {"V4 R, manual: throttle and a careful clutch pull away", [&](Engine& e) { at(e, 3000, LoadMode::Road); e.ctl.autoShift = false; e.ctl.manualClutch = true; e.ctl.clutch = 1; e.car.request(1); }, [](Engine& e, double t) { e.ctl.pedal = t > 1.4 ? 0.3 : 0; e.ctl.clutch = clampv(1 - (t - 1.8) / 1.5, 0.0, 1.0); }, 5.0, [](Engine& e, double, int, int) { return need(e.car.v > 8 && e.rpm() > 2500 && e.car.clutch > 0.99, "did not pull away", e.car.v); }, v4},
    };
    cs.insert(cs.end(), bike.begin(), bike.end());
    // The BMW: as light on its feet as the Ducati, but with valve springs, and with lobes that change at 9,000 rpm
    const EngineSpec rr = bmwS1000RR();
    EngineSpec rropen = rr, rrbig = rr, rrsmall = rr; rropen.exhaustFit = ExhaustFit::Straight;
    rrbig.stroke = 0.0540; rrbig.compression = 15; rrbig.primaryLen = 0.43; rrsmall.bore = 0.077; rrsmall.stroke = 0.044; rrsmall.compression = 10; rrsmall.primaryLen = 0.47; rrsmall.intake.duration = 320; rrsmall.exhaust.duration = 310;
    const std::vector<Case> bmw = {
        {"S 1000 RR, 80 octane at full load knocks and is retarded", [&](Engine& e) { at(e, 6000, LoadMode::DynoHold); e.ctl.pedal = 1; e.spec.fuelRON = 80; }, nullptr, 2.0, [](Engine& e, double, int k, int) { double r = 0; for (double v : e.ecu.knockRetard) r += v / e.spec.cylinders; return need(k > 8 && r > 2, "expected knock and several degrees of retard", r); }, rr},
        {"S 1000 RR, its own fuel at the same point hardly does", [&](Engine& e) { at(e, 6000, LoadMode::DynoHold); e.ctl.pedal = 1; }, nullptr, 1.5, [](Engine& e, double, int, int) { double r = 0; for (double v : e.ecu.knockRetard) r += v / e.spec.cylinders; return need(r < 5, "too much knock", r); }, rr},
        {"S 1000 RR, limiter raised to 20,000 rpm floats the valves", [&](Engine& e) { at(e, 9000, LoadMode::Neutral); e.ctl.limiter = 20000; e.ctl.pedal = 1; }, nullptr, 1.5, [](Engine&, double m, int, int f) { return need(m > 16000 && f > 0, "expected valve float above 16,000 rpm", m); }, rr},
        {"S 1000 RR, throttle slammed five times a second", [&](Engine& e) { at(e, 3000, LoadMode::Neutral); }, [](Engine& e, double t) { e.ctl.pedal = t > 1 && t < 4 && std::fmod(t, 0.2) < 0.1 ? 1 : 0; }, 6.5, [&](Engine& e, double, int, int) { return need(idles(e), "should be back at idle", e.rpm()); }, rr},
        {"S 1000 RR, held right where the lobes change over", [&](Engine& e) { at(e, 9000, LoadMode::DynoHold); e.ctl.pedal = 1; }, [](Engine& e, double t) { e.ctl.dynoRpm = 8925 + 120 * std::sin(2 * kPi * 6 * t); }, 2.5, [](Engine& e, double, int, int) { return need(e.metrics.torque > 90, "should pull through it", e.metrics.torque); }, rr},
        {"S 1000 RR, cold start at -20 C", [&](Engine& e) { e.ctl.Tamb = 253.15; e.reset(false); e.ctl.ignition = true; }, [](Engine& e, double t) { e.ctl.starter = t < 4 && e.rpm() < e.spec.startedRpm; }, 5.0, [](Engine& e, double, int, int) { return need(e.rpm() > 1000, "did not keep running", e.rpm()); }, rr},
        {"S 1000 RR, straight pipe, cold start at -20 C", [&](Engine& e) { e.ctl.Tamb = 253.15; e.reset(false); e.ctl.ignition = true; }, [](Engine& e, double t) { e.ctl.starter = t < 4 && e.rpm() < e.spec.startedRpm && e.ecu.sinceStart < 0.1; if (e.ecu.sinceStart > 0.3 && e.rpm() < 600) e.ctl.limiter = 1; }, 5.0, [](Engine& e, double, int, int) { return e.ctl.limiter > 0 ? std::string("sagged or stalled") : need(e.rpm() > 1000, "did not keep running", e.rpm()); }, rropen},
        {"S 1000 RR, cold start at -20 C, 4,000 m up", [&](Engine& e) { e.ctl.Tamb = 253.15; e.ctl.pAmb = 61640; e.reset(false); e.ctl.ignition = true; }, [](Engine& e, double t) { e.ctl.starter = t < 4 && e.rpm() < e.spec.startedRpm && e.ecu.sinceStart < 0.1; if (e.ecu.sinceStart > 0.3 && e.rpm() < 600) e.ctl.limiter = 1; }, 5.0, [](Engine& e, double, int, int) { return e.ctl.limiter > 0 ? std::string("sagged or stalled") : need(e.rpm() > 1000, "did not keep running", e.rpm()); }, rr},
        {"S 1000 RR, coasting to idle in first at -20 C", [&](Engine& e) { at(e, 3000, LoadMode::Road); e.ctl.Tamb = 253.15; }, [](Engine& e, double t) { const double u = std::fmod(t, 3.2), p[] = {0.5, 0.4, 0.26, 0.6}; e.ctl.pedal = t > 3.2 && u < 0.55 ? p[int(t / 3.2) % 4] : 0; if (t > 2 && e.rpm() < 350) e.ctl.limiter = 1; }, 16.0,
         [](Engine& e, double, int, int) { return e.ctl.limiter > 0 ? std::string("stalled") : need(e.rpm() > 900, "did not keep idling", e.rpm()); }, rr},
        {"S 1000 RR, straight pipe, coasting to idle at -20 C", [&](Engine& e) { at(e, 3000, LoadMode::Road); e.ctl.Tamb = 253.15; }, [](Engine& e, double t) { const double u = std::fmod(t, 3.2), p[] = {0.5, 0.4, 0.26, 0.6}; e.ctl.pedal = t > 3.2 && u < 0.55 ? p[int(t / 3.2) % 4] : 0; if (t > 2 && e.rpm() < 350) e.ctl.limiter = 1; }, 16.0,
         [](Engine& e, double, int, int) { return e.ctl.limiter > 0 ? std::string("stalled") : need(e.rpm() > 900, "did not keep idling", e.rpm()); }, rropen},
        {"S 1000 RR, falling to idle through five gears at -20 C", [&](Engine& e) { at(e, 5000, LoadMode::Road); e.ctl.Tamb = 253.15; ride(e, 5, 5000); e.ctl.autoShift = true; e.car.clutch = 0; e.car.v = 5.2; e.car.wheel = 5.2 / e.spec.tyreRadius; }, [](Engine& e, double t) { if (t > 0.1 && ((e.ecu.idles && e.ecu.fuelCut) || e.rpm() < 500)) e.ctl.limiter = 1; }, 3.0,
         [](Engine& e, double, int, int) { return e.ctl.limiter > 0 ? std::string("lost its fuel or stalled") : need(e.rpm() > 900 && e.car.gear == 1, "did not keep idling", e.rpm()); }, rr},
        {"S 1000 RR, 4,000 m altitude loses about 40 % of its torque", [&](Engine& e) { at(e, 11000, LoadMode::DynoHold); e.ctl.pedal = 1; e.ctl.pAmb = 61640; }, nullptr, 1.5, [](Engine& e, double, int, int) { return need(e.metrics.torque > 50 && e.metrics.torque < 76, "torque out of range", e.metrics.torque); }, rr},
        {"S 1000 RR, mixture far too lean", [&](Engine& e) { at(e, 8000, LoadMode::DynoHold); e.ctl.pedal = 1; e.ctl.lambda = 1.4; }, nullptr, 1.5, [](Engine& e, double, int, int) { return need(e.metrics.torque < 84, "should be weak", e.metrics.torque); }, rr},
        {"S 1000 RR, mixture far too rich", [&](Engine& e) { at(e, 8000, LoadMode::DynoHold); e.ctl.pedal = 1; e.ctl.lambda = 0.7; }, nullptr, 1.5, nullptr, rr},
        {"S 1000 RR, ignition 20 degrees late makes a hot exhaust", [&](Engine& e) { at(e, 11000, LoadMode::DynoHold); e.ctl.pedal = 1; e.ctl.sparkTrim = -20; e.ctl.thermalRate = 60; }, nullptr, 2.0, nullptr, rr},
        {"S 1000 RR, two cylinders without spark", [&](Engine& e) { at(e, 8000, LoadMode::DynoHold); e.ctl.pedal = 1; e.ctl.cylOff[0] = e.ctl.cylOff[3] = true; }, nullptr, 1.5, [](Engine& e, double, int, int) { return need(e.metrics.torque > 20 && e.metrics.torque < 60, "torque out of range", e.metrics.torque); }, rr},
        {"S 1000 RR, bouncing off the limiter", [&](Engine& e) { at(e, 12000, LoadMode::Neutral); e.ctl.pedal = 1; }, nullptr, 2.0, [](Engine&, double m, int, int f) { return need(m < 15050 && f == 0, "overshot the limiter or floated a valve", m); }, rr},
        {"S 1000 RR, radiator fans off, no cooling air: boils", [&](Engine& e) { at(e, 11000, LoadMode::DynoHold); e.ctl.pedal = 1; e.ctl.wind = 0; e.ctl.fans = 0; e.ctl.thermalRate = 60; }, nullptr, 2.5, [](Engine& e, double, int, int) { return need(e.thermal.mixT > 388, "should overheat", e.thermal.mixT - 273.15); }, rr},
        {"S 1000 RR, stroked to 1,086 cc, 15:1", [&](Engine& e) { at(e, 9500, LoadMode::DynoHold); e.ctl.pedal = 1; }, nullptr, 1.5, [](Engine& e, double, int, int) { return need(e.metrics.torque > 105, "should be strong", e.metrics.torque); }, rrbig},
        {"S 1000 RR, 820 cc, 10:1, wild cams", [&](Engine& e) { at(e, 14000, LoadMode::DynoHold); e.ctl.pedal = 1; }, nullptr, 1.5, [](Engine& e, double, int, int) { return need(e.metrics.torque > 40, "should run", e.metrics.torque); }, rrsmall},
        {"S 1000 RR, straight pipe, full power", [&](Engine& e) { at(e, 13500, LoadMode::DynoHold); e.ctl.pedal = 1; e.ctl.thermalRate = 25; }, nullptr, 1.5, [](Engine& e, double, int, int) { return need(e.metrics.torque > 96 && e.metrics.torque < 122, "torque out of range", e.metrics.torque); }, rropen},
        {"S 1000 RR, straight pipe, bouncing off the limiter", [&](Engine& e) { at(e, 12000, LoadMode::Neutral); e.ctl.pedal = 1; }, nullptr, 2.0, [](Engine&, double m, int, int) { return need(m < 15050, "overshot the limiter", m); }, rropen},
        {"light solver, S 1000 RR, full power", [&](Engine& e) { at(e, 13500, LoadMode::DynoHold); e.ctl.pedal = 1; }, nullptr, 1.2, [](Engine& e, double, int, int) { return need(e.metrics.torque > 98 && e.metrics.torque < 116, "torque out of range", e.metrics.torque); }, rr},
        {"light solver, S 1000 RR, straight pipe", [&](Engine& e) { at(e, 13500, LoadMode::DynoHold); e.ctl.pedal = 1; }, nullptr, 1.2, nullptr, rropen},
        {"S 1000 RR, pedal lifted in second: fuel cut, then idle", [&](Engine& e) { at(e, 8500, LoadMode::Road); ride(e, 2, 8500); e.ctl.pedal = 1; }, [](Engine& e, double t) { e.ctl.pedal = t < 0.8 ? 1 : 0; e.ctl.brake = t > 1.5 ? 0.4 : 0; if (t > 1.1 && t < 1.5 && (!e.ecu.overrun || e.car.accel > -0.6)) e.ctl.limiter = 1; if (t > 1.5 && (e.rpm() < 3000 || t > 4.5)) e.ctl.clutch = 1; }, 7.0,
         [&](Engine& e, double, int, int) { return e.ctl.limiter > 0 && e.ctl.limiter < 2 ? std::string("no engine braking") : need(idles(e), "should idle", e.rpm()); }, rr},
        {"S 1000 RR, clutch pulled at speed: revs free, then drives", [&](Engine& e) { at(e, 8000, LoadMode::Road); ride(e, 3, 8000); e.ctl.pedal = 0.6; }, [](Engine& e, double t) { e.ctl.clutch = t > 0.4 && t < 1.2 ? 1 : 0; if (t > 1.1 && t < 1.2 && (e.rpm() < 13000 || e.car.accel > 0 || e.car.clutch > 0.01)) e.ctl.limiter = 1; }, 2.2,
         [](Engine& e, double, int, int) { const double lag = e.car.wheel * e.car.ratio(e.spec) / kRpm - e.rpm(); return e.ctl.limiter > 0 ? std::string("did not disconnect the engine") : need(e.car.accel > 0.5 && std::fabs(lag) < 120, "did not take up the drive again", lag); }, rr},
        {"S 1000 RR, half a clutch slips under full load", [&](Engine& e) { at(e, 10000, LoadMode::Road); ride(e, 4, 10000); e.ctl.pedal = 1; e.ctl.clutch = 0.72; }, nullptr, 0.8, [](Engine& e, double, int, int) { return need(e.rpm() - e.car.wheel * e.car.ratio(e.spec) / kRpm > 500 && e.car.clutchTorque > 40, "should slip and still pull", e.car.clutchTorque); }, rr},
        {"S 1000 RR, automatic: dabs of throttle never stall it", [&](Engine& e) { at(e, 3000, LoadMode::Road); }, [](Engine& e, double t) { const double u = std::fmod(t, 1.0), p[] = {0.03, 0.1, 0.2, 0.35}; e.ctl.pedal = t > 2 && u < 0.15 ? p[int(t) % 4] : 0; e.ctl.brake = u > 0.5 ? 0.4 : 0; if (t > 0.5 && e.rpm() < 500) e.ctl.limiter = 1; }, 7.0,
         [](Engine& e, double, int, int) { return e.ctl.limiter > 0 ? std::string("stalled") : need(e.rpm() > 900 && e.car.gear > 0, "did not keep idling", e.rpm()); }, rr},
        {"S 1000 RR, manual: clutch dropped at idle, then restarts", [&](Engine& e) { at(e, 3000, LoadMode::Road); e.ctl.autoShift = false; e.ctl.manualClutch = true; e.ctl.clutch = 1; e.car.request(1); }, [](Engine& e, double t) { e.ctl.clutch = t > 2.5 && t < 3.5 ? 0 : 1; if (t > 3.4 && t < 3.5 && std::fabs(e.rpm()) > 80) e.ctl.limiter = 1; e.ctl.starter = t > 4 && t < 7 && e.rpm() < e.spec.startedRpm; if (e.car.v > 0.2) e.ctl.brake = 0.2; }, 8.0,
         [](Engine& e, double, int, int) { return e.ctl.limiter > 0 ? std::string("did not stall") : need(e.rpm() > 950, "did not restart", e.rpm()); }, rr},
        {"S 1000 RR, manual: throttle and a careful clutch pull away", [&](Engine& e) { at(e, 3000, LoadMode::Road); e.ctl.autoShift = false; e.ctl.manualClutch = true; e.ctl.clutch = 1; e.car.request(1); }, [](Engine& e, double t) { e.ctl.pedal = t > 1.4 ? 0.3 : 0; e.ctl.clutch = clampv(1 - (t - 1.8) / 1.5, 0.0, 1.0); }, 5.0, [](Engine& e, double, int, int) { return need(e.car.v > 8 && e.rpm() > 2500 && e.car.clutch > 0.99, "did not pull away", e.car.v); }, rr},
    };
    cs.insert(cs.end(), bmw.begin(), bmw.end());
    // The Cosworth: next to no flywheel, gas for valve springs, twenty thousand rpm, and a gearbox that never opens its clutch on the way up
    const EngineSpec ca = cosworthCA2006();
    EngineSpec cabig = ca, casmall = ca;
    cabig.stroke = 0.0440; cabig.compression = 15; cabig.primaryLen = 0.56; cabig.trumpetLen = 0.110;
    casmall.bore = 0.092; casmall.stroke = 0.036; casmall.compression = 10; casmall.primaryLen = 0.48; casmall.trumpetLen = 0.045; casmall.intake.duration = casmall.exhaust.duration = 340;
    const std::vector<Case> formula = {
        {"CA2006, 80 octane at full load knocks and is retarded", [&](Engine& e) { at(e, 14500, LoadMode::DynoHold); e.ctl.pedal = 1; e.spec.fuelRON = 80; }, nullptr, 1.6, [](Engine& e, double, int k, int) { double r = 0; for (double v : e.ecu.knockRetard) r += v / e.spec.cylinders; return need(k > 8 && r > 2, "expected knock and several degrees of retard", r); }, ca},
        {"CA2006, its own fuel at the same point hardly does", [&](Engine& e) { at(e, 14500, LoadMode::DynoHold); e.ctl.pedal = 1; }, nullptr, 1.2, [](Engine& e, double, int, int) { double r = 0; for (double v : e.ecu.knockRetard) r += v / e.spec.cylinders; return need(r < 5, "too much knock", r); }, ca},
        {"CA2006, limiter raised to 23,500 rpm: valves float", [&](Engine& e) { at(e, 12000, LoadMode::Neutral); e.ctl.limiter = 23500; }, [](Engine& e, double t) { e.ctl.pedal = t < 1.2 ? 1 : 0; }, 3.5, [&](Engine& e, double m, int, int f) { return need(m > 22800 && f > 0 && idles(e), "expected valve float above 22,800 rpm, and to idle again after it", m); }, ca},
        {"CA2006, bouncing off the limiter: none does", [&](Engine& e) { at(e, 12000, LoadMode::Neutral); e.ctl.pedal = 1; }, nullptr, 1.6, [](Engine&, double m, int, int f) { return need(m < 20450 && f == 0, "overshot the limiter or floated a valve", m); }, ca},
        {"CA2006, throttle slammed five times a second", [&](Engine& e) { at(e, 5000, LoadMode::Neutral); }, [](Engine& e, double t) { e.ctl.pedal = t > 1 && t < 3 && std::fmod(t, 0.2) < 0.1 ? 1 : 0; }, 5.0, [&](Engine& e, double, int, int) { return need(idles(e), "should be back at idle", e.rpm()); }, ca},
        {"CA2006, cold start at -20 C", [&](Engine& e) { e.ctl.Tamb = 253.15; e.reset(false); e.ctl.ignition = true; }, [](Engine& e, double t) { e.ctl.starter = t < 4 && e.rpm() < e.spec.startedRpm; }, 5.0, [](Engine& e, double, int, int) { return need(e.rpm() > 3000, "did not keep running", e.rpm()); }, ca},
        {"CA2006, coasting to idle in first at -20 C", [&](Engine& e) { at(e, 5500, LoadMode::Road); e.ctl.Tamb = 253.15; }, [](Engine& e, double t) { const double u = std::fmod(t, 3.2), p[] = {0.5, 0.4, 0.26, 0.6}; e.ctl.pedal = t > 3.2 && u < 0.55 ? p[int(t / 3.2) % 4] : 0; if (t > 2 && e.rpm() < 1500) e.ctl.limiter = 1; }, 10.0,
         [](Engine& e, double, int, int) { return e.ctl.limiter > 0 ? std::string("stalled") : need(e.rpm() > 3000, "did not keep idling", e.rpm()); }, ca},
        {"CA2006, 4,000 m altitude loses about 40 % of its torque", [&](Engine& e) { at(e, 17000, LoadMode::DynoHold); e.ctl.pedal = 1; e.ctl.pAmb = 61640; }, nullptr, 1.2, [](Engine& e, double, int, int) { return need(e.metrics.torque > 130 && e.metrics.torque < 200, "torque out of range", e.metrics.torque); }, ca},
        {"CA2006, mixture far too lean", [&](Engine& e) { at(e, 15000, LoadMode::DynoHold); e.ctl.pedal = 1; e.ctl.lambda = 1.4; }, nullptr, 1.2, [](Engine& e, double, int, int) { return need(e.metrics.torque < 235, "should be weak", e.metrics.torque); }, ca},
        {"CA2006, mixture far too rich", [&](Engine& e) { at(e, 15000, LoadMode::DynoHold); e.ctl.pedal = 1; e.ctl.lambda = 0.7; }, nullptr, 1.2, nullptr, ca},
        {"CA2006, ignition 20 degrees late makes a very hot exhaust", [&](Engine& e) { at(e, 18000, LoadMode::DynoHold); e.ctl.pedal = 1; e.ctl.sparkTrim = -20; e.ctl.thermalRate = 60; }, nullptr, 1.6, nullptr, ca},
        {"CA2006, three cylinders without spark", [&](Engine& e) { at(e, 15000, LoadMode::DynoHold); e.ctl.pedal = 1; e.ctl.cylOff[0] = e.ctl.cylOff[3] = e.ctl.cylOff[6] = true; }, nullptr, 1.2, [](Engine& e, double, int, int) { return need(e.metrics.torque > 90 && e.metrics.torque < 200, "torque out of range", e.metrics.torque); }, ca},
        {"CA2006, no blowers, no wind: boils in spite of its pressure cap", [&](Engine& e) { at(e, 15000, LoadMode::DynoHold); e.ctl.pedal = 1; e.ctl.wind = 0; e.ctl.fans = 0; e.ctl.thermalRate = 60; }, nullptr, 2.5, [](Engine& e, double, int, int) { return need(e.thermal.mixT > 405, "should overheat", e.thermal.mixT - 273.15); }, ca},
        {"CA2006, stroked to 2.66 litres, 15:1", [&](Engine& e) { at(e, 15000, LoadMode::DynoHold); e.ctl.pedal = 1; }, nullptr, 1.2, [](Engine& e, double, int, int) { return need(e.metrics.torque > 285, "should be strong", e.metrics.torque); }, cabig},
        {"CA2006, 1.9 litres, 10:1, wilder cams", [&](Engine& e) { at(e, 18000, LoadMode::DynoHold); e.ctl.pedal = 1; }, nullptr, 1.2, [](Engine& e, double, int, int) { return need(e.metrics.torque > 120, "should run", e.metrics.torque); }, casmall},
        {"light solver, CA2006, full power", [&](Engine& e) { at(e, 19000, LoadMode::DynoHold); e.ctl.pedal = 1; }, nullptr, 1.2, [](Engine& e, double, int, int f) { return need(e.metrics.torque > 265 && e.metrics.torque < 310 && f == 0, "torque out of range, or a valve loose", e.metrics.torque); }, ca},
        {"CA2006, pedal lifted in second: fuel cut, then idle", [&](Engine& e) { at(e, 13000, LoadMode::Road); ride(e, 2, 13000); e.ctl.pedal = 1; }, [](Engine& e, double t) { e.ctl.pedal = t < 0.8 ? 1 : 0; e.ctl.brake = t > 1.5 ? 0.3 : 0; if (t > 1.1 && t < 1.5 && (!e.ecu.overrun || e.car.accel > -3)) e.ctl.limiter = 1; if (t > 1.5 && (e.rpm() < 6500 || t > 4)) e.ctl.clutch = 1; }, 6.0,
         [&](Engine& e, double, int, int) { return e.ctl.limiter > 0 && e.ctl.limiter < 2 ? std::string("no engine braking") : need(idles(e), "should idle", e.rpm()); }, ca},
        {"CA2006, flat out from third to seventh, and braked to a halt", [&](Engine& e) { at(e, 15000, LoadMode::Road); ride(e, 3, 15000); e.ctl.autoShift = true; e.ctl.brake = 0; }, [](Engine& e, double) { if (e.car.gear == 7) e.ctl.brake = 0.8; e.ctl.pedal = e.ctl.brake > 0 ? 0 : 1; }, 13.0,
         [&](Engine& e, double m, int, int f) { return need(m > 18500 && m < 20450 && f == 0 && e.car.v < 0.5 && e.car.gear == 1 && idles(e), "should have gone through all gears and be idling at a standstill", e.car.gear); }, ca},
        {"CA2006, seventh to first at top speed: turned down", [&](Engine& e) { at(e, 19000, LoadMode::Road); ride(e, 7, 19000); }, [](Engine& e, double t) { if (t > 0.2 && t < 0.3 && !e.car.refuses(e.spec, 1)) e.car.request(1); if (t > 0.3 && t < 0.4 && !e.car.refuses(e.spec, 6)) e.car.request(6); }, 1.5, [](Engine& e, double m, int, int f) { return need(e.car.gear == 7 || (e.car.gear == 6 && m < 20450 && f == 0), "should have refused to over-rev", m); }, ca},
        {"CA2006, clutch pressed at speed: revs free, then drives", [&](Engine& e) { at(e, 11000, LoadMode::Road); ride(e, 3, 11000); e.ctl.pedal = 0.7; }, [](Engine& e, double t) { e.ctl.clutch = t > 0.4 && t < 1.0 ? 1 : 0; if (t > 0.9 && t < 1.0 && (e.rpm() < 15500 || e.car.accel > 0 || e.car.clutch > 0.01)) e.ctl.limiter = 1; }, 1.8,
         [](Engine& e, double, int, int) { const double lag = e.car.wheel * e.car.ratio(e.spec) / kRpm - e.rpm(); return e.ctl.limiter > 0 ? std::string("did not disconnect the engine") : need(e.car.accel > 0.5 && std::fabs(lag) < 200, "did not take up the drive again", lag); }, ca},
        {"CA2006, half a clutch slips under full load", [&](Engine& e) { at(e, 15000, LoadMode::Road); ride(e, 4, 15000); e.ctl.pedal = 1; e.ctl.clutch = 0.72; }, nullptr, 0.6, [](Engine& e, double, int, int) { return need(e.rpm() - e.car.wheel * e.car.ratio(e.spec) / kRpm > 500 && e.car.clutchTorque > 100, "should slip and still pull", e.car.clutchTorque); }, ca},
        {"CA2006, automatic: dabs of throttle never stall it", [&](Engine& e) { at(e, 5000, LoadMode::Road); }, [](Engine& e, double t) { const double u = std::fmod(t, 1.0), p[] = {0.03, 0.1, 0.2, 0.35}; e.ctl.pedal = t > 2 && u < 0.15 ? p[int(t) % 4] : 0; e.ctl.brake = u > 0.5 ? 0.4 : 0; if (t > 0.5 && e.rpm() < 1500) e.ctl.limiter = 1; }, 6.0,
         [](Engine& e, double, int, int) { return e.ctl.limiter > 0 ? std::string("stalled") : need(e.rpm() > 3000 && e.car.gear > 0, "did not keep idling", e.rpm()); }, ca},
        {"CA2006, automatic: lifts and brakes as first gear bites", [&](Engine& e) { at(e, 5000, LoadMode::Road); }, [](Engine& e, double t) { const int n = int(t / 1.1); const double u = t - 1.1 * n, on = 0.10 + 0.045 * (n % 8), p[] = {0.25, 0.4, 0.6, 1.0}; const bool go = n > 0 && u < on; e.ctl.pedal = go ? p[n % 4] : 0; e.ctl.brake = !go && u < on + 0.45 && n > 0 ? 0.9 : 0; if (t > 0.5 && e.rpm() < 1300) e.ctl.limiter = 1; }, 10.0,
         [](Engine& e, double, int, int) { return e.ctl.limiter > 0 ? std::string("stalled") : need(e.rpm() > 3000 && e.car.gear > 0, "did not keep idling", e.rpm()); }, ca},
        {"CA2006, manual: clutch dropped at idle, then restarts", [&](Engine& e) { at(e, 5000, LoadMode::Road); e.ctl.autoShift = false; e.ctl.manualClutch = true; e.ctl.clutch = 1; e.car.request(1); }, [](Engine& e, double t) { e.ctl.clutch = t > 2.0 && t < 3.0 ? 0 : 1; if (t > 2.9 && t < 3.0 && std::fabs(e.rpm()) > 80) e.ctl.limiter = 1; e.ctl.starter = t > 3.5 && t < 6 && e.rpm() < e.spec.startedRpm; if (e.car.v > 0.2) e.ctl.brake = 0.2; }, 6.5,
         [](Engine& e, double, int, int) { return e.ctl.limiter > 0 ? std::string("did not stall") : need(e.rpm() > 3000, "did not restart", e.rpm()); }, ca},
        {"CA2006, manual: throttle and a careful clutch pull away", [&](Engine& e) { at(e, 5000, LoadMode::Road); e.ctl.autoShift = false; e.ctl.manualClutch = true; e.ctl.clutch = 1; e.car.request(1); }, [](Engine& e, double t) { e.ctl.pedal = t > 1.0 ? 0.35 : 0; e.ctl.clutch = clampv(1 - (t - 1.4) / 1.5, 0.0, 1.0); }, 4.5, [](Engine& e, double, int, int) { return need(e.car.v > 8 && e.rpm() > 4000 && e.car.clutch > 0.99, "did not pull away", e.car.v); }, ca},
    };
    cs.insert(cs.end(), formula.begin(), formula.end());
    const auto named = [](const EngineSpec& s) { return std::string(s.machine == Machine::Miata ? "miata" : s.machine == Machine::V4r ? "v4r" : s.machine == Machine::S1000rr ? "s1000rr" : s.machine == Machine::Ca2006 ? "ca2006" : "lfa"); };
    const auto skip = [&](const EngineSpec& s) { return !only.empty() && only != named(s); };
    for (size_t k = 0, n = cs.size(); k < n; ++k)        // whatever the straight pipes have to stand, the others have to as well, and all three with headers and map to match
        if (cs[k].spec.straightPipe())
            for (int f = 0; f < 6; ++f) {
                const ExhaustFit fit = ExhaustFit(f % 3); const bool matched = f > 2;
                if (!matched && fit != ExhaustFit::Race) continue;       // the straight pipe itself, and the engine as sold, which has cases of its own
                Case c = cs[k]; c.spec = c.spec.fitted(fit, matched);
                const size_t at = c.name.find("straight pipe");
                c.name.replace(at, c.name.compare(at, 14, "straight pipes") ? 13 : 14, std::string(fit == ExhaustFit::Stock ? "stock exhaust" : fit == ExhaustFit::Race ? "racing exhaust" : "straight pipe") + (matched ? " and all to match" : ""));
                if (const size_t s = c.name.find(": stronger than stock"); s != std::string::npos) {
                    c.name.erase(s);           // which the stock exhaust cannot be: the LFA makes some 466 N m there as it was sold
                    if (fit == ExhaustFit::Stock) c.verdict = [](Engine& e, double, int, int) { return need(e.metrics.torque > 450 && e.metrics.torque < 485, "torque out of range", e.metrics.torque); };
                }
                cs.push_back(std::move(c));
            }
    std::erase_if(cs, [&](const Case& c) { return skip(c.spec) || part == "swaps"; });
    std::vector<std::string> out(cs.size());
    std::atomic<int> fails{0};
    parallel(cs.size(), 4, [&](size_t k) {
        const Case& c = cs[k];
        auto e = std::make_unique<Engine>(c.spec, c.name.find("light") == 0 ? 32000.0 : 48000.0);
        c.setup(*e);
        std::string err;
        double top = 0; int knocks = 0, floats = 0;
        const long n = long(c.seconds * e->rate);
        const double t = e->time;
        for (long s = 0; s < n && err.empty(); ++s) {
            if (s % 48 == 0 && c.drive) c.drive(*e, e->time - t);
            e->step();
            if (s % 32 == 0) err = audit(*e);
            if (s % 480 == 0 && s > 0) { top = std::max(top, e->rpm()); for (auto& q : e->cylinders()) { knocks += q.last.knock; floats += q.inV.floating || q.exV.floating; } }
        }
        if (!err.empty()) err = "unphysical: " + err;
        else if (c.verdict) err = c.verdict(*e, top, knocks, floats);
        if (!err.empty()) ++fails;
        char b[400];
        std::snprintf(b, sizeof b, "  %s %-52s %s\n", err.empty() ? "PASS" : "FAIL", c.name.c_str(), err.c_str());
        out[k] = b;
    });
    for (auto& s : out) std::fputs(s.c_str(), stdout);
    for (int k = 0; k < 10; ++k) {         // changing solver in mid-run must not be noticeable
        const bool up = k % 2; const EngineSpec s = k < 2 ? EngineSpec{} : k < 4 ? k24 : k < 6 ? v4 : k < 8 ? rr : ca;
        const double rpm = k < 4 ? 7500 : k < 6 ? 13000 : k < 8 ? 12000 : 18000;
        if (skip(s)) continue;
        auto a = std::make_unique<Engine>(s, up ? 32000.0 : 48000.0);
        at(*a, rpm, LoadMode::DynoHold); a->ctl.pedal = 1; a->run(1.2);
        auto mass = [](const Engine& e) { double m = 0; for (const Pipe& p : e.net.pipes) for (int i = p.o; i < p.o + p.n; ++i) m += e.net.rho[i] * e.net.vol[i]; return m; };
        auto mean = [](Engine& e, double sec) { double T = 0; long n = long(sec * e.rate); for (long k = 0; k < n; ++k) { e.step(); T += e.gasTorque; } return T / double(n); };
        const double before = mean(*a, 0.24), m0 = mass(*a), phase = a->cyl[0].phi;
        const auto t1 = std::chrono::steady_clock::now();
        auto b = std::make_unique<Engine>(s, up ? 48000.0 : 32000.0);
        b->adopt(*a);
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t1).count(), m1 = mass(*b);
        int floats = 0, mis = 0;
        for (int k = 0; k < 400; ++k) { b->step(); for (auto& q : b->cylinders()) floats += q.inV.floating || q.exV.floating; }
        const double after = mean(*b, 0.24);
        for (auto& q : b->cylinders()) mis += q.last.misfire;
        const std::string bad = audit(*b);
        const bool ok = std::fabs(m1 / m0 - 1) < 0.002 && std::fabs(after / before - 1) < 0.03 && !floats && !mis && bad.empty() && a->cyl[0].phi == phase;
        if (!ok) ++fails;
        std::printf("  %s %ssolver swapped at %.0f rpm, %s: gas %+.3f %%, torque %+.1f %%, %d valves loose, %d misfires, %.0f ms %s\n", ok ? "PASS" : "FAIL", k < 2 ? "" : k < 4 ? "Miata, " : k < 6 ? "V4 R, " : k < 8 ? "S 1000 RR, " : "CA2006, ", rpm, up ? "light to full" : "full to light", 100 * (m1 / m0 - 1), 100 * (after / before - 1), floats, mis, ms, bad.c_str());
    }
    // Nor may a change of exhaust upset the engine: from each to each of the others, flat out and strolling
    struct Swap { EngineSpec from, to; double rpm, pedal; std::string said; };
    std::vector<Swap> swaps;
    for (const EngineSpec& car : {EngineSpec{}, k24, v4, rr}) {
        if (skip(car) || part == "cases") continue;
        const double fast = car.machine == Machine::Lfa ? 8000 : car.machine == Machine::Miata ? 7500 : car.machine == Machine::V4r ? 14000 : 13000;
        // 0 to 2 with the headers it was sold with, 3 to 5 with those to match: every change of exhaust, and every change of headers
        for (int a = 0; a < 6; ++a) for (int b = 0; b < 6; ++b) if (a != b && (a / 3 == b / 3 ? a < 3 || (a + 1) % 3 == b % 3 : a % 3 == b % 3)) for (bool flat : {true, false}) {
            Swap w{car, car, flat ? fast : car.motorcycle() ? 5000.0 : 2500.0, flat ? 1.0 : 0.3, {}};
            w.from = car.fitted(ExhaustFit(a % 3), a > 2); w.to = car.fitted(ExhaustFit(b % 3), b > 2);
            swaps.push_back(w);
        }
    }
    parallel(swaps.size(), 4, [&](size_t k) {
        Swap& w = swaps[k];
        auto a = std::make_unique<Engine>(w.from);
        at(*a, w.rpm, LoadMode::DynoHold); a->ctl.pedal = w.pedal; a->run(1.0);
        auto b = std::make_unique<Engine>(w.to);
        b->adopt(*a);
        std::string bad; int floats = 0, mis = 0; double top = 0;
        for (int j = 0; j < 24000 && bad.empty(); ++j) {
            b->step();
            if (j % 16 == 0) bad = audit(*b);
            for (const auto& q : b->cylinders()) { floats += q.inV.floating || q.exV.floating; mis += q.last.misfire; }
            top = std::max(top, std::fabs(b->rpm() / w.rpm - 1));
        }
        bool flows = true;                 // out of the outlets that it has now, and no others
        for (int q = 0; q < kMaxTips; ++q) flows &= (b->src.tipQ[q] != 0) == (q < w.to.outlets());
        const bool ok = bad.empty() && !floats && !mis && top < 0.08 && flows && b->spec.exhaustFit == w.to.exhaustFit && b->spec.match == w.to.match && b->spec.primaryLen == w.to.primaryLen;
        if (!ok) ++fails;
        static const char* name[3] = {"stock", "race", "straight"};
        const auto all = [&](const EngineSpec& s) { return std::string(name[int(s.exhaustFit)]) + (s.match ? " matched" : ""); };
        char s[400];
        std::snprintf(s, sizeof s, "  %s %s, exhaust changed at %.0f rpm, %s to %s: speed strays %.1f %%, %d valves loose, %d misfires%s %s\n", ok ? "PASS" : "FAIL", w.to.name, w.rpm, all(w.from).c_str(), all(w.to).c_str(), 100 * top, floats, mis, flows ? "" : ", wrong outlets", bad.c_str());
        w.said = s;
    });
    for (const Swap& w : swaps) std::fputs(w.said.c_str(), stdout);
    std::printf(fails ? "\n%d FAILED" : "\nAll extreme cases passed", int(fails));
    std::printf("  (%.1f s)\n", std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    return fails ? 1 : 0;
}
