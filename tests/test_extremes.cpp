// Robustness: settings a curious user will try. Nothing may become unphysical, and the engine has to react the
// way a real one would.
#include <chrono>
#include <cstdio>
#include "../tools/bench.h"
using namespace bench;

struct Case {
    const char* name;
    std::function<void(Engine&)> setup;                    // before the run
    std::function<void(Engine&, double)> drive;             // every millisecond, with the time in seconds
    double seconds;
    std::function<std::string(Engine&, double maxRpm, int knocks, int floats)> verdict;     // empty = fine
    EngineSpec spec{};
};

static std::string need(bool ok, const char* what, double v) { char b[120]; std::snprintf(b, sizeof b, "%s (got %.3g)", what, v); return ok ? "" : b; }

int main() {
    const auto t0 = std::chrono::steady_clock::now();
    auto at = [](Engine& e, double rpm, LoadMode m) { e.ctl.ignition = true; e.ctl.mode = m; e.ctl.dynoRpm = rpm; for (double& o : e.om) o = rpm * kRpm; };
    EngineSpec big; big.bore = 0.094; big.stroke = 0.092; big.borePitch = 0.103; big.compression = 15; big.primaryLen = 0.56; big.trumpetLen = 0.09;
    EngineSpec small; small.bore = 0.078; small.stroke = 0.060; small.compression = 8; small.primaryLen = 0.80; small.trumpetLen = 0.26; small.bankAngle = 60; small.intake.duration = 320; small.exhaust.duration = 310;
    EngineSpec open; open.straightPipe = true;
    std::vector<Case> cs = {
        {"80 octane at full load knocks and is retarded", [&](Engine& e) { at(e, 3000, LoadMode::DynoHold); e.ctl.pedal = 1; e.spec.fuelRON = 80; }, nullptr, 3.0, [](Engine& e, double, int k, int) { double r = 0; for (double v : e.ecu.knockRetard) r += v / kCyl; return need(k > 20 && r > 2, "expected knock and several degrees of retard", r); }},
        {"100 octane at the same point does not", [&](Engine& e) { at(e, 3000, LoadMode::DynoHold); e.ctl.pedal = 1; }, nullptr, 2.0, [](Engine&, double, int k, int) { return need(k < 25, "too much knock", k); }},
        {"limiter raised to 14,000 rpm floats the valves", [&](Engine& e) { at(e, 5000, LoadMode::Neutral); e.ctl.limiter = 14000; e.ctl.pedal = 1; }, nullptr, 2.5, [](Engine&, double m, int, int f) { return need(m > 10200 && f > 0, "expected valve float above 10,000 rpm", m); }},
        {"throttle slammed five times a second", [&](Engine& e) { at(e, 2000, LoadMode::Neutral); }, [](Engine& e, double t) { e.ctl.pedal = std::fmod(t, 0.2) < 0.1 ? 1 : 0; }, 3.0, nullptr},
        {"cold start at -20 C", [&](Engine& e) { e.ctl.Tamb = 253.15; e.reset(false); e.ctl.ignition = true; }, [](Engine& e, double t) { e.ctl.starter = t < 4 && e.rpm() < 560; }, 7.0, [](Engine& e, double, int, int) { return need(e.rpm() > 900, "did not keep running", e.rpm()); }},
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
        {"straight pipes, cold start at -20 C", [&](Engine& e) { e.ctl.Tamb = 253.15; e.reset(false); e.ctl.ignition = true; }, [](Engine& e, double t) { e.ctl.starter = t < 4 && e.rpm() < 560; }, 7.0, [](Engine& e, double, int, int) { return need(e.rpm() > 900, "did not keep running", e.rpm()); }, open},
        {"light solver, straight pipes", [&](Engine& e) { at(e, 8700, LoadMode::DynoHold); e.ctl.pedal = 1; }, nullptr, 1.5, nullptr, open},
        {"light solver, full power", [&](Engine& e) { at(e, 8700, LoadMode::DynoHold); e.ctl.pedal = 1; }, nullptr, 1.5, nullptr},
        {"stalled in gear, then restarted", [&](Engine& e) { at(e, 900, LoadMode::DynoHold); e.ctl.dynoRpm = 200; }, [](Engine& e, double t) { if (t > 1.0) { e.ctl.mode = LoadMode::Neutral; e.ctl.starter = e.rpm() < 560 && t < 5; } }, 5.5, [](Engine& e, double, int, int) { return need(e.rpm() > 700, "did not restart", e.rpm()); }},
    };
    std::vector<std::string> out(cs.size());
    std::atomic<int> fails{0};
    parallel(cs.size(), 4, [&](size_t k) {
        const Case& c = cs[k];
        auto e = std::make_unique<Engine>(c.spec, std::string(c.name).find("light") == 0 ? 32000.0 : 48000.0);
        c.setup(*e);
        std::string err;
        double top = 0; int knocks = 0, floats = 0;
        const long n = long(c.seconds * e->rate);
        const double t = e->time;
        for (long s = 0; s < n && err.empty(); ++s) {
            if (s % 48 == 0 && c.drive) c.drive(*e, e->time - t);
            e->step();
            if (s % 32 == 0) err = audit(*e);
            if (s % 480 == 0) { top = std::max(top, e->rpm()); for (auto& q : e->cyl) { knocks += q.last.knock; floats += q.inV.floating || q.exV.floating; } }
        }
        if (!err.empty()) err = "unphysical: " + err;
        else if (c.verdict) err = c.verdict(*e, top, knocks, floats);
        if (!err.empty()) ++fails;
        char b[400];
        std::snprintf(b, sizeof b, "  %s %-52s %s\n", err.empty() ? "PASS" : "FAIL", c.name, err.c_str());
        out[k] = b;
    });
    for (auto& s : out) std::fputs(s.c_str(), stdout);
    for (int up = 0; up < 2; ++up) {       // changing solver in mid-run must not be noticeable
        auto a = std::make_unique<Engine>(EngineSpec{}, up ? 32000.0 : 48000.0);
        at(*a, 7500, LoadMode::DynoHold); a->ctl.pedal = 1; a->run(1.2);
        auto mass = [](const Engine& e) { double m = 0; for (const Pipe& p : e.net.pipes) for (int i = p.o; i < p.o + p.n; ++i) m += e.net.rho[i] * e.net.vol[i]; return m; };
        auto mean = [](Engine& e, double sec) { double T = 0; long n = long(sec * e.rate); for (long k = 0; k < n; ++k) { e.step(); T += e.gasTorque; } return T / double(n); };
        const double before = mean(*a, 0.24), m0 = mass(*a), phase = a->cyl[0].phi;
        const auto t1 = std::chrono::steady_clock::now();
        auto b = std::make_unique<Engine>(EngineSpec{}, up ? 48000.0 : 32000.0);
        b->adopt(*a);
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t1).count(), m1 = mass(*b);
        int floats = 0, mis = 0;
        for (int k = 0; k < 400; ++k) { b->step(); for (auto& q : b->cyl) floats += q.inV.floating || q.exV.floating; }
        const double after = mean(*b, 0.24);
        for (auto& q : b->cyl) mis += q.last.misfire;
        const std::string bad = audit(*b);
        const bool ok = std::fabs(m1 / m0 - 1) < 0.002 && std::fabs(after / before - 1) < 0.03 && !floats && !mis && bad.empty() && a->cyl[0].phi == phase;
        if (!ok) ++fails;
        std::printf("  %s solver swapped at 7,500 rpm, %s: gas %+.3f %%, torque %+.1f %%, %d valves loose, %d misfires, %.0f ms %s\n", ok ? "PASS" : "FAIL", up ? "light to full" : "full to light", 100 * (m1 / m0 - 1), 100 * (after / before - 1), floats, mis, ms, bad.c_str());
    }
    for (int k = 0; k < 4; ++k) {          // nor may a change of exhaust upset the engine
        const bool straight = k % 2 == 0; const double rpm = k < 2 ? 8000 : 2500, pedal = k < 2 ? 1 : 0.3;
        EngineSpec from, to; from.straightPipe = !straight; to.straightPipe = straight;
        auto a = std::make_unique<Engine>(from);
        at(*a, rpm, LoadMode::DynoHold); a->ctl.pedal = pedal; a->run(1.0);
        auto b = std::make_unique<Engine>(to);
        b->adopt(*a);
        std::string bad; int floats = 0, mis = 0; double top = 0;
        for (int j = 0; j < 24000 && bad.empty(); ++j) {
            b->step();
            if (j % 16 == 0) bad = audit(*b);
            for (const auto& q : b->cyl) { floats += q.inV.floating || q.exV.floating; mis += q.last.misfire; }
            top = std::max(top, std::fabs(b->rpm() / rpm - 1));
        }
        const bool flows = straight ? b->src.tipQ[2] == 0 && b->src.tipU[0] != 0 : b->src.tipU[2] != 0;
        const bool ok = bad.empty() && !floats && !mis && top < 0.08 && flows && b->spec.straightPipe == straight;
        if (!ok) ++fails;
        std::printf("  %s exhaust changed at %.0f rpm, %s: speed strays %.1f %%, %d valves loose, %d misfires %s\n", ok ? "PASS" : "FAIL", rpm, straight ? "stock to straight" : "straight to stock", 100 * top, floats, mis, bad.c_str());
    }
    std::printf(fails ? "\n%d FAILED" : "\nAll extreme cases passed", int(fails));
    std::printf("  (%.1f s)\n", std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    return fails ? 1 : 0;
}
