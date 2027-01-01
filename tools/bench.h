#pragma once
// Shared helpers for the headless tools: parameter overrides and steady-state measurement.
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <map>
#include <string>
#include <thread>
#include <vector>
#include "../src/core/engine.h"

namespace bench {
using namespace v10;

// "lfa", "miata", "v4r", "s1000rr" or "ca2006", as every tool takes after -car
inline EngineSpec carNamed(const char* name) {
    if (!std::strcmp(name, "miata")) return miataK24();
    if (!std::strcmp(name, "v4r")) return panigaleV4R();
    if (!std::strcmp(name, "s1000rr")) return bmwS1000RR();
    if (!std::strcmp(name, "ca2006")) return cosworthCA2006();
    if (std::strcmp(name, "lfa")) { std::fprintf(stderr, "unknown car %s: lfa, miata, v4r, s1000rr or ca2006\n", name); std::exit(1); }
    return EngineSpec{};
}

struct Setup {
    EngineSpec spec;
    CombustionModel cm;
    double pedal = 1.0, inP = 0, exP = 0, settle = 1.2, measure = 0.3, rate = 48000;
    // Consumes "-name value" pairs that match a model or spec field.
    bool option(const std::string& k, double v) {
        if (k == "-race" || k == "-straight") { spec = spec.fitted(v == 0 ? ExhaustFit::Stock : k == "-race" ? ExhaustFit::Race : ExhaustFit::Straight, spec.match != nullptr); return true; }
        if (k == "-matched") { if (v != 0) spec = spec.fitted(spec.exhaustFit, true); return true; }       // headers and map made for that exhaust
        const std::map<std::string, double*> m = {
            {"-turb", &cm.turb}, {"-dev", &cm.develop}, {"-scale", &cm.scale}, {"-wos", &cm.woschni},
            {"-Lt", &spec.trumpetLen}, {"-Lport", &spec.portLen}, {"-Dt", &spec.throttleDia}, {"-Dport", &spec.portDia}, {"-Dtr", &spec.trumpetDia},
            {"-Lp", &spec.primaryLen}, {"-Ls", &spec.secondaryLen}, {"-Ld", &spec.ductLen}, {"-Vp", &spec.plenumVol}, {"-Drun", &spec.runnerDia}, {"-Dp", &spec.primaryDia}, {"-Lc", &spec.collectorLen}, {"-De", &spec.pipeDia},
            {"-Li", &spec.intake.lift}, {"-Lx", &spec.exhaust.lift}, {"-Du", &spec.intake.duration}, {"-Dx", &spec.exhaust.duration},
            {"-Dv", &spec.intake.dia}, {"-Dxv", &spec.exhaust.dia}, {"-Cf", &spec.intake.flowMax}, {"-Cfx", &spec.exhaust.flowMax},
            {"-vtec", &spec.vtecRpm}, {"-Lil", &spec.intakeLow.lift}, {"-Dul", &spec.intakeLow.duration}, {"-Lh", &spec.hornLen}, {"-horn", &spec.hornRpm}, {"-Ds", &spec.secondaryDia}, {"-Lpipe", &spec.pipeLen}, {"-Dtip", &spec.tipDia}, {"-Ltip", &spec.tipLen}, {"-Vm", &spec.mufflerVol}, {"-Dcat", &spec.catDia}, {"-Lcat", &spec.catStart}, {"-holes", &spec.throughHoles},
            {"-Dsn", &spec.snorkelDia}, {"-p", &pedal}, {"-in", &inP}, {"-ex", &exP}, {"-t", &settle}, {"-m", &measure}, {"-rate", &rate}};
        auto it = m.find(k);
        if (it == m.end()) return false;
        *it->second = v;
        return true;
    }
};

struct Result { Metrics m; double ca10 = 0, ca50 = 0, ca90 = 0, spark = 0, resid = 0; int knock = 0; std::string error; };

inline std::string audit(const Engine& e) {
    char b[256];
    auto bad = [](double x, double lo, double hi) { return !(x >= lo && x <= hi); };
    // An unfired charge that starts near TDC expands far below ambient on the first turn, more so in the cold, be it the first
    // start or one after a stall; and so does what a cylinder draws on at full revs when it has not fired before, or gets no fuel.
    const double cold = 225.0 * std::min(1.0, e.ctl.Tamb / 298.15);
    for (const auto& c : e.cylinders())
        if (bad(c.p, 5e2, 3e7) || bad(c.T, e.time < 0.25 || c.last.misfire || c.fuelIn < 1e-8 || e.ecu.cranking ? 200.0 : cold, 3700) || bad(c.mass(), 1e-6, 5e-3)) {
            std::snprintf(b, sizeof b, "t=%.5f cylinder %d phi=%.1f p=%.4g T=%.4g m=%.4g", e.time, c.id + 1, c.phi / kDeg, c.p, c.T, c.mass());
            return b;
        }
    for (const auto& q : e.net.pipes)
        for (int i = q.o; i < q.o + q.n; ++i)
            if (bad(e.net.p[i], 3e3, 3e6) || bad(e.sampleT(i), 120, 3400)) {
                std::snprintf(b, sizeof b, "t=%.5f %s[%d] cell %d/%d p=%.4g T=%.4g u=%.4g", e.time, q.def.name.c_str(), q.def.index, i - q.o, q.n, e.net.p[i], e.sampleT(i), e.net.u[i]);
                return b;
            }
    return {};
}

inline Result measure(const Setup& su, double rpm, const std::function<void(Engine&)>& tweak = nullptr) {
    auto e = std::make_unique<Engine>(su.spec, su.rate);
    e->comb = su.cm;
    e->ctl.ignition = true; e->ctl.mode = LoadMode::DynoHold; e->ctl.pedal = su.pedal; e->ctl.dynoRpm = rpm;
    e->ctl.inPhase = su.inP; e->ctl.exPhase = su.exP; e->ctl.thermalRate = 25;
    if (rpm > su.spec.fuelCut - 500) e->ctl.limiter = 2 * rpm;            // not to be tripped while the revs settle
    for (int m = 0; m < Engine::kMass; ++m) e->om[m] = rpm * kRpm;
    if (tweak) tweak(*e);
    Result r;
    const long N0 = long(su.settle * e->rate), N1 = N0 + long(std::max(su.measure, 360.0 / rpm) * e->rate);
    double last = -1; int n = 0;
    Metrics a; a = Metrics(); a.lambda = 0; a.egt = 0;
    for (long s = 0; s < N1; ++s) {
        e->step();
        if (s % 16 == 0) { r.error = audit(*e); if (!r.error.empty()) return r; }
        if (s > N0 && e->metrics.torque != last) {
            last = e->metrics.torque;
            const Metrics& m = e->metrics;
            a.rpm += m.rpm; a.torque += m.torque; a.powerKW += m.powerKW; a.ve += m.ve; a.imep += m.imep; a.pmep += m.pmep; a.fmep += m.fmep; a.bsfc += m.bsfc;
            a.egt += m.egt; a.pMax += m.pMax; a.lambda += m.lambda; a.qFuel += m.qFuel; a.qCool += m.qCool; a.qExhaust += m.qExhaust; a.airflow += m.airflow; ++n;
        }
    }
    n = std::max(n, 1);
    for (double* x : {&a.rpm, &a.torque, &a.powerKW, &a.ve, &a.imep, &a.pmep, &a.fmep, &a.bsfc, &a.egt, &a.pMax, &a.lambda, &a.qFuel, &a.qCool, &a.qExhaust, &a.airflow}) *x /= n;
    r.m = a;
    const int nc = e->spec.cylinders;
    for (int i = 0; i < nc; ++i) { const auto& L = e->cyl[i].last; r.ca10 += L.ca10 / nc; r.ca50 += L.ca50 / nc; r.ca90 += L.ca90 / nc; r.spark += e->ecu.spark[i] / nc; r.resid += L.resid / nc; r.knock += L.knock; }
    return r;
}

inline void parallel(size_t n, int threads, const std::function<void(size_t)>& f) {
    std::atomic<size_t> next{0};
    std::vector<std::thread> pool;
    for (int t = 0; t < threads; ++t) pool.emplace_back([&] { for (size_t k; (k = next++) < n;) f(k); });
    for (auto& t : pool) t.join();
}

}  // namespace bench
