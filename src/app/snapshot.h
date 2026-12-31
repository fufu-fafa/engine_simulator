#pragma once
#include <memory>
#include "../core/acoustics.h"

namespace app {

using v10::kMaxCyl;

// Everything the picture and the instruments need, copied out of the simulation thread in one go.
struct Snapshot {
    double time = 0, theta = 0, rpm = 0, omega = 0;
    double throttle = 0, dt = 0;
    double th[v10::Engine::kMass]{};
    struct Cyl {
        double phi, x, p, T, inLift, exLift, flameR, Tb, burned, heat, tHead, tPiston, tLiner, tExV, spark, knock;
        bool burning, floating, inHigh;
        v10::Cylinder::Cycle last;
    } cyl[kMaxCyl];
    int cells = 0;
    float gas[1400][4];            // p, T, u, wall T
    float extra[1400][4];          // peak wall T, burned, fuel, burn rate
    v10::ThermalSystem thermal{v10::EngineSpec{}};
    v10::Ecu ecu;
    v10::Metrics metrics;
    v10::MountMotion mount;
    v10::Vehicle car;
    double oilPressure = 0, oilFlow = 0, gasTorque = 0, frictionTorque = 0, loadTorque = 0, inPhase = 0, exPhase = 0, wind = 0, crankcase = 0;
    double catT[2]{}, twist = 0, sweepRpm = 0, plenum = 0;
    double bearing[kMaxCyl][2]{};
    float traceP[kMaxCyl][v10::Engine::kBins]{}, traceIn[kMaxCyl][v10::Engine::kBins]{}, traceEx[kMaxCyl][v10::Engine::kBins]{}, traceTq[v10::Engine::kBins]{};
    bool sweepDone = false;
    double tipTemp = 300, tipBurned = 0, tipVel = 0, afterfire = 0;
    double tipFlame = 0, tipFuel = 0;          // W burning at the outlets, unburned share of the gas there
    float solo[v10::Acoustics::kCount]{};
    double spl = 0, cpuLoad = 0;
    v10::EngineSpec spec;
};

// ref is the pipe layout the 3D model was bound to (the 48 kHz grid). A lighter solver has fewer, longer cells, so
// its fields are interpolated onto that layout.
inline void capture(const v10::Engine& e, Snapshot& s, std::vector<float>& peak, const std::vector<v10::Pipe>* ref = nullptr) {
    s.time = e.time; s.theta = e.theta; s.rpm = e.rpm(); s.omega = e.omega; s.dt = e.dt; s.spec = e.spec;
    for (int k = 0; k < v10::Engine::kMass; ++k) s.th[k] = e.th[k];
    s.throttle = e.ecu.throttle;
    for (int i = 0; i < e.spec.cylinders; ++i) {
        const v10::Cylinder& c = e.cyl[i];
        s.cyl[i] = {c.phi, c.x, c.pressure(), c.T, c.inV.y, c.exV.y, c.flameR, c.Tb, c.m0 > 0 ? c.mb / c.m0 : 0, c.heatRate, c.TwHead, c.TwPiston, c.TwLiner, c.TwExV, e.ecu.spark[i], c.knockAmp, c.burning, c.inV.floating || c.exV.floating, c.inHigh, c.last};
        for (int k = 0; k < 2; ++k) s.bearing[i][k] = e.bearing[i][k];
    }
    const std::vector<v10::Pipe>& out = ref ? *ref : e.net.pipes;
    const int n = std::min(out.back().o + out.back().n + 1, 1399);
    s.cells = n;
    if (int(peak.size()) != n) peak.assign(size_t(n), 300.0f);
    double fire = 0;
    for (size_t p = 0; p < out.size(); ++p) {
        const v10::Pipe &q = e.net.pipes[p], &r = out[p];
        for (int k = 0; k < r.n; ++k) {
            const float x = v10::clampv((float(k) + 0.5f) * float(q.n) / float(r.n) - 0.5f, 0.0f, float(q.n - 1));
            const int a = q.o + int(x), b = std::min(a + 1, q.o + q.n - 1), i = r.o + k;
            if (i >= n) break;
            const float f = x - float(int(x));
            const auto mix = [&](const float* v) { return v[a] + (v[b] - v[a]) * f; };
            const float P = mix(e.net.p), R = mix(e.net.r);
            s.gas[i][0] = P; s.gas[i][1] = P / (v10::kRgas * R); s.gas[i][2] = mix(e.net.u); s.gas[i][3] = mix(e.net.Tw);
            peak[size_t(i)] = std::max(peak[size_t(i)], s.gas[i][3]);
            s.extra[i][0] = peak[size_t(i)]; s.extra[i][1] = mix(e.net.y1); s.extra[i][2] = mix(e.net.y2); s.extra[i][3] = mix(e.net.burn);
        }
        for (int i = q.o; i < q.o + q.n; ++i) fire += double(e.net.burn[i]) * e.net.vol[i];
    }
    s.afterfire = fire;
    s.tipFlame = s.tipFuel = 0;
    for (int k = 0; k < e.spec.outlets(); ++k) {       // fuel that leaves hot enough to light in the open air, and what is already alight in the last pipes
        const v10::Pipe& q = e.net.pipes[size_t(e.iTip[k])];
        const int i = q.o + q.n - 1;
        const double out = std::max(0.0f, e.net.r[i] * e.net.u[i]) * e.net.aR[i] * e.net.y2[i] * v10::kLHV;
        s.tipFlame += out * v10::smooth01((e.net.T(i) - 960.0) / 90.0);
        for (int c = q.o; c <= i; ++c) s.tipFlame += double(e.net.burn[c]) * e.net.vol[c];
        s.tipFuel = std::max(s.tipFuel, double(e.net.y2[i]));
    }
    s.thermal = e.thermal; s.ecu = e.ecu; s.metrics = e.metrics; s.mount = e.mount; s.car = e.car;
    s.oilPressure = e.oilPressure; s.oilFlow = e.oilFlow; s.gasTorque = e.gasTorque; s.frictionTorque = e.frictionTorque; s.loadTorque = e.loadTorque;
    s.inPhase = e.ecu.inPhase; s.exPhase = e.ecu.exPhase; s.wind = e.windNow; s.catT[0] = e.catT[0]; s.catT[1] = e.catT[1]; s.crankcase = e.crankcase;
    s.twist = e.th[2] - e.th[1 + e.spec.throws]; s.sweepRpm = e.sweepRpm; s.sweepDone = e.sweepDone;
    const v10::Pipe& pl = e.net.pipes[size_t(e.iPlenum)];
    s.plenum = e.net.p[pl.o + pl.n / 2];
    std::copy(&e.traceP[0][0], &e.traceP[0][0] + kMaxCyl * v10::Engine::kBins, &s.traceP[0][0]);
    std::copy(&e.tracePortIn[0][0], &e.tracePortIn[0][0] + kMaxCyl * v10::Engine::kBins, &s.traceIn[0][0]);
    std::copy(&e.tracePortEx[0][0], &e.tracePortEx[0][0] + kMaxCyl * v10::Engine::kBins, &s.traceEx[0][0]);
    std::copy(e.traceTorque, e.traceTorque + v10::Engine::kBins, s.traceTq);
    const v10::Pipe& tp = e.net.pipes[size_t(e.iTip[0])];
    s.tipTemp = e.sampleT(tp.o + tp.n - 1); s.tipBurned = e.net.y1[tp.o + tp.n - 1]; s.tipVel = e.net.u[tp.o + tp.n - 1];
}

}  // namespace app
