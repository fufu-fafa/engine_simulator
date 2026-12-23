// Measures trapped air against throttle opening and speed. The table it prints is the ECU's alpha-N map.
#include <cstdio>
#include "bench.h"
using namespace bench;

int main() {
    const std::vector<double> rpm = {700, 1000, 1500, 2200, 3200, 4500, 6000, 7500, 9000}, thr = {0.0, 0.004, 0.010, 0.022, 0.045, 0.085, 0.15, 0.28, 0.55, 1.0};
    std::vector<double> r(rpm.size() * thr.size());
    parallel(r.size(), 4, [&](size_t k) {
        auto e = std::make_unique<Engine>(EngineSpec{});
        const double n = rpm[k / thr.size()], t = thr[k % thr.size()];
        e->ctl.mode = LoadMode::DynoHold; e->ctl.dynoRpm = n; e->ctl.ignition = true; e->ctl.pedal = 1; e->ctl.throttleHold = t;
        for (int m = 0; m < Engine::kMass; ++m) e->om[m] = n * kRpm;
        e->ecu.throttle = t;
        e->run(0.35 + 420.0 / n);
        double a = 0;
        for (const auto& c : e->cyl) a += c.last.air / kCyl;
        r[k] = a / (e->ctl.pAmb / (kRAir * e->ctl.Tamb) * e->spec.sweptVol());
    });
    for (size_t i = 0; i < rpm.size(); ++i) {
        std::printf("        {");
        for (size_t j = 0; j < thr.size(); ++j) std::printf("%.3f%s", r[i * thr.size() + j], j + 1 < thr.size() ? ", " : "},");
        std::printf("   // %.0f rpm\n", rpm[i]);
    }
}
