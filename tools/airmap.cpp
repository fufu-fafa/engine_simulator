// Measures trapped air by speed and load. The table it prints is the ECU's air map (EcuMap::air): against throttle opening
// for an engine with a throttle at every port, against manifold pressure for one that has a plenum behind its throttle.
#include <cstdio>
#include "bench.h"
using namespace bench;

int main(int argc, char** argv) {
    EngineSpec spec;
    int threads = 4;
    double from = 0;                        // only the rows from this speed up
    for (int i = 1; i + 1 < argc; i += 2) if (!std::strcmp(argv[i], "-car")) spec = carNamed(argv[i + 1]); else if (!std::strcmp(argv[i], "-j")) threads = atoi(argv[i + 1]); else if (!std::strcmp(argv[i], "-from")) from = atof(argv[i + 1]);
    const EcuMap& map = *spec.map;
    const size_t kR = std::size(map.airRpm), kO = std::size(map.airLoad);
    std::vector<double> open(map.airLoad, map.airLoad + kO);
    if (map.byPressure) open = {0.0, 0.02, 0.04, 0.065, 0.09, 0.12, 0.16, 0.22, 0.32, 0.50, 1.0};
    struct Point { double air = 0, through = 0, pressure = 0; };
    std::vector<Point> r(kR * open.size());
    parallel(r.size(), threads, [&](size_t k) {
        const double n = map.airRpm[k / open.size()], t = open[k % open.size()];
        if (n < from) return;
        auto e = std::make_unique<Engine>(spec);
        e->ctl.mode = LoadMode::DynoHold; e->ctl.dynoRpm = n; e->ctl.ignition = true; e->ctl.pedal = 1; e->ctl.throttleHold = t; e->ctl.limiter = std::max(15000.0, 2 * n);
        for (int m = 0; m < Engine::kMass; ++m) e->om[m] = n * kRpm;
        e->ecu.throttle = t;
        e->run(0.35 + 420.0 / n + (map.byPressure ? 600.0 / n : 0.0));      // the plenum has to empty first
        // Few cylinders breathe unevenly from cycle to cycle, so it takes a few turns to tell the mean
        Point& p = r[k];
        for (int turn = 0; turn < 12; ++turn) { e->run(120.0 / n); p.pressure += e->ecu.manifold / 12; p.through += e->metrics.ve / 12; for (const auto& c : e->cylinders()) p.air += c.last.air / spec.cylinders / 12; }
        p.air /= e->ctl.pAmb / (kRAir * e->ctl.Tamb) * e->spec.sweptVol();
        // What a misfire leaves behind is in the cylinder again a turn later: only what came in through the valves is new
        if (map.byPressure) p.air = std::min(p.air, p.through);
    });
    for (size_t i = 0; i < kR; ++i) {
        if (map.airRpm[i] < from) continue;
        const Point* p = &r[i * open.size()];
        std::printf("     {");
        for (size_t j = 0; j < kO; ++j) {
            double a = p[j].air;
            if (map.byPressure) {        // read off between the two nearest pressures that came about; beyond them in proportion
                size_t q = 0; while (q + 2 < open.size() && p[q + 1].pressure < map.airLoad[j]) ++q;
                const double f = (map.airLoad[j] - p[q].pressure) / std::max(1e-6, p[q + 1].pressure - p[q].pressure);
                a = f < 0 ? p[q].air * std::max(0.3, map.airLoad[j] / p[q].pressure) : f > 1 ? p[q + 1].air * map.airLoad[j] / p[q + 1].pressure : lerpv(p[q].air, p[q + 1].air, f);
            }
            std::printf("%.3f%s", a, j + 1 < kO ? ", " : "},");
        }
        std::printf("   // %.0f rpm", map.airRpm[i]);
        if (map.byPressure) { std::printf(", pressure"); for (size_t j = 0; j < open.size(); ++j) std::printf(" %.2f", p[j].pressure); }
        std::printf("\n");
    }
}
