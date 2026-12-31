// Headers and maps made to match an exhaust: do they earn their keep, and does the map know the engine it belongs to?
#include <chrono>
#include <cstdio>
#include "../tools/bench.h"
using namespace bench;

int main(int argc, char** argv) {          // lfa, miata, v4r or s1000rr
    const auto t0 = std::chrono::steady_clock::now();
    int fails = 0;
    const auto say = [&](bool ok, const char* f, auto... a) { fails += !ok; std::printf(ok ? "  PASS " : "  FAIL "); std::printf(f, a...); std::printf("\n"); };
    for (const char* name : {"lfa", "miata", "v4r", "s1000rr"}) {
        if (argc > 1 && std::strcmp(argv[1], name)) continue;
        const EngineSpec car = carNamed(name);
        // So close together that no hole fits in between, wherever the points of the maps may be
        std::vector<double> rpm;
        const double from = car.motorcycle() ? 5500 : 1700, step = car.motorcycle() ? 650 : 350;
        for (double r = from; r < car.limit() - 150; r += step) rpm.push_back(r);
        const size_t n = rpm.size();
        struct Point { double torque = 0, learned = 0; };
        std::vector<Point> p(6 * n);
        parallel(p.size(), 6, [&](size_t k) {
            Setup u; u.spec = car.fitted(ExhaustFit(k / 2 / n), k / n % 2); u.settle = 0.9; u.measure = 0.25;
            p[k].torque = measure(u, rpm[k % n]).m.torque;
            if (k % n % 3) return;
            auto e = std::make_unique<Engine>(u.spec);      // how far is the map off the air that really comes in?
            e->ctl.ignition = true; e->ctl.mode = LoadMode::DynoHold; e->ctl.pedal = 1; e->ctl.dynoRpm = rpm[k % n]; e->ctl.thermalRate = 25; e->ctl.limiter = 2 * rpm[k % n];
            for (double& o : e->om) o = rpm[k % n] * kRpm;
            e->run(0.9);
            for (int c = 0; c < car.cylinders; ++c) p[k].learned += e->ecu.airLearn[c] / car.cylinders;
        });
        for (int f = 0; f < 3; ++f) {
            static const char* what[3] = {"stock exhaust", "racing exhaust", "straight pipes"};
            const Point *was = &p[size_t(2 * f) * n], *now = &p[size_t(2 * f + 1) * n];
            std::printf("%s, %s: full-load torque with headers and map as sold, and made to match\n      ", car.name, what[f]);
            for (size_t k = 0; k < n; ++k) std::printf(" %5.0f rpm %5.1f %5.1f", rpm[k], was[k].torque, now[k].torque);
            std::printf("\n");
            double mean = 0, top = 0, worst = 1e9, where = 0, off = 0, offWas = 0;
            for (size_t k = 0; k < n; ++k) {
                const double g = 100 * (now[k].torque / was[k].torque - 1);
                mean += g / double(n); if (g < worst) { worst = g; where = rpm[k]; } if (2 * k >= n) top += g / double(n - (n + 1) / 2);
                if (k % 3 == 0) { off = std::max(off, 100 * std::fabs(now[k].learned - 1)); offWas = std::max(offWas, 100 * std::fabs(was[k].learned - 1)); }
            }
            say(mean > 0 && top > -0.2, "it gains %.1f %% on average, %.1f %% in the upper half", mean, top);
            say(worst > -2.5, "and has no holes: at worst %+.1f %%, at %.0f rpm", worst, where);
            say(off < 7, "the map is no more than %.1f %% off the air that comes in (as sold %.1f %%)", off, offWas);
        }
    }
    std::printf(fails ? "\n%d FAILED" : "\nAll matching tests passed", fails);
    std::printf("  (%.1f s)\n", std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    return fails ? 1 : 0;
}
