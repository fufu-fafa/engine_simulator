// Fits the dimensions Toyota never published (runner lengths, port sizes, cam durations) to the curve it did
// publish. Random local search; prints the best set found within the time budget.
#include <chrono>
#include <cstdio>
#include "bench.h"
using namespace bench;

struct Dim { const char* name; double lo, hi, x, sigma; };

int main(int argc, char** argv) {
    const double budget = argc > 1 ? atof(argv[1]) : 45;
    // Published: 480 Nm at 6,800, 412 kW (452 Nm) at 8,700, and at least 432 Nm from 3,700 to 9,000 rpm.
    const std::vector<std::array<double, 3>> target = {{3700, 441, 1.4}, {4300, 446, 1.2}, {5200, 458, 0.7}, {6000, 468, 0.7}, {6800, 480, 1.6}, {7800, 468, 0.8}, {8700, 452, 1.6}, {9000, 440, 1.0}};
    const EngineSpec s; const CombustionModel cm;      // the search starts from the current specification
    std::vector<Dim> d = {{"-Lt", 0.11, 0.26, s.trumpetLen, 0.012}, {"-Lp", 0.60, 0.80, s.primaryLen, 0.025}, {"-Dp", 0.043, 0.047, s.primaryDia, 0.0008}, {"-Dt", 0.044, 0.050, s.throttleDia, 0.0010},
                          {"-Cf", 0.50, 0.66, s.intake.flowMax, 0.018}, {"-Li", 0.0104, 0.0120, s.intake.lift, 0.0003}, {"-Du", 276, 298, s.intake.duration, 3}, {"-Dx", 266, 288, s.exhaust.duration, 3}, {"-wos", 1.10, 1.65, cm.woschni, 0.03}};
    for (int i = 2; i + 1 < argc; i += 2) for (auto& q : d) if (!std::strcmp(argv[i], q.name)) q.x = atof(argv[i + 1]);
    auto eval = [&](const std::vector<double>& x, std::vector<double>& T) {
        Setup su; su.settle = 0.65; su.measure = 0.12;
        for (size_t i = 0; i < d.size(); ++i) su.option(d[i].name, x[i]);
        T.assign(target.size(), 0);
        parallel(target.size(), 4, [&](size_t k) { const Result r = measure(su, target[k][0]); T[k] = r.error.empty() ? r.m.torque : 0; });
        double e = 0;
        for (size_t k = 0; k < target.size(); ++k) e += target[k][2] * sqr((T[k] - target[k][1]) / 4.5);
        return e;
    };
    std::vector<double> best, T, bT;
    for (auto& q : d) best.push_back(q.x);
    const auto t0 = std::chrono::steady_clock::now();
    auto el = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); };
    double be = eval(best, bT);
    Rng rng; rng.s ^= uint64_t(best[0] * 1e6);
    int n = 0;
    while (el() < budget) {
        const double shrink = 1.0 - 0.75 * el() / budget;
        std::vector<double> x = best;
        for (size_t i = 0; i < d.size(); ++i) if (rng.uni() < 0.45f) x[i] = clampv(x[i] + shrink * d[i].sigma * rng.gauss(), d[i].lo, d[i].hi);
        const double e = eval(x, T);
        ++n;
        if (e < be) { be = e; best = x; bT = T; }
    }
    std::printf("%d candidates, error %.1f\n", n, be);
    for (size_t i = 0; i < d.size(); ++i) std::printf(" %s %.5g", d[i].name, best[i]);
    std::printf("\n");
    for (size_t k = 0; k < target.size(); ++k) std::printf("  %5.0f rpm: %5.0f Nm (target %3.0f)  %5.1f kW\n", target[k][0], bT[k], target[k][1], bT[k] * target[k][0] * kRpm * 1e-3);
}
