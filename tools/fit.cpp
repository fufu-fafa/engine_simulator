// Fits the dimensions nobody ever published (runner lengths, port sizes, cam durations) to the curve that was
// published. Random local search; prints the best set found within the time budget.
#include <chrono>
#include <cstdio>
#include "bench.h"
using namespace bench;

struct Dim { const char* name; double lo, hi, x, sigma; };
struct Aim { double rpm, torque, weight; };

int main(int argc, char** argv) {
    double budget = 45; int threads = 4; bool civic = false;
    std::vector<std::pair<const char*, double>> from;
    for (int i = 1; i < argc; ++i) {
        if (!std::strcmp(argv[i], "-car") && i + 1 < argc) civic = carNamed(argv[++i]).machine == Machine::Civic;
        else if (!std::strcmp(argv[i], "-j") && i + 1 < argc) threads = atoi(argv[++i]);
        else if (argv[i][0] == '-' && i + 1 < argc) { from.push_back({argv[i], atof(argv[i + 1])}); ++i; }
        else budget = atof(argv[i]);
    }
    const EngineSpec s = specOf(civic ? Machine::Civic : Machine::Lfa); const CombustionModel cm;      // the search starts from the current specification
    // LFA, published: 480 Nm at 6,800, 412 kW (452 Nm) at 8,700, and at least 432 Nm from 3,700 to 9,000 rpm.
    std::vector<Aim> target = {{3700, 441, 1.4}, {4300, 446, 1.2}, {5200, 458, 0.7}, {6000, 468, 0.7}, {6800, 480, 1.6}, {7800, 468, 0.8}, {8700, 452, 1.6}, {9000, 440, 1.0}};
    std::vector<Dim> d = {{"-Lt", 0.11, 0.26, s.trumpetLen, 0.012}, {"-Lp", 0.60, 0.80, s.primaryLen, 0.025}, {"-Dp", 0.043, 0.047, s.primaryDia, 0.0008}, {"-Dt", 0.044, 0.050, s.throttleDia, 0.0010},
                          {"-Cf", 0.50, 0.66, s.intake.flowMax, 0.018}, {"-Li", 0.0104, 0.0120, s.intake.lift, 0.0003}, {"-Du", 276, 298, s.intake.duration, 3}, {"-Dx", 266, 288, s.exhaust.duration, 3}, {"-wos", 1.10, 1.65, cm.woschni, 0.03}};
    std::vector<double> angles = {0};                  // 0 = as the ECU's map has it
    if (civic) {
        // The Civic's one published figure is its peak power at the wheels. The shape is that of another K24A2 with
        // sharper cams, and counts for little. Here the cam angle is chosen anew for every candidate.
        target.clear();
        const double scale = CivicData::wheelHp / 233.0;
        for (int k = 0; k < 8; ++k) target.push_back({CivicData::rpm[k], scale * CivicData::wheel[k] / CivicData::wheelShare * CivicData::hp / (CivicData::rpm[k] * kRpm), k < 6 ? 0.12 : 1.5});
        d = {{"-Lt", 0.17, 0.36, s.trumpetLen, 0.02}, {"-Drun", 0.043, 0.050, s.runnerDia, 0.001}, {"-Vp", 0.0016, 0.0045, s.plenumVol, 0.0004}, {"-Ld", 0.40, 1.10, s.ductLen, 0.08},
             {"-Lp", 0.38, 0.75, s.primaryLen, 0.04}, {"-Ls", 0.20, 0.85, s.secondaryLen, 0.07}, {"-Cf", 0.70, 0.84, s.intake.flowMax, 0.02}, {"-Cfx", 0.66, 0.71, s.exhaust.flowMax, 0.01}, {"-Dport", 0.043, 0.047, s.portDia, 0.0008}};
        angles = {90, 99, 108};
    }
    for (const auto& f : from) for (auto& q : d) if (!std::strcmp(f.first, q.name)) q.x = f.second;
    auto eval = [&](const std::vector<double>& x, std::vector<double>& T) {
        Setup su; su.spec = s; su.settle = civic ? 0.38 : 0.65; su.measure = civic ? 0.09 : 0.12;
        for (size_t i = 0; i < d.size(); ++i) su.option(d[i].name, x[i]);
        if (civic) { su.spec.trumpetDia = su.spec.runnerDia + 0.003; su.spec.tolerance = 0; su.cm.cyclic = 0; }
        const size_t na = angles.size();
        std::vector<double> all(target.size() * na);
        parallel(all.size(), threads, [&](size_t k) { Setup u = su; u.inP = angles[k % na]; const Result r = measure(u, target[k / na].rpm); all[k] = r.error.empty() ? r.m.torque : 0; });
        T.assign(target.size(), 0);
        double e = 0;
        for (size_t k = 0; k < target.size(); ++k) { for (size_t a = 0; a < na; ++a) T[k] = std::max(T[k], all[k * na + a]); e += target[k].weight * sqr((T[k] - target[k].torque) / 4.5); }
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
    for (size_t k = 0; k < target.size(); ++k) std::printf("  %5.0f rpm: %5.0f Nm (target %3.0f)  %5.1f kW\n", target[k].rpm, bT[k], target[k].torque, bT[k] * target[k].rpm * kRpm * 1e-3);
}
