// Fits the dimensions nobody ever published (runner lengths, port sizes, cam durations) to the curve that was
// published. Random local search; prints the best set found within the time budget.
#include <chrono>
#include <cstdio>
#include "bench.h"
using namespace bench;

struct Dim { const char* name; double lo, hi, x, sigma; };
struct Aim { double rpm, torque, weight; };

int main(int argc, char** argv) {
    double budget = 45; int threads = 4; Machine car = Machine::Lfa;
    std::vector<std::pair<const char*, double>> from;
    for (int i = 1; i < argc; ++i) {
        if (!std::strcmp(argv[i], "-car") && i + 1 < argc) car = carNamed(argv[++i]).machine;
        else if (!std::strcmp(argv[i], "-j") && i + 1 < argc) threads = atoi(argv[++i]);
        else if (argv[i][0] == '-' && i + 1 < argc) { from.push_back({argv[i], atof(argv[i + 1])}); ++i; }
        else budget = atof(argv[i]);
    }
    const bool miata = car == Machine::Miata, bike = car == Machine::V4r, bmw = car == Machine::S1000rr, f1 = car == Machine::Ca2006;
    const EngineSpec s = specOf(car); const CombustionModel cm;      // the search starts from the current specification
    // LFA, published: 480 Nm at 6,800, 412 kW (452 Nm) at 8,700, and at least 432 Nm from 3,700 to 9,000 rpm.
    std::vector<Aim> target = {{3700, 441, 1.4}, {4300, 446, 1.2}, {5200, 458, 0.7}, {6000, 468, 0.7}, {6800, 480, 1.6}, {7800, 468, 0.8}, {8700, 452, 1.6}, {9000, 440, 1.0}};
    std::vector<Dim> d = {{"-Lt", 0.11, 0.26, s.trumpetLen, 0.012}, {"-Lp", 0.60, 0.80, s.primaryLen, 0.025}, {"-Dp", 0.043, 0.047, s.primaryDia, 0.0008}, {"-Dt", 0.044, 0.050, s.throttleDia, 0.0010},
                          {"-Cf", 0.50, 0.66, s.intake.flowMax, 0.018}, {"-Li", 0.0104, 0.0120, s.intake.lift, 0.0003}, {"-Du", 276, 298, s.intake.duration, 3}, {"-Dx", 266, 288, s.exhaust.duration, 3}, {"-wos", 1.10, 1.65, cm.woschni, 0.03}};
    std::vector<double> angles = {0};                  // 0 = as the ECU's map has it
    if (miata) {
        // Peak power and torque at the wheels were published. The speeds they belong to are those of the same engine in
        // another car. Here the cam angle is chosen anew for every candidate.
        const double kW = MiataData::wheelHp * MiataData::hp / MiataData::wheelShare;
        const auto at = [&](double rpm, double share) { return share * kW / (rpm * kRpm); };
        const double peak = MiataData::wheelLbft * MiataData::lbft / MiataData::wheelShare;
        target = {{3500, 0.88 * peak, 0.2}, {4400, 0.95 * peak, 0.4}, {MiataData::torqueRpm, peak, 1.2}, {6200, at(6200, 0.95), 0.6}, {MiataData::powerRpm, at(MiataData::powerRpm, 1), 1.5}, {7600, at(7600, 0.98), 0.5}};
        d = {{"-Lt", 0.17, 0.32, s.trumpetLen, 0.02}, {"-Drun", 0.043, 0.050, s.runnerDia, 0.001}, {"-Vp", 0.0020, 0.0045, s.plenumVol, 0.0004}, {"-Ld", 0.46, 0.75, s.ductLen, 0.06},
             {"-Lp", 0.42, 0.55, s.primaryLen, 0.03}, {"-Ls", 0.33, 0.52, s.secondaryLen, 0.04}, {"-Cf", 0.70, 0.84, s.intake.flowMax, 0.02}, {"-Cfx", 0.66, 0.71, s.exhaust.flowMax, 0.01}, {"-Dport", 0.043, 0.047, s.portDia, 0.0008}};
        angles = {86, 96, 106};
    }
    if (bike) {
        // Two points were published and a third was measured at the rear wheel. What the curve does between them is drawn
        // after the usual shape of such an engine's, and counts for less. The camshafts stay as published for the engine it is
        // derived from. (The values in spec.h came out of a covariance-adapting search over these same dimensions, which also
        // asked that raising the horns should neither cost torque at the changeover nor at the power peak.)
        const auto at = [](double rpm, double kW) { return kW * 1e3 / (rpm * kRpm); };
        target = {{9500, 98, 0.15}, {V4rData::torqueRpm, V4rData::torqueNm, 1.8}, {13400, 109, 0.7}, {V4rData::powerRpm, at(V4rData::powerRpm, V4rData::powerKW), 2.0}, {V4rData::wheelRpm, at(V4rData::wheelRpm, V4rData::wheelKW / V4rData::wheelShare), 0.5}};
        d = {{"-Lt", 0.055, 0.110, s.trumpetLen, 0.004}, {"-Lport", 0.095, 0.140, s.portLen, 0.004}, {"-Dport", 0.0415, 0.0480, s.portDia, 0.0006}, {"-Cf", 0.78, 0.87, s.intake.flowMax, 0.012}, {"-Cfx", 0.72, 0.84, s.exhaust.flowMax, 0.012},
             {"-Dp", 0.0360, 0.0420, s.primaryDia, 0.0006}, {"-Lp", 0.33, 0.50, s.primaryLen, 0.015}, {"-Ds", 0.044, 0.054, s.secondaryDia, 0.0010}, {"-Ls", 0.36, 0.52, s.secondaryLen, 0.015}, {"-Lcat", 0.09, 0.32, s.catStart, 0.02}, {"-Dcat", 0.070, 0.100, s.catDia, 0.002},
             {"-De", 0.054, 0.066, s.pipeDia, 0.001}, {"-Lpipe", 0.080, 0.165, s.pipeLen, 0.008}, {"-Dtip", 0.038, 0.050, s.tipDia, 0.0010}, {"-horn", 11800, 14600, s.hornRpm, 250}, {"-Dsn", 0.055, 0.070, s.snorkelDia, 0.0015}};
    }
    if (bmw) {
        // Published: two points, and no less than 100 N m from 5,500 to 14,500 rpm. In between the curve goes by the shape of the
        // one MotoStatz measured. The speeds at which lobes and funnels change over are published too and stay as they are; next
        // to them the aims keep the torque from stepping. The lengths are those that can be laid under the engine. (The values
        // in spec.h came out of a covariance-adapting search over these same dimensions and the lobe centres.)
        const auto at = [](double rpm, double kW) { return kW * 1e3 / (rpm * kRpm); };
        target = {{3000, 80, 0.15}, {4300, 92, 0.25}, {5500, 101.5, 1.0}, {7000, 106, 0.8}, {8850, 108.5, 0.8}, {9300, 109, 0.8}, {9900, 111, 0.8}, {S1000rrData::torqueRpm, S1000rrData::torqueNm, 2.0}, {12300, 111.5, 0.9}, {S1000rrData::powerRpm, at(S1000rrData::powerRpm, S1000rrData::powerKW), 2.6}, {14450, 101.5, 1.4}};
        d = {{"-Lt", 0.055, 0.105, s.trumpetLen, 0.004}, {"-Lh", 0.030, 0.060, s.hornLen, 0.003}, {"-Lport", 0.100, 0.140, s.portLen, 0.004}, {"-Dport", 0.0380, 0.0430, s.portDia, 0.0005}, {"-Dtr", 0.0500, 0.0600, s.trumpetDia, 0.0010}, {"-Dsn", 0.0560, 0.0700, s.snorkelDia, 0.0015},
             {"-Lp", 0.425, 0.470, s.primaryLen, 0.008}, {"-Dp", 0.0340, 0.0385, s.primaryDia, 0.0005}, {"-Ls", 0.290, 0.322, s.secondaryLen, 0.006}, {"-Ds", 0.0420, 0.0520, s.secondaryDia, 0.0010}, {"-Dcat", 0.0720, 0.0840, s.catDia, 0.0015}, {"-Lcat", 0.110, 0.145, s.catStart, 0.005},
             {"-De", 0.0500, 0.0620, s.pipeDia, 0.0012}, {"-Lpipe", 0.095, 0.130, s.pipeLen, 0.005}, {"-Dtip", 0.0440, 0.0540, s.tipDia, 0.0010}, {"-Du", 288, 312, s.intake.duration, 3}, {"-Li", 0.0100, 0.0110, s.intake.lift, 0.0002}, {"-Dul", 240, 285, s.intakeLow.duration, 4}, {"-Lil", 0.0072, 0.0094, s.intakeLow.lift, 0.0003},
             {"-Dx", 276, 302, s.exhaust.duration, 3}, {"-Lx", 0.0082, 0.0092, s.exhaust.lift, 0.0002}, {"-Cf", 0.80, 0.87, s.intake.flowMax, 0.012}, {"-Cfx", 0.72, 0.82, s.exhaust.flowMax, 0.012}};
    }
    if (f1) {
        // Published: two points. A racing engine of that time pulls evenly from one to the other and on to its limiter; below, where nobody drives it,
        // the curve may do as it likes. (The values in spec.h came out of damped least squares over these same dimensions.)
        const auto at = [](double rpm, double kW) { return kW * 1e3 / (rpm * kRpm); };
        target = {{12500, 232, 0.10}, {14500, 258, 0.3}, {15800, 281, 0.7}, {Ca2006Data::torqueRpm, Ca2006Data::torqueNm, 1.6}, {18200, 286.5, 1.0}, {Ca2006Data::powerRpm, at(Ca2006Data::powerRpm, Ca2006Data::powerKW), 1.8}, {19700, 271, 0.9}};
        d = {{"-Lt", 0.055, 0.165, s.trumpetLen, 0.006}, {"-Lport", 0.098, 0.120, s.portLen, 0.003}, {"-Dport", 0.0455, 0.0535, s.portDia, 0.0006}, {"-Dt", 0.0500, 0.0580, s.throttleDia, 0.0006}, {"-Dtr", 0.0560, 0.0720, s.trumpetDia, 0.0010}, {"-Lp", 0.440, 0.640, s.primaryLen, 0.012},
             {"-Dp", 0.0360, 0.0460, s.primaryDia, 0.0006}, {"-De", 0.0540, 0.0780, s.pipeDia, 0.0012}, {"-Ltip", 0.100, 0.300, s.tipLen, 0.012}, {"-Du", 308, 330, s.intake.duration, 2}, {"-Dx", 300, 330, s.exhaust.duration, 2}, {"-Lx", 0.0120, 0.0150, s.exhaust.lift, 0.0002}, {"-Cf", 0.70, 0.86, s.intake.flowMax, 0.010}, {"-Cfx", 0.66, 0.82, s.exhaust.flowMax, 0.010}};
    }
    // At dead centre the Cosworth's pistons leave the valves next to no room: 13.3 to 1 in a bore of 98 mm is 3.2 mm of height, and pockets cost compression
    const auto open = [](const ValveSpec& v, double centre) { double y, dy; CamProfile(v).eval(centre * kDeg, y, dy); return y * 1e3; };
    const auto crowd = [&](const EngineSpec& q) { return f1 ? sqr(std::max(0.0, open(q.intake, q.inPhaseMin) - 3.6)) + sqr(std::max(0.0, open(q.exhaust, q.exPhaseMin) - 3.4)) : 0.0; };
    for (const auto& f : from) for (auto& q : d) if (!std::strcmp(f.first, q.name)) q.x = f.second;
    auto eval = [&](const std::vector<double>& x, std::vector<double>& T) {
        Setup su; su.spec = s; su.settle = miata ? 0.38 : bike ? 0.80 : bmw ? 0.60 : f1 ? 0.30 : 0.65; su.measure = miata ? 0.09 : bike || bmw ? 0.15 : f1 ? 0.08 : 0.12;
        for (size_t i = 0; i < d.size(); ++i) su.option(d[i].name, x[i]);
        if (miata) { su.spec.trumpetDia = su.spec.runnerDia + 0.003; su.spec.tolerance = 0; su.cm.cyclic = 0; }
        if (f1) { su.spec.primaryDia2 = su.spec.primaryDia + s.primaryDia2 - s.primaryDia; su.spec.primaryDia3 = su.spec.primaryDia + s.primaryDia3 - s.primaryDia; su.spec.tipDia = su.spec.pipeDia; }
        const size_t na = angles.size();
        std::vector<double> all(target.size() * na);
        parallel(all.size(), threads, [&](size_t k) { Setup u = su; u.inP = angles[k % na]; const Result r = measure(u, target[k / na].rpm); all[k] = r.error.empty() ? r.m.torque : 0; });
        T.assign(target.size(), 0);
        double e = 50 * crowd(su.spec);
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
