// Cam-timing calibration: sweeps both lobe centres at wide-open throttle and reports the best-torque map.
#include <chrono>
#include <cstdio>
#include "bench.h"
using namespace bench;

int main(int argc, char** argv) {
    Setup su;
    su.settle = 0.75; su.measure = 0.2;
    std::vector<double> rpms = {2000, 3000, 4000, 5000, 6000, 7000, 8000, 9000}, in = {92, 100, 108, 116, 124}, ex = {98, 108, 118};
    int threads = 4;
    for (int i = 1; i + 1 < argc; i += 2) if (!std::strcmp(argv[i], "-car")) {
        su.spec = carNamed(argv[i + 1]);
        if (su.spec.machine == Machine::Civic) { rpms = {1500, 2500, 3500, 4500, 5300, 5800, 6800, 7700}; in = {86, 93, 100, 107, 114, 121}; ex = {su.spec.exPhaseMin}; }
    } else if (!su.option(argv[i], atof(argv[i + 1])) && !std::strcmp(argv[i], "-j")) threads = atoi(argv[i + 1]);
    const size_t N = rpms.size() * in.size() * ex.size();
    std::vector<Result> r(N);
    const auto t0 = std::chrono::steady_clock::now();
    parallel(N, threads, [&](size_t k) {
        Setup s = su;
        s.inP = in[(k / ex.size()) % in.size()]; s.exP = ex[k % ex.size()];
        r[k] = measure(s, rpms[k / (in.size() * ex.size())]);
    });
    for (size_t a = 0; a < rpms.size(); ++a) {
        size_t best = 0; double bt = -1e9;
        std::printf("%5.0f |", rpms[a]);
        for (size_t b = 0; b < in.size() * ex.size(); ++b) {
            const Result& q = r[a * in.size() * ex.size() + b];
            const double T = q.error.empty() ? q.m.torque : -1;
            if (T > bt) { bt = T; best = b; }
            std::printf("%s%4.0f", b % ex.size() == 0 && b ? " | " : " ", T);
        }
        const Result& q = r[a * in.size() * ex.size() + best];
        std::printf("  -> in %.0f ex %.0f: %.0f Nm %.0f kW VE %.3f\n", in[best / ex.size()], ex[best % ex.size()], bt, q.m.powerKW, q.m.ve);
    }
    std::printf("columns: intake centre");
    for (double v : in) std::printf(" %.0f", v);
    std::printf(", each with exhaust centre");
    for (double v : ex) std::printf(" %.0f", v);
    std::printf(". %.0f s\n", std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
}
