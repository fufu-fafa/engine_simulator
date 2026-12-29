// Headless dynamometer: holds the engine at a list of speeds and prints steady-state results.
// Every speed is an independent engine, so points run in parallel.
#include <chrono>
#include <cstdio>
#include "bench.h"
using namespace bench;

int main(int argc, char** argv) {
    Setup su;
    double lo = 1000, hi = 0, st = 1000;
    int threads = 4;
    for (int i = 1; i < argc; ++i) {
        const std::string k = argv[i];
        if (k == "-r" && i + 3 < argc) { lo = atof(argv[i + 1]); hi = atof(argv[i + 2]); st = atof(argv[i + 3]); i += 3; }
        else if (k == "-j" && i + 1 < argc) threads = atoi(argv[++i]);
        else if (k == "-car" && i + 1 < argc) su.spec = carNamed(argv[++i]);          // before any other option that changes a dimension
        else if (i + 1 < argc && su.option(k, atof(argv[i + 1]))) ++i;
        else { std::printf("unknown option %s\n", k.c_str()); return 1; }
    }
    if (hi <= 0) hi = 1000 * std::floor(su.spec.fuelCut / 1000);
    std::vector<double> rpms;
    for (double r = lo; r <= hi + 1; r += st) rpms.push_back(r);
    std::vector<Result> res(rpms.size());
    const auto t0 = std::chrono::steady_clock::now();
    parallel(rpms.size(), threads, [&](size_t k) { res[k] = measure(su, rpms[k]); });
    std::printf("  rpm  torque  power    VE   IMEP  PMEP  FMEP  lambda  BSFC  EGT  Pmax  CA10  CA50  CA90 spark  Mu  resid  heat%%  exh%%\n");
    for (size_t k = 0; k < rpms.size(); ++k) {
        const Result& r = res[k];
        if (!r.error.empty()) { std::printf("%5.0f  UNPHYSICAL: %s\n", rpms[k], r.error.c_str()); continue; }
        const Metrics& m = r.m;
        std::printf("%5.0f %7.1f %6.1f %6.3f %6.2f %5.2f %5.2f  %5.3f %6.1f %5.0f %5.1f %5.1f %5.1f %5.1f %5.1f %3d %6.3f  %5.1f %5.1f\n", m.rpm, m.torque, m.powerKW, m.ve, m.imep * 1e-5, m.pmep * 1e-5, m.fmep * 1e-5,
                    m.lambda, m.bsfc, m.egt, m.pMax * 1e-5, r.ca10, r.ca50, r.ca90, r.spark, r.knock, r.resid, 100 * m.qCool / m.qFuel, 100 * m.qExhaust / m.qFuel);
    }
    std::printf("%.1f s wall\n", std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
}
