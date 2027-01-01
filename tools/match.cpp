// Finds headers and an engine map that make the most of one exhaust, and prints them as an ExhaustMatch for ecu.cpp. Headers and map
// take turns, as the best of either depends on the other. What counts is torque against the same engine and exhaust with the headers
// and the map it was sold with, at full load: seven tenths over the speeds between two upshifts at the limiter, three tenths over
// those below, and a loss anywhere costs far more than a gain brings.
#include <algorithm>
#include <chrono>
#include <cstdio>
#include "bench.h"
using namespace bench;

namespace {

// What can be laid out around the engine (see tests/test_geom.cpp), and with room to spare. No bore may be more than an eighth thinner than it
// was: a model of the flow in one dimension does not know what bends cost, and flatters thin pipes
struct Dim { const char* name; double EngineSpec::*at; double lo, hi, wideLo, wideHi; };
struct Speed { double rpm, weight; };

int threads = 7;
bool lfa, miata, ducati, bmw;
ExhaustMatch match;                       // the map under test
Setup base;

// Full-load torque at one speed. state: with its cams fixed, a motorcycle has lobes and horns to choose from: 0 mild lobes and
// horns down, 1 sharp ones, 2 horns up as well
double torque(const EngineSpec& s, double rpm, int state, double in = 0, double ex = 0) {
    Setup u = base;
    u.spec = s;
    if (bmw && state >= 0) u.spec.vtecRpm = state > 0 ? 1 : 1e9;
    if ((bmw || ducati) && state >= 0) u.spec.hornRpm = state > 1 ? 1 : 1e9;
    u.inP = in; u.exP = ex;
    const Result r = measure(u, rpm);
    return r.error.empty() ? r.m.torque : 0;
}

std::vector<int> states(double rpm) {     // those worth a try at this speed
    if (ducati) return rpm < 10000 ? std::vector<int>{1} : rpm > 15000 ? std::vector<int>{2} : std::vector<int>{1, 2};
    if (bmw) return rpm < 6500 ? std::vector<int>{0} : rpm > 12500 ? std::vector<int>{2} : std::vector<int>{0, 1, 2};
    return {-1};
}

// The best torque at every speed, whichever state gives it
std::vector<std::vector<double>> curves(const std::vector<EngineSpec>& who, const std::vector<Speed>& at) {
    struct Job { size_t who, at; int state; };
    std::vector<Job> jobs;
    for (size_t w = 0; w < who.size(); ++w) for (size_t a = 0; a < at.size(); ++a) for (int s : states(at[a].rpm)) jobs.push_back({w, a, s});
    std::vector<double> t(jobs.size());
    parallel(jobs.size(), threads, [&](size_t k) { t[k] = torque(who[jobs[k].who], at[jobs[k].at].rpm, jobs[k].state); });
    std::vector<std::vector<double>> best(who.size(), std::vector<double>(at.size(), 0.0));
    for (size_t k = 0; k < jobs.size(); ++k) { double& b = best[jobs[k].who][jobs[k].at]; b = std::max(b, t[k]); }
    return best;
}

double score(const std::vector<double>& t, const std::vector<double>& ref, const std::vector<Speed>& at) {
    double sum = 0;
    for (size_t k = 0; k < at.size(); ++k) { const double g = 100 * (t[k] / ref[k] - 1); sum += at[k].weight * (g - sqr(std::min(0.0, g + 0.7))); }
    return sum;
}

}  // namespace

int main(int argc, char** argv) {
    EngineSpec spec;
    ExhaustFit fit = ExhaustFit::Stock;
    bool wide = false, camsOnly = false, airOnly = false;
    int generations = 5, crowd = 10, rounds = 1;
    for (int i = 1; i < argc; ++i) {
        const std::string k = argv[i];
        if (k == "-car" && i + 1 < argc) spec = carNamed(argv[++i]);
        else if (k == "-race") fit = ExhaustFit::Race;
        else if (k == "-straight") fit = ExhaustFit::Straight;
        else if (k == "-wide") wide = true;                    // as if there were room for any header
        else if (k == "-cams") camsOnly = true;                // the headers are found: only the map that goes with them
        else if (k == "-air") airOnly = true;                  // all is found but the air
        else if (k == "-j" && i + 1 < argc) threads = atoi(argv[++i]);
        else if (k == "-rounds" && i + 1 < argc) rounds = atoi(argv[++i]);
        else { std::printf("unknown option %s\n", k.c_str()); return 1; }
    }
    if (spec.bare) { std::printf("it raced with one exhaust only, and its headers were made for that: nothing to match\n"); return 1; }
    const auto t0 = std::chrono::steady_clock::now();
    lfa = spec.machine == Machine::Lfa; miata = spec.machine == Machine::Miata; ducati = spec.machine == Machine::V4r; bmw = spec.machine == Machine::S1000rr;
    const EcuMap& map = *spec.map;
    spec.exhaustFit = fit;
    base.settle = 0.75; base.measure = lfa ? 0.16 : miata ? 0.20 : 0.35;
    if (lfa || miata) { spec.tolerance = 0; base.cm.cyclic = 0; }      // knock is no concern of these two; it is of the others, and their strongest cycles set it off
    match = {spec.primaryLen, spec.primaryDia, spec.primaryDia2, spec.secondaryLen, spec.secondaryDia, spec.vtecRpm, spec.hornRpm, {}};
    std::fill(match.air, match.air + 9, 1.0);
    constexpr int kN = 17;
    CamTable& cams = match.cams;
    if (lfa || miata) for (int k = 0; k < kN; ++k) {      // every 500 rpm; the Miata's lobes change over at 4,500, and its cam jumps there
        cams.rpm[k] = 1000 + 500 * (miata && k > 7 ? k - 1 : k) + (miata && k == 7 ? -50 : miata && k == 8 ? 50 : 0);
        cams.in[k] = interp(map.camRpm, map.inCam, cams.rpm[k]); cams.ex[k] = interp(map.camRpm, map.exCam, cams.rpm[k]);
    }

    using E = EngineSpec;
    std::vector<Dim> dims;
    std::vector<Speed> at;
    if (lfa) { dims = {{"Lp", &E::primaryLen, 0.600, 0.785, 0.40, 1.10}, {"Dp", &E::primaryDia, 0.0420, 0.0500, 0.038, 0.056}}; at = {{3500, 0.09}, {4500, 0.07}, {5500, 0.07}, {6400, 0.07}, {7200, 0.17}, {7900, 0.18}, {8600, 0.18}, {9300, 0.17}}; }
    if (miata) { dims = {{"Lp", &E::primaryLen, 0.430, 0.520, 0.30, 0.95}, {"Dp", &E::primaryDia, 0.0395, 0.0490, 0.036, 0.054}, {"Ls", &E::secondaryLen, 0.290, 0.480, 0.15, 0.90}, {"Ds", &E::secondaryDia, 0.0480, 0.0620, 0.044, 0.066}};
                 at = {{3200, 0.08}, {4200, 0.11}, {5200, 0.11}, {6000, 0.17}, {6700, 0.18}, {7400, 0.18}, {8000, 0.17}}; }
    if (ducati) { dims = {{"Lp", &E::primaryLen, 0.380, 0.476, 0.25, 0.75}, {"Dp", &E::primaryDia, 0.0320, 0.0375, 0.030, 0.046}, {"Ls", &E::secondaryLen, 0.420, 0.510, 0.15, 0.80}, {"Ds", &E::secondaryDia, 0.0490, 0.0590, 0.042, 0.064}};
                  at = {{7500, 0.07}, {9000, 0.08}, {10500, 0.08}, {12000, 0.07}, {13200, 0.17}, {14200, 0.18}, {15200, 0.18}, {16200, 0.17}}; }
    if (bmw) { dims = {{"Lp", &E::primaryLen, 0.425, 0.470, 0.25, 0.75}, {"Dp", &E::primaryDia, 0.0300, 0.0365, 0.028, 0.044}, {"Ls", &E::secondaryLen, 0.290, 0.345, 0.15, 0.80}, {"Ds", &E::secondaryDia, 0.0480, 0.0590, 0.042, 0.064}};
               at = {{5500, 0.07}, {7500, 0.08}, {9200, 0.08}, {10700, 0.07}, {11900, 0.17}, {12800, 0.18}, {13700, 0.18}, {14400, 0.17}}; }
    const std::vector<double> ref = curves({spec}, at)[0];
    EngineSpec now = spec;
    now.match = &match;
    if (camsOnly) { const ExhaustMatch& had = matchOf(spec.machine, fit); now.primaryLen = had.primaryLen; now.primaryDia = had.primaryDia; now.primaryDia2 = had.primaryDia2; now.secondaryLen = had.secondaryLen; now.secondaryDia = had.secondaryDia; }

    if (airOnly) { match = matchOf(spec.machine, fit); now = spec.fitted(fit, true); now.match = &match; }

    Rng rng;
    for (int round = 0; round <= rounds && !airOnly; ++round) {       // the last one is for the map alone
        if (lfa || miata) {              // --- Cam timing: torque every 250 rpm, or 400 where waves are long against them, over a grid of lobe centres, then the table that makes the most of all of it
            std::vector<double> in, ex, at250;
            for (double a = lfa ? spec.inPhaseMin : 80; a < spec.inPhaseMax; a += lfa ? 10 : 6) in.push_back(a);
            for (double a = spec.exPhaseMin; a < spec.exPhaseMax || ex.empty(); a += 12) ex.push_back(a);
            for (double n = 1250; n <= spec.limit() - 200; n += n < 5500 ? 250 : 400) if (!miata || std::fabs(n - spec.vtecRpm) > 40) at250.push_back(n); else { at250.push_back(n - 60); at250.push_back(n + 60); }
            const size_t ni = in.size(), ne = ex.size(), nr = at250.size();
            std::vector<double> T(nr * ni * ne);
            parallel(T.size(), threads, [&](size_t k) { T[k] = torque(now, at250[k / (ni * ne)], -1, in[k / ne % ni], ex[k % ne]); });
            const auto between = [](const std::vector<double>& v, double x, size_t& a) { a = 0; if (v.size() < 2) return 0.0; x = clampv(x, v.front(), v.back()); while (a + 2 < v.size() && x > v[a + 1]) ++a; return (x - v[a]) / (v[a + 1] - v[a]); };
            const auto read = [&](size_t n, double i, double e) {
                size_t a, b; const double u = between(in, i, a), w = between(ex, e, b);
                const double* q = &T[n * ni * ne]; const size_t b1 = std::min(b + 1, ne - 1);
                return lerpv(lerpv(q[a * ne + b], q[a * ne + b1], w), lerpv(q[(a + 1) * ne + b], q[(a + 1) * ne + b1], w), u);
            };
            std::vector<double> most(nr, 0.0);
            for (size_t n = 0; n < nr; ++n) for (size_t k = 0; k < ni * ne; ++k) most[n] = std::max(most[n], T[n * ni * ne + k]);
            // What a table falls short of the best at each speed counts by its square, so a hole anywhere is worse than a little less everywhere; and
            // the cams should not have to run to and fro
            const auto shortfall = [&](int k) {
                double sum = 0;
                for (size_t n = 0; n < nr; ++n) if (at250[n] >= cams.rpm[std::max(0, k - 1)] && at250[n] <= cams.rpm[std::min(kN - 1, k + 1)]) { const double l = 100 * (1 - read(n, interp(cams.rpm, cams.in, at250[n]), interp(cams.rpm, cams.ex, at250[n])) / most[n]); sum += l + 0.5 * l * l; }
                for (int q : {k - 1, k + 1}) if (q >= 0 && q < kN) sum += 0.0025 * (sqr(cams.in[k] - cams.in[q]) + sqr(cams.ex[k] - cams.ex[q]));
                return sum;
            };
            for (int pass = 0; pass < 40; ++pass) {
                bool moved = false;
                for (int k = 1; k < kN; ++k) for (double step : {12.0, 4.0, 1.0}) for (int way = 0; way < 4; ++way) {
                    double& c = way < 2 ? cams.in[k] : cams.ex[k]; const double old = c, was = shortfall(k);
                    c = way < 2 ? clampv(c + (way ? step : -step), spec.inPhaseMin, spec.inPhaseMax) : clampv(c + (way > 2 ? step : -step), spec.exPhaseMin, spec.exPhaseMax);
                    if (shortfall(k) < was - 1e-6) moved = true; else c = old;
                }
                if (!moved) break;
            }
        }
        if (camsOnly || round == rounds) break;
        // --- Headers: a crowd around the best so far, drawn in from one generation to the next towards its three best
        std::vector<double> mean, width;
        for (const Dim& d : dims) { const double lo = wide ? d.wideLo : d.lo, hi = wide ? d.wideHi : d.hi; mean.push_back(clampv(now.*d.at, lo, hi)); width.push_back((round ? 0.12 : 0.30) * (hi - lo)); }
        double top = score(curves({now}, at)[0], ref, at);
        for (int g = 0; g < generations; ++g) {
            std::vector<EngineSpec> who(size_t(crowd), now);
            for (EngineSpec& s : who) { for (size_t d = 0; d < dims.size(); ++d) s.*dims[d].at = clampv(mean[d] + width[d] * rng.gauss(), wide ? dims[d].wideLo : dims[d].lo, wide ? dims[d].wideHi : dims[d].hi); if (miata) s.primaryDia2 = s.primaryDia + spec.primaryDia2 - spec.primaryDia; }
            const auto t = curves(who, at);
            std::vector<std::pair<double, size_t>> rank;
            for (size_t k = 0; k < who.size(); ++k) rank.push_back({-score(t[k], ref, at), k});
            std::sort(rank.begin(), rank.end());
            if (-rank[0].first > top) { top = -rank[0].first; now = who[rank[0].second]; }
            for (size_t d = 0; d < dims.size(); ++d) { double m = 0; for (int k = 0; k < 3; ++k) m += who[rank[size_t(k)].second].*dims[d].at / 3; mean[d] = 0.5 * (m + now.*dims[d].at); width[d] *= 0.72; }
        }
        std::fprintf(stderr, "round %d: score %+.2f after %.0f s\n", round + 1, top, std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    }
    match.primaryLen = now.primaryLen; match.primaryDia = now.primaryDia; match.primaryDia2 = now.primaryDia2; match.secondaryLen = now.secondaryLen; match.secondaryDia = now.secondaryDia;

    if ((bmw || ducati) && !airOnly) {     // --- When lobes and horns change over: wherever the next state starts to pull harder, for good
        const double lo = bmw ? 6500 : 10000, hi = bmw ? 12500 : 15400, step = bmw ? 250 : 200;
        const size_t n = size_t((hi - lo) / step) + 1;
        std::vector<double> t(n * 3);
        parallel(t.size(), threads, [&](size_t k) { t[k] = bmw || k % 3 ? torque(now, lo + step * double(k / 3), int(k % 3)) : 0; });
        double most = 0; size_t cam = 0, horn = 0;
        for (size_t c = 0; c <= n; ++c) for (size_t h = c; h <= n; ++h) {
            if (ducati && c) break;
            double sum = 0;
            for (size_t k = 0; k < n; ++k) sum += t[k * 3 + (k >= h ? 2 : k >= c ? 1 : 0)];
            if (sum > most) { most = sum; cam = c; horn = h; }
        }
        if (bmw) match.vtecRpm = lo + step * (double(cam) - 0.5);
        match.hornRpm = lo + step * (double(horn) - 0.5);
        now.vtecRpm = match.vtecRpm; now.hornRpm = match.hornRpm;
    }

    // --- Air at full load, for the fuel: read at some thirty speeds, as nine alone may catch narrow peaks, and laid through the table's nine
    // points so that it is closest to all of them. And the outcome, with the map at work
    constexpr size_t kReads = 32;
    std::vector<double> air(kReads), rpmOf(kReads);
    const double full = Controls().pAmb / (kRAir * Controls().Tamb) * spec.sweptVol();
    parallel(kReads, threads, [&](size_t k) {
        const double rpm = rpmOf[k] = lerpv(map.airRpm[2], spec.limit() - 100, double(k) / double(kReads - 1));
        auto e = std::make_unique<Engine>(now);
        e->comb = base.cm; e->ctl.ignition = true; e->ctl.mode = LoadMode::DynoHold; e->ctl.pedal = 1; e->ctl.dynoRpm = rpm; e->ctl.thermalRate = 25; if (rpm > spec.fuelCut - 500) e->ctl.limiter = 2 * rpm;
        for (double& o : e->om) o = rpm * kRpm;
        e->run(std::max(0.9, 900 / rpm));
        for (int turn = 0; turn < 12; ++turn) { e->run(120.0 / rpm); for (const auto& c : e->cylinders()) air[k] += c.last.air / full / spec.cylinders / 12; }
        air[k] /= Ecu::airMap(map, map.byPressure ? e->ecu.manifold : 1.0, rpm);
    });
    std::fill(match.air, match.air + 9, 1.0);
    for (int pass = 0; pass < 200; ++pass) for (int n = 2; n < 9; ++n) {         // least squares, one point after the other
        double up = 0, down = 1e-9;
        for (size_t k = 0; k < kReads; ++k) {
            double one[9]{}; one[n] = 1;
            const double w = interp(map.airRpm, one, rpmOf[k]);
            up += w * (air[k] - interp(map.airRpm, match.air, rpmOf[k]) + w * match.air[n]); down += w * w;
        }
        match.air[n] = clampv(up / down, 0.8, 1.25);
    }
    std::vector<double> last(at.size());
    parallel(last.size(), threads, [&](size_t k) { last[k] = torque(now, at[k].rpm, -1); });
    std::printf("// %s, %s exhaust, %.0f s:", spec.name, fit == ExhaustFit::Stock ? "stock" : fit == ExhaustFit::Race ? "racing" : "straight", std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    for (size_t k = 0; k < at.size(); ++k) std::printf(" %.0f rpm %.1f -> %.1f (%+.1f %%)%s", at[k].rpm, ref[k], last[k], 100 * (last[k] / ref[k] - 1), k + 1 < at.size() ? "," : "\n");
    const auto row = [](const double* v, int n, const char* f) { std::printf("{"); for (int k = 0; k < n; ++k) { std::printf(f, v[k]); if (k + 1 < n) std::printf(", "); } std::printf("}"); };
    std::printf("    {%.4f, %.5f, %.5f, %.4f, %.5f, %.0f, %.0f, ", match.primaryLen, match.primaryDia, match.primaryDia2, match.secondaryLen, match.secondaryDia, match.vtecRpm, match.hornRpm);
    row(match.air, 9, "%.3f");
    if (match.turnsCams()) { std::printf(",\n     {"); row(cams.rpm, kN, "%.0f"); std::printf(",\n      "); row(cams.in, kN, "%.0f"); std::printf(",\n      "); row(cams.ex, kN, "%.0f"); std::printf("}"); }
    std::printf("},\n");
}
