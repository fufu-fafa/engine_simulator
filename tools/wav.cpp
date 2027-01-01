// Renders a scripted drive to a stereo WAV: start, idle, blips, full-load sweep, overrun. No audio device needed.
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <vector>
#include "../src/core/acoustics.h"
#include "bench.h"
using namespace v10;

int main(int argc, char** argv) {
    std::string path = "engine.wav", script = "full";
    P3 pos{-4.6, 0.9, 1.6};
    double hold = 8000;
    EngineSpec spec;
    bool front = false, matched = false;
    ExhaustFit fit = ExhaustFit::Stock;
    for (int i = 1; i < argc; ++i) {
        if (!std::strcmp(argv[i], "-o") && i + 1 < argc) path = argv[++i];
        else if (!std::strcmp(argv[i], "-s") && i + 1 < argc) script = argv[++i];
        else if (!std::strcmp(argv[i], "-front")) front = true;
        else if (!std::strcmp(argv[i], "-car") && i + 1 < argc) spec = bench::carNamed(argv[++i]);
        else if (!std::strcmp(argv[i], "-race")) fit = ExhaustFit::Race;
        else if (!std::strcmp(argv[i], "-straight")) fit = ExhaustFit::Straight;
        else if (!std::strcmp(argv[i], "-matched")) matched = true;
        else if (!std::strcmp(argv[i], "-rpm") && i + 1 < argc) hold = atof(argv[++i]);
    }
    spec = spec.fitted(fit, matched);
    // All are heard from the same places: behind the outlets and to the right, or in front of the engine
    if (front) pos = {2.6, 1.2, 0.8};
    if (spec.machine == Machine::Miata) pos = front ? P3{2.6, 1.2, 0.8} : P3{-4.5, 0.9, 1.6};
    if (spec.machine == Machine::V4r) pos = front ? P3{-0.8, 1.0, 2.4} : P3{-1.2, 0.6, -2.2};
    if (spec.machine == Machine::S1000rr) pos = front ? P3{0.8, 1.0, -2.4} : P3{1.2, 0.6, 2.5};
    if (spec.machine == Machine::Ca2006) pos = front ? P3{2.4, 1.0, 0.9} : P3{-2.3, 0.9, 1.6};
    auto e = std::make_unique<Engine>(spec);
    Acoustics ac(e->spec, e->rate);
    LoudnessRider ride;
    Listener l; l.pos = pos;
    ac.setListener(l);
    std::vector<int16_t> pcm;
    double lo = 1e9, hi = -1e9, sq[Acoustics::kCount]{};
    long cnt = 0;
    auto run = [&](double sec, auto&& f) {
        const long n = long(sec * e->rate);
        for (long i = 0; i < n; ++i) {
            f(double(i) / double(n));
            e->step();
            float a, b;
            ac.process(e->src, *e, a, b);
            for (int k = 0; k < Acoustics::kCount; ++k) sq[k] += double(ac.solo[size_t(k)]) * ac.solo[size_t(k)];
            ++cnt;
            ride.process(a, b, e->rate, 1.0);
            lo = std::min(lo, ac.levelDb); hi = std::max(hi, ac.levelDb);
            pcm.push_back(int16_t(clampv(a, -1.0f, 1.0f) * 32000)); pcm.push_back(int16_t(clampv(b, -1.0f, 1.0f) * 32000));
        }
        std::printf("  t %.1f s  %5.0f rpm  %5.1f dB SPL at the listener\n", e->time, e->rpm(), ac.levelDb);
    };
    e->ctl.ignition = true;
    if (script == "hold") {        // steady speed at full load, for spectrum checks
        for (int m = 0; m < Engine::kMass; ++m) e->om[m] = hold * kRpm;
        e->ctl.mode = LoadMode::DynoHold; e->ctl.dynoRpm = hold; e->ctl.pedal = 1;
        for (long i = 0; i < long(1.0 * e->rate); ++i) e->step();
        run(1.0, [](double) {});
        static const char* n[] = {"outlet 1", "outlet 2", "outlet 3", "snorkel R", "snorkel L", "surge tank", "block", "fan R", "fan L"};
        std::printf("  source levels at 1 m:");
        for (int k = 0; k < Acoustics::kCount; ++k) std::printf(" %s %.0f dB,", n[k], 10 * std::log10(sq[k] / double(cnt) / 4e-10 + 1e-9));
        std::printf("\n");
    } else {
        e->ctl.starter = true;
        run(0.6, [&](double) { if (e->rpm() > e->spec.startedRpm - 40) e->ctl.starter = false; });
        run(2.6, [&](double) { if (e->rpm() > e->spec.startedRpm - 40) e->ctl.starter = false; });
        for (double p : {0.35, 0.6, 1.0}) { run(0.35, [&](double) { e->ctl.pedal = p; }); run(1.3, [&](double) { e->ctl.pedal = 0; }); }
        run(6.5, [&](double u) { e->ctl.mode = LoadMode::DynoHold; e->ctl.pedal = 1; e->ctl.dynoRpm = lerpv(spec.machine == Machine::Ca2006 ? 6000.0 : 1800.0, e->spec.fuelCut - 400, u); });
        run(3.2, [&](double) { e->ctl.mode = LoadMode::Neutral; e->ctl.pedal = 0; });
    }
    FILE* f = std::fopen(path.c_str(), "wb");
    if (!f) { std::printf("cannot write %s\n", path.c_str()); return 1; }
    const uint32_t data = uint32_t(pcm.size() * 2), rate = uint32_t(e->rate), riff = 36 + data, sub = 16, br = rate * 4;
    const uint16_t fmt = 1, ch = 2, ba = 4, bits = 16;
    std::fwrite("RIFF", 1, 4, f); std::fwrite(&riff, 4, 1, f); std::fwrite("WAVEfmt ", 1, 8, f); std::fwrite(&sub, 4, 1, f);
    std::fwrite(&fmt, 2, 1, f); std::fwrite(&ch, 2, 1, f); std::fwrite(&rate, 4, 1, f); std::fwrite(&br, 4, 1, f);
    std::fwrite(&ba, 2, 1, f); std::fwrite(&bits, 2, 1, f); std::fwrite("data", 1, 4, f); std::fwrite(&data, 4, 1, f);
    std::fwrite(pcm.data(), 2, pcm.size(), f);
    std::fclose(f);
    std::printf("wrote %s: %.1f s, level range %.0f..%.0f dB SPL\n", path.c_str(), double(pcm.size()) / 2 / e->rate, lo, hi);
}
