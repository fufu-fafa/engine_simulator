// Does it sound like the car? Engine orders are measured in step with the crank and compared with what a real LFA
// does in twelve full pulls of a road recording (see README): one note, the firing rate, with its harmonics and
// little in between. And nothing may ring that the engine does not drive.
// There is no recording of the Miata to go by. It has to do what any four-cylinder with even firing does. Nor is there one
// of the Panigale: what has to show in its sound is the pattern that its uneven firing order prescribes. The S 1000 RR fires
// evenly like the Miata, and how loud it is has been measured.
// Of the CA2006 there are recordings, but none that says where the microphone stood: it too has to do what its firing order prescribes.
// Give it lfa, miata, v4r, s1000rr or ca2006 to test only one of them.
#include <chrono>
#include <complex>
#include <cstdio>
#include "../src/core/acoustics.h"
#include "../tools/bench.h"
using namespace bench;

namespace {

constexpr int kOrders = 60;      // half-orders 0.5 ... 30
constexpr double kPi2 = 2 * kPi;

double aWeight(double f) {
    const double q = f * f;
    return 1.2589 * (12194.0 * 12194.0 * q * q) / ((q + 424.36) * std::sqrt((q + 11599.3) * (q + 544496.4)) * (q + 148693636.0));
}

Listener standAt(P3 at, double yaw, double pitch, double dist) {     // the app's cameras
    const P3 d{std::cos(pitch) * std::cos(yaw), std::sin(pitch), std::cos(pitch) * std::sin(yaw)};
    Listener l;
    l.pos = {at.x + d.x * dist, at.y + d.y * dist, at.z + d.z * dist};
    const double n = std::hypot(d.x, d.z);
    l.right = {d.z / n, 0, -d.x / n};
    return l;
}

// Where the listener stands: behind the car, and beside the engine
struct Spot { P3 at; double yaw, pitch, dist; };
const Spot kLfaRear{{-2.75, 0, 0}, 2.75, 0.28, 2.0}, kLfaSide{{0.10, 0.17, 0}, 0.80, 0.26, 2.25}, kMiataRear{{-2.96, 0.0, 0.34}, 2.87, 0.28, 2.0}, kMiataSide{{0.09, 0.06, -0.09}, -0.90, 0.36, 2.2}, kV4rRear{{0, -0.20, -0.55}, -1.30, 0.28, 2.0}, kV4rSide{{-0.02, 0.10, 0.01}, 2.50, 0.26, 2.1}, kBmwRear{{0.10, -0.15, 0.70}, 1.15, 0.28, 2.0}, kBmwSide{{0.02, 0.10, 0}, -0.66, 0.26, 2.1},
           kF1Rear{{-0.16, 0.12, 0.12}, 1.95, 0.20, 1.45}, kF1Side{{-0.02, 0.15, 0}, 0.82, 0.26, 1.9};
Listener standAt(const Spot& s) { return standAt(s.at, s.yaw, s.pitch, s.dist); }
const Spot& rear(const EngineSpec& s) { return s.machine == Machine::Miata ? kMiataRear : s.machine == Machine::V4r ? kV4rRear : s.machine == Machine::S1000rr ? kBmwRear : s.machine == Machine::Ca2006 ? kF1Rear : kLfaRear; }
const Spot& side(const EngineSpec& s) { return s.machine == Machine::Miata ? kMiataSide : s.machine == Machine::V4r ? kV4rSide : s.machine == Machine::S1000rr ? kBmwSide : s.machine == Machine::Ca2006 ? kF1Side : kLfaSide; }

constexpr ExhaustFit kStock = ExhaustFit::Stock, kRace = ExhaustFit::Race, kStraight = ExhaustFit::Straight, kFits[3] = {kStock, kRace, kStraight};

std::unique_ptr<Engine> hold(EngineSpec s, double rpm, double pedal, double rate, ExhaustFit fit = kStock) {
    s.exhaustFit = fit;
    auto e = std::make_unique<Engine>(s, rate);
    e->ctl.ignition = true; e->ctl.mode = LoadMode::DynoHold; e->ctl.dynoRpm = rpm; e->ctl.pedal = pedal;
    for (double& o : e->om) o = rpm * kRpm;
    return e;
}

const char* const kFitName[3] = {"silenced", "racing exhaust", "straight pipe"};

using Profile = std::array<double, kOrders + 1>;

// A-weighted energy of every half-order at two listening positions, full load, less the noise between the orders
std::array<Profile, 2> orders(const EngineSpec& car, double rpm) {
    auto e = hold(car, rpm, 1, 48000);
    e->ctl.thermalRate = 25;
    e->ecu.exhaustFlap = e->ecu.intakeFlap = 1;
    Acoustics ear[2] = {{e->spec, e->rate}, {e->spec, e->rate}};
    ear[0].setListener(standAt(rear(car)));
    ear[1].setListener(standAt(side(car)));
    const long n0 = long(0.32 * e->rate), n = long(0.26 * e->rate);
    constexpr int M = 2 * kOrders + 2;
    std::vector<std::complex<double>> X(2 * M);
    for (long k = 0; k < n0 + n; ++k) {
        e->step();
        float l[2], r;
        for (int g = 0; g < 2; ++g) ear[g].process(e->src, *e, l[g], r);
        if (k < n0) continue;
        const double w = 0.5 - 0.5 * std::cos(kPi2 * double(k - n0) / double(n));
        const std::complex<double> z = std::polar(1.0, -e->theta / 4);
        std::complex<double> c = z;
        for (int m = 1; m < M; ++m, c *= z) for (int g = 0; g < 2; ++g) X[size_t(g * M + m)] += w * double(l[g]) * c;
    }
    std::array<Profile, 2> out{};
    for (int g = 0; g < 2; ++g)
        for (int k = 1; k <= kOrders; ++k) {
            const auto P = [&](int m) { return std::norm(X[size_t(g * M + m)]); };
            const double f = 0.5 * k * rpm / 60;
            if (f > 160 && f < 7000) out[size_t(g)][size_t(k)] = std::max(0.0, P(2 * k) - 0.5 * (P(2 * k - 1) + P(2 * k + 1))) * sqr(aWeight(f));
        }
    return out;
}

// Loudest tone that is no multiple of the engine's half-order, dB relative to the whole sound of the tailpipes or inlets;
// of both together in the others: the Miata's one throttle all but silences the intake when it is nearly shut
double strayTone(const EngineSpec& car, double rpm, double pedal, double rate, double& at, ExhaustFit fit = kStock) {
    auto e = hold(car, rpm, pedal, rate, fit);
    e->comb.cyclic = 0;
    e->run(0.7);
    const int N = int(rate * 0.35);
    std::vector<float> v[2];
    for (int s = 0; s < N; ++s) { e->step(); v[0].push_back(e->src.tipQ[0] + e->src.tipQ[1] + e->src.tipQ[2]); v[1].push_back(e->src.snorkQ[0] + e->src.snorkQ[1]); }
    double worst = -99;
    if (car.machine != Machine::Lfa) { for (size_t s = 0; s < v[0].size(); ++s) v[0][s] += v[1][s]; v[1] = v[0]; }
    for (const auto& x : v) {
        double mean = 0, sum = 0, best = 0, bf = 0;
        for (float q : x) mean += q / N;
        for (double f = 150; f < 3000; f += 3) {
            const std::complex<double> z = std::polar(1.0, -kPi2 * f * 2 / rate);
            std::complex<double> c = 1, a = 0;
            for (int s = 0; s < N; s += 2, c *= z) a += (0.5 - 0.5 * std::cos(kPi2 * s / N)) * (x[size_t(s)] - mean) * c;
            const double p = std::norm(a) * sqr(f * aWeight(f)), half = rpm / 120;
            sum += p;
            if (std::fabs(f / half - std::round(f / half)) * half > 7.0 && p > best) { best = p; bf = f; }
        }
        const double d = 10 * std::log10(best / sum * 1.7);
        if (d > worst) { worst = d; at = bf; }
    }
    return worst;
}

// Full-load pull heard from behind the tailpipes: highest level, and how much of what reaches the speakers is clipped
struct Pull { double db = 0, clipped = 0; };
Pull pull(const EngineSpec& car, ExhaustFit fit) {
    const bool f1 = car.machine == Machine::Ca2006;
    const double from = f1 ? 8000 : car.motorcycle() ? 5000 : 3000, to = f1 ? car.sweepTop() : car.motorcycle() ? car.fuelCut : std::min(car.redline, 9000.0);
    auto e = hold(car, from, 1, 48000, fit);
    Acoustics ac(e->spec, e->rate);
    ac.setListener(standAt(rear(car)));
    LoudnessRider ride;
    Pull p;
    const long n = long(3 * e->rate), n0 = n / 10;
    for (long k = 0; k < n; ++k) {
        e->ctl.dynoRpm = from + (to - from) * double(k) / double(n);
        e->step();
        float l, r;
        ac.process(e->src, *e, l, r);
        ride.process(l, r, e->rate, 0.7);
        if (k < n0) continue;
        p.db = std::max(p.db, ac.levelDb);
        p.clipped += 100.0 * (std::max(std::fabs(l), std::fabs(r)) > 0.9f) / double(n - n0);
    }
    return p;
}

// Straight pipes ring as the revs fall past their resonances. How far does what is heard swell up again, coasting down in
// second gear from 8,000 to 5,500 rpm after a pull that left the pipes hot, dB
double swell() {
    auto e = hold(EngineSpec{}, 8700, 1, 48000, kStraight);
    const EngineSpec& s = e->spec;
    Acoustics ac(s, e->rate);
    ac.setListener(standAt(kLfaSide));
    LoudnessRider ride;
    const auto step = [&] { float l, r; e->step(); ac.process(e->src, *e, l, r); ride.process(l, r, e->rate, 0.7); return 0.5 * (double(l) * l + double(r) * r); };
    e->ctl.thermalRate = 25;
    for (int k = 0; k < 38400; ++k) step();
    e->ctl.thermalRate = 1;
    e->ctl.mode = LoadMode::Road; e->ctl.autoShift = false; e->ctl.pedal = 0;
    e->car.gear = e->car.target = 2; e->car.clutch = 1;
    e->car.wheel = e->rpm() * kRpm / e->car.ratio(s); e->car.v = e->car.wheel * s.tyreRadius;
    double low = 1e9, most = 0;
    while (e->rpm() > 5500 && e->time < 12) {
        double p = 0; const int n = 9600;
        for (int k = 0; k < n; ++k) p += step() / n;
        const double db = 10 * std::log10(p);
        if (e->rpm() < 8000) { low = std::min(low, db); most = std::max(most, db - low); }
    }
    return most;
}

// What the leveler makes of a sound that gets 20 dB louder, and how much a steady sound creeps up after a loud one
struct Leveling { double step = 0, creep = 0; };
Leveling leveling(bool on) {
    LoudnessRider ride;
    ride.level = on;
    const auto play = [&](double db, double seconds) {      // level at the end, dBFS
        const double a = 20e-6 * std::pow(10, db / 20) * std::sqrt(2.0);
        double p = 0;
        const long n = long(seconds * 48000);
        for (long k = 0; k < n; ++k) { float l = float(a * std::sin(kPi2 * 480 * double(k) / 48000)), r = l; ride.process(l, r, 48000, 0.7); if (k >= n - 4800) p += double(l) * l / 4800; }
        return 10 * std::log10(p);
    };
    Leveling v;
    const double soft = play(72, 4), loud = play(92, 2);
    v.step = loud - soft;
    play(72, 0.7);
    const double early = play(72, 0.1);
    v.creep = play(72, 4) - early;
    return v;
}

// What is still to be heard a metre from the outlets of an engine nobody has started, dB. Its crank was turned by hand before, this many degrees
double atRest(const EngineSpec& car, double deg, double rate) {
    auto e = std::make_unique<Engine>(car, rate);
    Acoustics ac(e->spec, e->rate);
    float l, r;
    const double to = e->theta + deg * kDeg;
    while (e->theta < to) { for (double& o : e->om) o = 40; e->step(); ac.process(e->src, *e, l, r); }
    for (double& o : e->om) o = 0;
    double sq = 0;
    const long n = long(0.25 * rate);
    for (long k = -long(2 * rate); k < n; ++k) {
        e->step();
        ac.process(e->src, *e, l, r);
        if (k >= 0) for (int i = Acoustics::kTip0; i <= Acoustics::kTip2; ++i) sq += sqr(double(ac.solo[size_t(i)]));
    }
    return 10 * std::log10(sq / double(n) / 4e-10 + 1e-9);
}

// The key is turned after twenty silent seconds with the camera beside the engine, and the engine left to idle
struct Start { double thump = 0, treble = 0; };      // first instant of the starter against the rest of the cranking, dB; share of the idle above 1 kHz, %
Start start(const EngineSpec& car) {
    auto e = std::make_unique<Engine>(car);
    Acoustics ac(e->spec, e->rate);
    ac.setListener(standAt(side(car)));
    LoudnessRider ride;
    for (long k = 0; k < long(20 * e->rate); ++k) {       // what is left in the pipes of an engine at rest: 21 dB near 1 kHz
        float l = float(3.2e-4 * std::sin(kPi2 * 1000 * double(k) / e->rate)), r = l;
        ride.process(l, r, e->rate, 1);
    }
    e->ctl.ignition = e->ctl.starter = true;
    const long first = long(0.05 * e->rate), fires = long(0.3 * e->rate), from = long(4 * e->rate);
    constexpr int N = 4096, kParts = 12;
    std::vector<double> x;
    double hit = 0, crank = 0;
    for (long k = 0; k < from + N * kParts; ++k) {
        if (e->rpm() > e->spec.startedRpm) e->ctl.starter = false;
        e->step();
        float l, r;
        ac.process(e->src, *e, l, r);
        ride.process(l, r, e->rate, 1);
        const double loud = std::max(std::fabs(l), std::fabs(r));
        if (k < first) hit = std::max(hit, loud);
        else if (k < fires) crank = std::max(crank, loud);
        if (k >= from) x.push_back(0.5 * (l + r));
    }
    double low = 0, high = 0;
    for (int b = 2; b < 1024; ++b) {      // up to 12 kHz
        const double f = b * e->rate / N;
        const std::complex<double> z = std::polar(1.0, -kPi2 * b / N);
        for (int p = 0; p < kParts; ++p) {
            std::complex<double> c = 1, a = 0;
            for (int s = 0; s < N; ++s, c *= z) a += (0.5 - 0.5 * std::cos(kPi2 * s / N)) * x[size_t(p * N + s)] * c;
            (f > 1000 ? high : low) += std::norm(a) * sqr(aWeight(f));
        }
    }
    return {20 * std::log10(hit / crank), 100 * high / (low + high)};
}

// The Miata by itself: one note with its harmonics, no whistle, a straight pipe that is louder, a clean start
int miataTests() {
    const EngineSpec car = miataK24();
    const double rpm[4] = {3000, 4500, 6500, 7600};
    struct Quiet { double rpm, pedal, rate; ExhaustFit fit; bool matched = false; double db = 0, at = 0; };
    std::vector<Quiet> quiet;
    for (double rate : {48000.0, 32000.0}) for (ExhaustFit fit : kFits) for (double r : {2000.0, 3000.0, 4500.0, 7000.0}) quiet.push_back({r, 1.0, rate, fit});
    for (ExhaustFit fit : kFits) for (double r : {3000.0, 7000.0}) quiet.push_back({r, 1.0, 48000, fit, true});
    for (double rate : {48000.0, 32000.0}) for (double r : {2000.0, 3500.0}) quiet.push_back({r, 0.3, rate, kStock});
    std::array<std::array<Profile, 2>, 4> P;
    Start st;
    Pull loud[3];
    parallel(8 + quiet.size(), 4, [&](size_t k) {
        if (k < 3) loud[k] = pull(car, kFits[k]);
        else if (k == 3) st = start(car);
        else if (k < 8) P[k - 4] = orders(car, rpm[k - 4]);
        else { Quiet& q = quiet[k - 8]; q.db = strayTone(q.matched ? car.fitted(q.fit, true) : car, q.rpm, q.pedal, q.rate, q.at, q.fit); }
    });
    int fails = 0;
    const auto say = [&](bool ok, const char* f, auto... a) { fails += !ok; std::printf(ok ? "  PASS " : "  FAIL "); std::printf(f, a...); std::printf("\n"); };
    const char* where[2] = {"Miata, behind the tailpipe", "Miata, beside the engine"};
    for (int g = 0; g < 2; ++g) {
        std::printf("%s\n", where[g]);
        for (int r = 0; r < 4; ++r) {
            const Profile& q = P[size_t(r)][size_t(g)];
            double all = 0, pure = 0, between = 0; int who = 0;
            for (double x : q) all += x;
            for (int k = 1; k <= kOrders; ++k) if (k % car.cylinders == 0) pure += q[size_t(k)]; else if (q[size_t(k)] > between) { between = q[size_t(k)]; who = k; }
            say(pure > 0.45 * all, "%.0f rpm: %.0f %% in the firing note and its harmonics; loudest in between %.0f dB (order %.1f)", rpm[r], 100 * pure / all, 10 * std::log10(between / all + 1e-9), 0.5 * who);
        }
    }
    for (ExhaustFit fit : kFits) {
        const Quiet* w = nullptr;
        for (const Quiet& q : quiet) if (q.fit == fit && (!w || q.db > w->db)) w = &q;
        say(w->db < -18, "%s: loudest tone the engine does not drive is %.0f dB below the sound (%.0f Hz at %.0f rpm, %.0f kHz solver)", kFitName[int(fit)], -w->db, w->at, w->rpm, w->rate / 1000);
    }
    const double more = loud[2].db - loud[0].db;
    say(loud[0].db > 100 && loud[0].db < 122, "a race car: up to %.0f dB behind the tailpipe in a full pull", loud[0].db);
    say(more > 4 && more < 25, "straight-piped up to %.0f dB, %.0f dB louder", loud[2].db, more);
    say(loud[1].db > loud[0].db + 1 && loud[1].db < loud[2].db - 1, "the racing exhaust in between: %.0f dB", loud[1].db);
    say(loud[0].clipped < 0.5 && loud[1].clipped < 1.0 && loud[2].clipped < 1.0, "the leveler copes: %.2f %% of a full pull is clipped, with the racing exhaust %.2f %%, straight-piped %.2f %%", loud[0].clipped, loud[1].clipped, loud[2].clipped);
    say(st.thump < 9, "no thump: the starter, free until the first compression, sets in %.0f dB %s the rest of the cranking", std::fabs(st.thump), st.thump > 0 ? "above" : "below");
    say(st.treble < 50, "an engine, not a hiss: %.0f %% of the idle is above 1 kHz", st.treble);
    return fails;
}

// Strength of the first half-orders: in the pressure where all four cylinders' exhaust comes together, and in the flow out
// of the tailpipes, there as the sound follows it, by its rate of change
struct Orders { std::array<double, 9> junction{}, tail{}; };
Orders exhaustOrders(const EngineSpec& car, double rpm) {
    auto e = hold(car, rpm, 1, 48000);
    e->ctl.thermalRate = 25; e->comb.cyclic = 0;
    e->run(0.6);
    std::array<std::complex<double>, 9> X{}, Y{};
    const int meet = e->net.pipes[size_t(e->iExh[0])].o;
    const double from = e->theta;
    while (e->theta < from + 40 * 4 * kPi) {              // forty whole cycles
        e->step();
        const double q = e->src.tipQ[0] + e->src.tipQ[1] + e->src.tipQ[2];
        for (int k = 1; k < 9; ++k) { const auto z = std::polar(1.0, -0.5 * k * e->theta); X[size_t(k)] += q * z; Y[size_t(k)] += double(e->net.p[meet]) * z; }
    }
    Orders a;
    for (int k = 1; k < 9; ++k) { a.tail[size_t(k)] = std::abs(X[size_t(k)]) * k; a.junction[size_t(k)] = std::abs(Y[size_t(k)]); }
    return a;
}

// The noise test at the gate of a race track: half a metre from the outlet, 45 degrees to the side, no load, about half the revs. dB(A)
double staticTest(const EngineSpec& car, double rpm) {
    auto e = std::make_unique<Engine>(car);
    Acoustics ac(car, e->rate);
    ac.room = 0;
    const Layout L(car);
    const P3 mouth = L.outlet(0, car.exhaustFit);
    const double back = L.out.z < 0 ? -0.354 : 0.354;                 // behind it and out to the right
    Listener l; l.pos = {mouth.x + back, mouth.y, mouth.z + back};
    ac.setListener(l);
    e->ctl.ignition = true;
    for (double& o : e->om) o = rpm * kRpm;
    constexpr int N = 16384, n = 48000 * 3;
    std::vector<double> x;
    double pedal = 0.1;
    for (int k = 0; k < n; ++k) {
        pedal = clampv(pedal + (rpm - e->rpm()) * 1e-7, 0.0, 0.6);
        e->ctl.pedal = clampv(pedal + (rpm - e->rpm()) * 5e-5, 0.0, 1.0);
        e->step();
        float a, b;
        ac.process(e->src, *e, a, b);
        if (k >= n - N) x.push_back(a);
    }
    double sum = 0;
    for (int j = 7; j * e->rate / N < 9000; ++j) {
        const std::complex<double> z = std::polar(1.0, -kPi2 * j / N);
        std::complex<double> w = 1, c = 0;
        for (int k = 0; k < N; ++k, w *= z) c += (0.5 - 0.5 * std::cos(kPi2 * k / N)) * x[size_t(k)] * w;
        sum += std::norm(c) * 2 / (double(N) * N) / 0.375 * sqr(aWeight(j * e->rate / N));
    }
    return 10 * std::log10(sum / 4e-10);
}

// The Panigale by itself. Four equal bangs at 0, 90, 290 and 380 degrees add up in some engine orders and cancel in others
int v4rTests() {
    const EngineSpec car = panigaleV4R();
    double want[9]{};
    for (int k = 1; k < 9; ++k) { std::complex<double> s; for (int i = 0; i < 4; ++i) s += std::polar(1.0, -0.5 * k * fireAngle(car, i)); want[k] = std::abs(s); }
    struct Quiet { double rpm, pedal, rate; ExhaustFit fit; bool matched = false; double db = 0, at = 0; };
    std::vector<Quiet> quiet;
    for (double rate : {48000.0, 32000.0}) for (ExhaustFit fit : kFits) for (double r : {4000.0, 7000.0, 11500.0, 15000.0}) quiet.push_back({r, 1.0, rate, fit});
    for (ExhaustFit fit : kFits) for (double r : {7000.0, 15000.0}) quiet.push_back({r, 1.0, 48000, fit, true});
    for (double rate : {48000.0, 32000.0}) for (double r : {4000.0, 8000.0}) quiet.push_back({r, 0.3, rate, kStock});
    const double rpm[3] = {6000, 9000, 13000};
    Orders A[3];
    double gate[2] = {0, 0};
    Start st;
    Pull loud[3];
    EngineSpec racing = car; racing.exhaustFit = kRace;
    parallel(9 + quiet.size(), 4, [&](size_t k) {
        if (k < 3) loud[k] = pull(car, kFits[k]);
        else if (k == 3) st = start(car);
        else if (k < 7) A[k - 4] = exhaustOrders(car, rpm[k - 4]);
        else if (k < 9) gate[k - 7] = k == 7 ? staticTest(car, 7600) : staticTest(racing, 5500);
        else { Quiet& q = quiet[k - 9]; q.db = strayTone(q.matched ? car.fitted(q.fit, true) : car, q.rpm, q.pedal, q.rate, q.at, q.fit); }
    });
    int fails = 0;
    const auto say = [&](bool ok, const char* f, auto... a) { fails += !ok; std::printf(ok ? "  PASS " : "  FAIL "); std::printf(f, a...); std::printf("\n"); };
    std::printf("Panigale V4 R, the pattern of Twin Pulse in the pressure where all four exhausts meet\n       order       0.5   1.0   1.5   2.0   2.5   3.0   3.5   4.0\n       expected ");
    for (int k = 1; k < 9; ++k) std::printf("%6.2f", want[k]);
    std::printf("   (four bangs in step: 4)\n");
    for (int r = 0; r < 3; ++r) {
        // Pipes and pulses favour some frequencies, so neighbours are compared: order 2, which cancels, with 1.5 and 2.5, which
        // do not. Behind the silencer some of it is back: jet losses go with the square of the flow, and the square of order 1 is order 2
        const auto &J = A[r].junction, &T = A[r].tail;
        std::printf("       %5.0f rpm", rpm[r]);
        for (int k = 1; k < 9; ++k) std::printf("%6.2f", 4 * J[size_t(k)] / *std::max_element(J.begin(), J.end()));
        std::printf("\n");
        const double gone = 20 * std::log10(J[4] / std::sqrt(J[3] * J[5]));
        say(gone < -7, "%.0f rpm: order 2, the note of an even four, all but cancels: %.0f dB against its neighbours", rpm[r], gone);
        say(T[2] > 2 * T[4], "%.0f rpm: out of the tailpipes it beats once per turn, like a twin: %.0f dB above order 2", rpm[r], 20 * std::log10(T[2] / T[4]));
    }
    for (ExhaustFit fit : kFits) {
        const Quiet* w = nullptr;
        for (const Quiet& q : quiet) if (q.fit == fit && (!w || q.db > w->db)) w = &q;
        say(w->db < -18, "%s: loudest tone the engine does not drive is %.0f dB below the sound (%.0f Hz at %.0f rpm, %.0f kHz solver)", kFitName[int(fit)], -w->db, w->at, w->rpm, w->rate / 1000);
    }
    say(gate[0] > 100 && gate[0] < 110, "noise test at the track, 0.5 m from the outlet at 7,600 rpm: %.0f dB(A) (owners of Panigale V4s report 103 to 107)", gate[0]);
    say(gate[1] > 95 && gate[1] < 111, "  with the racing exhaust, at 5,500 rpm: %.0f dB(A) (Ducati says less than 105)", gate[1]);
    const double more = loud[2].db - loud[0].db;
    say(loud[0].db > 104 && loud[0].db < 124, "a loud motorcycle: up to %.0f dB behind the tailpipes in a full pull", loud[0].db);
    say(more > 3 && more < 28, "straight-piped up to %.0f dB, %.0f dB louder", loud[2].db, more);
    say(loud[1].db > loud[0].db + 1 && loud[1].db < loud[2].db - 1, "the racing exhaust in between: %.0f dB", loud[1].db);
    say(loud[0].clipped < 0.5 && loud[1].clipped < 1.0 && loud[2].clipped < 1.0, "the leveler copes: %.2f %% of a full pull is clipped, with the racing exhaust %.2f %%, straight-piped %.2f %%", loud[0].clipped, loud[1].clipped, loud[2].clipped);
    say(st.thump < 9, "no thump: the starter sets in %.0f dB %s the rest of the cranking", std::fabs(st.thump), st.thump > 0 ? "above" : "below");
    say(st.treble < 60, "an engine, not a hiss: %.0f %% of the idle is above 1 kHz", st.treble);
    return fails;
}

// The S 1000 RR by itself: an even four, twice as high as the Miata, and as loud as Bennetts found it
int s1000rrTests() {
    const EngineSpec car = bmwS1000RR();
    EngineSpec racing = car, bare = car; racing.exhaustFit = kRace; bare.exhaustFit = kStraight;
    const double rpm[4] = {5000, 8000, 11000, 13500};
    struct Quiet { double rpm, pedal, rate; ExhaustFit fit; bool matched = false; double db = 0, at = 0; };
    std::vector<Quiet> quiet;
    for (double rate : {48000.0, 32000.0}) for (ExhaustFit fit : kFits) for (double r : {4000.0, 7000.0, 10500.0, 13500.0}) quiet.push_back({r, 1.0, rate, fit});
    for (ExhaustFit fit : kFits) for (double r : {7000.0, 13500.0}) quiet.push_back({r, 1.0, 48000, fit, true});
    for (double rate : {48000.0, 32000.0}) for (double r : {4000.0, 8000.0}) quiet.push_back({r, 0.3, rate, kStock});
    std::array<std::array<Profile, 2>, 4> P;
    Start st;
    Pull loud[3];
    double gate[4]{};
    parallel(12 + quiet.size(), 4, [&](size_t k) {
        if (k < 3) loud[k] = pull(car, kFits[k]);
        else if (k == 3) st = start(car);
        else if (k < 8) P[k - 4] = orders(car, rpm[k - 4]);
        else if (k < 12) gate[k - 8] = staticTest(k == 8 ? car : k == 11 ? bare : racing, k == 10 ? 6500 : 5500);
        else { Quiet& q = quiet[k - 12]; q.db = strayTone(q.matched ? car.fitted(q.fit, true) : car, q.rpm, q.pedal, q.rate, q.at, q.fit); }
    });
    int fails = 0;
    const auto say = [&](bool ok, const char* f, auto... a) { fails += !ok; std::printf(ok ? "  PASS " : "  FAIL "); std::printf(f, a...); std::printf("\n"); };
    const char* where[2] = {"S 1000 RR, behind the outlet", "S 1000 RR, beside the engine"};
    for (int g = 0; g < 2; ++g) {
        std::printf("%s\n", where[g]);
        for (int r = 0; r < 4; ++r) {
            const Profile& q = P[size_t(r)][size_t(g)];
            double all = 0, pure = 0, between = 0; int who = 0;
            for (double x : q) all += x;
            for (int k = 1; k <= kOrders; ++k) if (k % car.cylinders == 0) pure += q[size_t(k)]; else if (q[size_t(k)] > between) { between = q[size_t(k)]; who = k; }
            say(pure > 0.45 * all, "%.0f rpm: %.0f %% in the firing note and its harmonics; loudest in between %.0f dB (order %.1f)", rpm[r], 100 * pure / all, 10 * std::log10(between / all + 1e-9), 0.5 * who);
        }
    }
    for (ExhaustFit fit : kFits) {
        const Quiet* w = nullptr;
        for (const Quiet& q : quiet) if (q.fit == fit && (!w || q.db > w->db)) w = &q;
        say(w->db < -18, "%s: loudest tone the engine does not drive is %.0f dB below the sound (%.0f Hz at %.0f rpm, %.0f kHz solver)", kFitName[int(fit)], -w->db, w->at, w->rpm, w->rate / 1000);
    }
    say(std::fabs(gate[0] - 93) < 7, "noise test, 0.5 m from the outlet at 5,500 rpm: %.0f dB(A) (Bennetts: 93)", gate[0]);
    // Akrapovic's system with its baffle taken out, by its maker's figures. The simulated one comes out a little too loud, whatever its packing
    say(std::fabs(gate[1] - 107.9) < 7, "  with the racing exhaust: %.0f dB(A) (Akrapovic's: 107.9)", gate[1]);
    say(std::fabs(gate[2] - 108.9) < 7, "  and at 6,500 rpm: %.0f dB(A) (Akrapovic's: 108.9)", gate[2]);
    say(gate[3] > gate[1] + 3 && gate[3] < 124, "  with the straight pipe, which has no packing at all: %.0f dB(A)", gate[3]);
    const double more = loud[2].db - loud[0].db;
    say(loud[0].db > 104 && loud[0].db < 124, "a loud motorcycle: up to %.0f dB behind the outlet in a full pull", loud[0].db);
    say(more > 3 && more < 28, "straight-piped up to %.0f dB, %.0f dB louder", loud[2].db, more);
    say(loud[1].db > loud[0].db + 1 && loud[1].db < loud[2].db - 1, "the racing exhaust in between: %.0f dB", loud[1].db);
    say(loud[0].clipped < 0.5 && loud[1].clipped < 1.0 && loud[2].clipped < 1.0, "the leveler copes: %.2f %% of a full pull is clipped, with the racing exhaust %.2f %%, straight-piped %.2f %%", loud[0].clipped, loud[1].clipped, loud[2].clipped);
    say(st.thump < 9, "no thump: the starter sets in %.0f dB %s the rest of the cranking", std::fabs(st.thump), st.thump > 0 ? "above" : "below");
    say(st.treble < 60, "an engine, not a hiss: %.0f %% of the idle is above 1 kHz", st.treble);
    return fails;
}

// Eight cylinders on a flat crank: each bank fires as evenly as an in-line four and has a pipe of its own. So all that may sound are the even
// orders, the second that each pipe gives off and its multiples, of which every other one belongs to both together
int ca2006Tests() {
    const EngineSpec car = cosworthCA2006();
    EngineSpec alike = car; alike.tolerance = 0;
    const double rpm[4] = {9000, 13000, 16500, 19000};
    struct Quiet { double rpm, pedal, rate; double db = 0, at = 0; };
    std::vector<Quiet> quiet;
    for (double rate : {48000.0, 32000.0}) { for (double r : {6000.0, 9500.0, 13000.0, 16500.0, 19000.0}) quiet.push_back({r, 1.0, rate}); for (double r : {6000.0, 12000.0}) quiet.push_back({r, 0.3, rate}); }
    std::array<std::array<Profile, 2>, 5> P;
    Start st;
    Pull loud;
    std::array<double, 8> rest{};
    parallel(7 + quiet.size() + rest.size(), 4, [&](size_t k) {
        if (k == 0) loud = pull(car, kStock);
        else if (k == 1) st = start(car);
        else if (k >= 7 + quiet.size()) { const size_t j = k - 7 - quiet.size(); rest[j] = atRest(car, 90.0 * double(j), j % 2 ? 32000.0 : 48000.0); }
        else if (k < 6) P[k - 2] = orders(car, rpm[k - 2]);
        else if (k == 6) P[4] = orders(alike, rpm[0]);
        else { Quiet& q = quiet[k - 7]; q.db = strayTone(car, q.rpm, q.pedal, q.rate, q.at); }
    });
    int fails = 0;
    const auto say = [&](bool ok, const char* f, auto... a) { fails += !ok; std::printf(ok ? "  PASS " : "  FAIL "); std::printf(f, a...); std::printf("\n"); };
    const char* where[2] = {"CA2006, behind its pipes", "CA2006, beside the engine"};
    for (int g = 0; g < 2; ++g) {
        std::printf("%s\n", where[g]);
        for (int r = 0; r < 4; ++r) {
            const Profile& q = P[size_t(r)][size_t(g)];
            double all = 0, pure = 0, between = 0; int who = 0;
            for (double x : q) all += x;
            for (int k = 1; k <= kOrders; ++k) if (k % 4 == 0) pure += q[size_t(k)]; else if (q[size_t(k)] > between) { between = q[size_t(k)]; who = k; }
            // Down where its pipes are out of tune, the small differences between the cylinders show
            say(pure > (rpm[r] < 10000 ? 0.60 : 0.80) * all, "%.0f rpm: %.0f %% in the even orders; loudest in between %.0f dB (order %.1f)", rpm[r], 100 * pure / all, 10 * std::log10(between / all + 1e-9), 0.5 * who);
        }
    }
    for (int g = 0; g < 2; ++g) { double all = 0, pure = 0; for (int k = 1; k <= kOrders; ++k) { const double x = P[4][size_t(g)][size_t(k)]; all += x; pure += k % 4 ? 0 : x; } say(pure > 0.985 * all, "with all cylinders alike there is next to nothing else, %s: %.1f %%", g ? "beside" : "behind", 100 * pure / all); }
    const Quiet* w = nullptr;
    for (const Quiet& q : quiet) if (!w || q.db > w->db) w = &q;
    say(w->db < -18, "loudest tone the engine does not drive is %.0f dB below the sound (%.0f Hz at %.0f rpm, %.0f kHz solver)", -w->db, w->at, w->rpm, w->rate / 1000);
    say(loud.db > 128 && loud.db < 150, "nothing muffles it: up to %.0f dB behind the pipes in a full pull", loud.db);
    say(loud.clipped < 1.0, "the leveler copes: %.2f %% of a full pull is clipped", loud.clipped);
    const double still = *std::max_element(rest.begin(), rest.end());
    say(still < 45, "switched off it keeps quiet, wherever its crank has stopped: no more than %.0f dB a metre from the pipes", still);
    say(st.thump < 9, "no thump: the starter sets in %.0f dB %s the rest of the cranking", std::fabs(st.thump), st.thump > 0 ? "above" : "below");
    say(st.treble < 80, "an engine, not a hiss: %.0f %% of the idle is above 1 kHz, where the fourth harmonic of its firing note lies", st.treble);
    return fails;
}

}  // namespace

int main(int argc, char** argv) {
    const auto t0 = std::chrono::steady_clock::now();
    const std::string only = argc > 1 ? argv[1] : "";
    const EngineSpec lfa;
    int fails = only.empty() || only == "miata" ? miataTests() : 0;
    if (only.empty() || only == "v4r") fails += v4rTests();
    if (only.empty() || only == "s1000rr") fails += s1000rrTests();
    if (only.empty() || only == "ca2006") fails += ca2006Tests();
    if (only == "miata" || only == "v4r" || only == "s1000rr" || only == "ca2006") {
        std::printf(fails ? "\n%d FAILED" : "\nAll sound tests passed", fails);
        std::printf("  (%.1f s)\n", std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
        return fails ? 1 : 0;
    }
    // Real car: share of the tone in the firing note and its harmonics, loudest order in between, centre of the tone
    struct Range { const char* name; double rpm[2]; double pure, between, hz; };
    const Range real[4] = {{"3,000 to 4,500 rpm", {3300, 4000}, 91, -18, 446}, {"4,500 to 6,000 rpm", {4700, 5500}, 81, -15, 694}, {"6,000 to 7,500 rpm", {6300, 7100}, 92, -19, 671}, {"7,500 to 9,000 rpm", {7900, 8700}, 95, -23, 763}};
    struct Quiet { double rpm, pedal, rate; ExhaustFit fit = kStock; bool matched = false; double db = 0, at = 0; };
    std::vector<Quiet> quiet;
    for (double rate : {48000.0, 32000.0}) for (double rpm : {2000.0, 2400.0, 2700.0, 2900.0}) for (double pedal : {0.4, 1.0}) quiet.push_back({rpm, pedal, rate});
    for (double rate : {48000.0, 32000.0}) for (ExhaustFit fit : {kRace, kStraight}) for (double rpm : {2000.0, 4000.0, 5500.0, 8500.0}) quiet.push_back({rpm, 1.0, rate, fit});
    for (ExhaustFit fit : kFits) for (double rpm : {2400.0, 6000.0}) quiet.push_back({rpm, 1.0, 48000, fit, true});
    std::array<std::array<Profile, 2>, 8> P;
    Start st;
    Pull loud[3];
    double coast = 0;
    parallel(13 + quiet.size(), 4, [&](size_t k) {
        if (k == 8 + quiet.size()) st = start(lfa);
        else if (k == 12 + quiet.size()) coast = swell();
        else if (k > 8 + quiet.size()) { const size_t j = k - 9 - quiet.size(); loud[j] = pull(lfa, kFits[j]); }
        else if (k < 8) P[7 - k] = orders(lfa, real[(7 - k) / 2].rpm[(7 - k) % 2]);
        else { Quiet& q = quiet[k - 8]; q.db = strayTone(q.matched ? lfa.fitted(q.fit, true) : lfa, q.rpm, q.pedal, q.rate, q.at, q.fit); }
    });
    const char* where[2] = {"Behind the tailpipes", "Beside the engine"};
    for (int g = 0; g < 2; ++g) {
        std::printf("%s                        firing note and harmonics      loudest in between     centre of the tone\n", where[g]);
        for (int r = 0; r < 4; ++r) {
            Profile p{};
            for (int j = 0; j < 2; ++j) { const Profile& q = P[size_t(2 * r + j)][size_t(g)]; double t = 0; for (double x : q) t += x; for (int k = 1; k <= kOrders; ++k) p[size_t(k)] += 0.5 * q[size_t(k)] / t; }
            double pure = 0, between = 0, hz = 0;
            for (int k = 1; k <= kOrders; ++k) { const double x = p[size_t(k)]; if (k % 10 == 0) pure += 100 * x; else if (k % 5) between = std::max(between, x); hz += x * k * (real[r].rpm[0] + real[r].rpm[1]) / 240; }
            between = 10 * std::log10(between + 1e-9);
            const bool ok = pure > 74 && between < -9 && hz > 0.65 * real[r].hz && hz < 1.55 * real[r].hz;
            fails += !ok;
            std::printf("  %s %s        %3.0f %%  (real car %2.0f %%)       %4.0f dB (%3.0f dB)       %4.0f Hz (%3.0f Hz)\n", ok ? "PASS" : "FAIL", real[r].name, pure, real[r].pure, between, real[r].between, hz, real[r].hz);
        }
    }
    for (ExhaustFit fit : kFits) {
        double worst = -99; const Quiet* w = nullptr;
        for (const Quiet& q : quiet) if (q.fit == fit && q.db > worst) { worst = q.db; w = &q; }
        const bool ok = worst < -18;
        fails += !ok;
        std::printf("%s\n  %s no whistle: loudest tone the engine does not drive is %.0f dB below the sound (%.0f Hz at %.0f rpm, %.0f kHz solver)\n", fit == kStraight ? "Straight pipes" : fit == kRace ? "Racing exhaust" : "Silencer valve shut", ok ? "PASS" : "FAIL", -worst, w->at, w->rpm, w->rate / 1000);
    }
    const double more = loud[2].db - loud[0].db;
    const bool louder = more > 15 && more < 45, between = loud[1].db > loud[0].db + 6 && loud[1].db < loud[2].db - 3, clean = loud[2].clipped < 1.0 && loud[1].clipped < 1.0 && loud[0].clipped < 0.1;
    fails += !louder + !between + !clean;
    std::printf("  %s louder: up to %.0f dB behind the tailpipes, stock %.0f dB\n", louder ? "PASS" : "FAIL", loud[2].db, loud[0].db);
    std::printf("  %s the racing exhaust in between: up to %.0f dB\n", between ? "PASS" : "FAIL", loud[1].db);
    std::printf("  %s the leveler copes: %.2f %% of a full pull is clipped, %.2f %% with the racing exhaust\n", clean ? "PASS" : "FAIL", loud[2].clipped, loud[1].clipped);
    const Leveling on = leveling(true), off = leveling(false);
    const bool even = coast < 9, levels = on.step > 6 && on.step < 11 && on.creep < 4, fixed = std::fabs(off.step - 20) < 0.1 && std::fabs(off.creep) < 0.1;
    fails += !even + !levels + !fixed;
    std::printf("  %s coasting down, what is heard swells by no more than %.1f dB\n", even ? "PASS" : "FAIL", coast);
    std::printf("Volume leveler\n  %s on: 20 dB more is heard as %.1f dB; %.1f dB of creep once a loud sound is 0.8 s past\n", levels ? "PASS" : "FAIL", on.step, on.creep);
    std::printf("  %s off: 20 dB more is heard as %.1f dB, creep %.1f dB\n", fixed ? "PASS" : "FAIL", off.step, off.creep);
    const bool soft = st.thump < 6, clear = st.treble < 50;
    fails += !soft + !clear;
    std::printf("Start after a silence, then idle, beside the engine\n  %s no thump: the starter sets in %.0f dB %s the rest of the cranking\n", soft ? "PASS" : "FAIL", std::fabs(st.thump), st.thump > 0 ? "above" : "below");
    std::printf("  %s an engine, not a hiss: %.0f %% of the idle is above 1 kHz\n", clear ? "PASS" : "FAIL", st.treble);
    std::printf(fails ? "\n%d FAILED" : "\nAll sound tests passed", fails);
    std::printf("  (%.1f s)\n", std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    return fails ? 1 : 0;
}
