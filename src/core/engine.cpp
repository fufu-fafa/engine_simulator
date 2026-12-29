#include "engine.h"
#include <memory>

namespace v10 {

namespace {
constexpr int kSlow = 48;          // gas steps per slow (ECU, thermal) step: 1 kHz
constexpr int kReact = 8;          // gas steps per exhaust-chemistry step
constexpr double kInjector = 9.0e-3;   // kg/s static flow of one injector
constexpr double kHeadPort = 0.075;    // exhaust port length inside the head, m
}  // namespace

// r is the number of gas-dynamics steps per second. 48,000 is the reference; lower rates use longer cells.
Engine::Engine(const EngineSpec& s, double r) : spec(s), thermal(s), kin(s), dt(1.0 / r), rate(r) {
    build();
    J[0] = s.inertiaDamper; J[1] = s.inertiaFront;
    for (int t = 0; t < kThrows; ++t) J[2 + t] = s.inertiaCrank / kThrows + 2.0 * s.rotMass() * sqr(s.crankR());
    J[7] = s.inertiaFly;
    const double kk[] = {48e3, 0.8e6, 1.15e6, 1.15e6, 1.15e6, 1.15e6, 1.6e6}, cc[] = {5.0, 2.0, 2.2, 2.2, 2.2, 2.2, 2.5};
    for (int i = 0; i < kMass - 1; ++i) { k_[i] = kk[i]; c_[i] = cc[i]; }
    reset(true);
}

double Engine::inertia() const {
    double j = 0;
    for (double x : J) j += x;
    return j + 0.5 * kCyl * spec.recipMass() * sqr(spec.crankR());   // mean reciprocating contribution
}

// Where the pipes meet the main silencer's chambers, metres from the middle of the car. In metres, not cells, so that
// both solvers simulate the same silencer.
static constexpr double kPipeX = 0.115, kTubeAX = 0.245, kTubeBX = 0.19, kTipX = 0.036;
static double side(int bank) { return bank ? 1.0 : -1.0; }
int Engine::across(int pipe, double x) const {
    const Pipe& q = net.pipes[size_t(pipe)];
    return q.o + clampv(int((x + 0.5 * q.def.length) / q.dx), 0, q.n - 1);
}

void Engine::build() {
    const EngineSpec& s = spec;
    const double Ta = ctl.Tamb;
    // Production scatter, as strong as the real car's sound suggests: injectors 2 %, burn speed 5.5 %, cam lobes 1.7 crank
    // degrees. It averages out over the engine.
    Rng lot;
    const auto scatter = [&](double Deviation::*m, double size) {
        double mean = 0;
        for (Deviation& d : dev) { d.*m = s.tolerance * size * clampv(lot.gauss(), -2.0, 2.0); mean += d.*m / kCyl; }
        for (Deviation& d : dev) d.*m -= mean;
    };
    scatter(&Deviation::fuel, 0.020); scatter(&Deviation::burn, 0.055); scatter(&Deviation::inCam, 1.7 * kDeg); scatter(&Deviation::exCam, 1.7 * kDeg);
    auto add = [&](const char* name, PipeKind k, int bank, int idx, double L, std::vector<AreaKnot> area, double dx, double g, double T, double f, double heat) {
        PipeDef d;
        d.name = name; d.kind = k; d.bank = bank; d.index = idx; d.length = L; d.area = std::move(area);
        d.dx = dx * 48000.0 / rate; d.gamma = g;      // cell sizes follow the time step, keeping the Courant number
 d.T = T; d.Twall = T; d.friction = f; d.heat = heat;
        return net.addPipe(d);
    };
    auto A = [](double d) { return circArea(d); };

    // --- Intake: snorkels -> dirty side -> filter -> clean side -> duct -> surge tank -> trumpets -> ports ---
    for (int b = 0; b < 2; ++b) {
        iSnork[b] = add("snorkel", PipeKind::Snorkel, b, 0, s.snorkelLen, {{0, A(s.snorkelDia)}}, 0.017, 1.4, Ta, 0.006, 1);
        iSnork2[b] = add("snorkel2", PipeKind::Snorkel, b, 1, s.snorkel2Len, {{0, A(s.snorkel2Dia)}}, 0.017, 1.4, Ta, 0.006, 1);
        iDirty[b] = add("airbox dirty", PipeKind::Airbox, b, 0, 0.25, {{0, 0.4 * s.airboxVol / 0.25}}, 0.25, 1.4, Ta, 0.01, 0);
        iClean[b] = add("airbox clean", PipeKind::Airbox, b, 1, 0.25, {{0, 0.6 * s.airboxVol / 0.25}}, 0.25, 1.4, Ta, 0.01, 0);
        iDuct[b] = add("duct", PipeKind::Duct, b, 0, s.ductLen, {{0, A(s.ductDia)}}, 0.017, 1.4, Ta, 0.006, 1);
    }
    iPlenum = add("surge tank", PipeKind::Plenum, -1, 0, s.plenumLen, {{0, s.plenumVol / s.plenumLen}}, 0.05, 1.4, Ta, 0.01, 0.5);
    for (int i = 0; i < kCyl; ++i) {
        const int b = cylLayout(i).bank;
        iTrumpet[i] = add("trumpet", PipeKind::Trumpet, b, i, s.trumpetLen, {{0, A(s.trumpetDia)}, {s.trumpetLen, A(s.throttleDia)}}, 0.0155, 1.4, Ta, 0.0055, 1);
        iPort[i] = add("intake port", PipeKind::Port, b, i, s.portLen, {{0, A(s.throttleDia)}, {s.portLen, A(s.portDia)}}, 0.025, 1.38, Ta + 25, 0.0065, 1.5);
    }
    // --- Exhaust: primaries -> collector, catalyst, sub muffler -> main muffler chambers -> three outlets ---
    const double Te = 500;
    for (int i = 0; i < kCyl; ++i) {
        const double d0 = 0.88 * s.primaryDia;
        iPrimary[i] = add("primary", PipeKind::Primary, cylLayout(i).bank, i, s.primaryLen,
                          {{0, A(d0)}, {kHeadPort, A(0.95 * s.primaryDia)}, {kHeadPort + 0.03, A(s.primaryDia)}, {s.primaryLen, A(s.primaryDia)}}, 0.0365, 1.34, Te, 0.0065, 2.0);
    }
    for (int b = 0; b < 2; ++b) {
        const double a5 = 5 * A(s.primaryDia), ap = A(s.pipeDia), c0 = s.catStart, c1 = s.catStart + s.catLen;
        const double L = s.pipeLen + s.throughLen;                  // runs on through the silencer's inlet chamber
        std::vector<AreaKnot> bore{{0, a5}, {s.collectorLen, ap}, {c0 - 0.06, ap}, {c0, A(s.catDia)}, {c1, A(s.catDia)}, {c1 + 0.06, ap}, {L, ap}};
        if (s.straightPipe) bore = {{0, a5}, {s.collectorLen, ap}, {L, ap}};
        iExh[b] = add("exhaust pipe", PipeKind::Exhaust, b, b, L, std::move(bore), 0.0290, 1.34, Te, 0.0060, 1.4);
    }
    const double vA = s.mufflerIn * s.mufflerVol, vB = s.mufflerMid * s.mufflerVol, vR = s.mufflerVol - vA - vB, w = s.mufflerWidth;
    iSub = add("sub muffler", PipeKind::SubMuffler, -1, 0, s.subLen, {{0, s.subVol / s.subLen}}, 0.065, 1.35, Te, 0.02, 1);
    const double dm = w / 7.0;                       // seven cells across, five in the light solver: both have one in the middle
    iMufA = add("muffler inlet chamber", PipeKind::Muffler, -1, 0, w, {{0, vA / w}}, dm, 1.35, Te, 0.02, 1);
    iMufB = add("muffler inner chamber", PipeKind::Muffler, -1, 1, w, {{0, vB / w}}, dm, 1.35, Te, 0.02, 1);
    iMufR = add("muffler resonance chamber", PipeKind::Muffler, -1, 2, w, {{0, vR / w}}, dm, 1.35, Te, 0.02, 1);
    for (int b = 0; b < 2; ++b) {
        iTubeA[b] = add("inner tube A-B", PipeKind::Inner, b, 0, s.transferLen, {{0, A(s.transferDia)}}, 0.0225, 1.35, Te, 0.008, 1);
        iTubeB[b] = add("inner tube B-R", PipeKind::Inner, b, 1, s.transferLen, {{0, A(s.transferDia)}}, 0.0225, 1.35, Te, 0.008, 1);
    }
    for (int k = 0; k < kTips; ++k) {                // straight-piped, the first two are the open ends of the two pipes
        const bool open = s.straightPipe && k < kBanks;
        iTip[k] = add("tailpipe", PipeKind::Tip, -1, k, open ? s.openTailLen : s.tipLen, {{0, A(open ? s.pipeDia : s.tipDia)}}, 0.0225, 1.35, Te, 0.006, 1.2);
    }
    // Both exhausts have the same list of pipes, so that one can take over from the other in mid-run and the picture
    // fits either. What a straight-piped car does without stays in the list, closed at both ends.
    silencers_ = {iSub, iMufA, iMufB, iMufR, iTubeA[0], iTubeA[1], iTubeB[0], iTubeB[1], iTip[2]};
    net.finalize(float(ctl.pAmb));

    // Runner positions along the surge tank follow the bore pitch.
    const Pipe& pl = net.pipes[iPlenum];
    for (int i = 0; i < kCyl; ++i) {
        const double x = 0.5 * s.plenumLen + (cylLayout(i).thr - 2) * s.borePitch + (cylLayout(i).bank ? 0.5 : -0.5) * s.rodWidth;
        plenumCell[i] = pl.o + clampv(int(x / pl.dx), 0, pl.n - 1);
    }
    // Air filters and the perforated tubes of the shared sub muffler.
    filter_.clear(); perf_.clear(); through_.clear();
    for (int b = 0; b < 2; ++b) filter_.push_back({net.pipes[iDirty[b]].o, net.pipes[iClean[b]].o, 0.012f, 9.0f, 0.03f, 0});
    const Pipe& sub = net.pipes[iSub];
    for (int b = 0; b < 2 && !s.straightPipe; ++b) {
        const Pipe& e = net.pipes[iExh[b]];
        for (int k = 0; k < e.n; ++k) {
            const double x = (k + 0.5) * e.dx - s.subStart;
            if (x + s.subStart > s.pipeLen) through_.push_back({e.o + k, across(iMufA, side(b) * kPipeX), float(s.throughHoles * kPi * s.pipeDia * e.dx), 2.6f, 0.005f, 0});
            if (x < 0 || x > s.subLen) continue;
            const int c = sub.o + clampv(int(x / sub.dx), 0, sub.n - 1);
            perf_.push_back({e.o + k, c, float(s.subHoles * kPi * s.pipeDia * e.dx), 2.6f, 0.005f, 0});
        }
        // Catalyst brick: laminar channels plus entrance losses.
        for (int k = 0; k < e.n; ++k) {
            const double x = (k + 0.5) * e.dx;
            if (x > s.catStart && x < s.catStart + s.catLen) {
                net.lin[e.o + k] = 1050.0f; net.fr[e.o + k] = 17.0f; net.ht[e.o + k] *= 90.0f;
            }
        }
    }
    for (int k = sub.o; k < sub.o + sub.n; ++k) net.lin[k] = 250.0f;      // absorptive packing
    for (int id : {iMufA, iMufB, iMufR})
        for (int k = net.pipes[id].o; k < net.pipes[id].o + net.pipes[id].n; ++k) net.lin[k] = 180.0f;
    // Exhaust wall thermal model.
    wallCells.clear(); wallC.clear(); wallExt.clear(); wallCond.clear();
    for (const Pipe& q : net.pipes) {
        const PipeKind k = q.def.kind;
        if (k != PipeKind::Primary && k != PipeKind::Exhaust && k != PipeKind::SubMuffler && k != PipeKind::Muffler && k != PipeKind::Inner && k != PipeKind::Tip) continue;
        for (int c = 0; c < q.n; ++c) {
            const int i = q.o + c;
            const double D = areaDia(net.vol[i] / q.dx), per = kPi * D, t = k == PipeKind::Primary ? 1.2e-3 : 1.4e-3;
            double C = 7900.0 * 520.0 * t * per * q.dx, ext = per * q.dx;
            if (k == PipeKind::Exhaust && net.lin[i] > 500) C += 0.62 * 1050.0 / (s.catLen / q.dx);   // ceramic brick
            if (k == PipeKind::Inner) ext *= 0.05;
            wallCells.push_back(i);
            wallC.push_back(float(C));
            wallExt.push_back(float(ext));
            wallCond.push_back(c + 1 < q.n ? float(24.0 * per * t / q.dx) : 0.0f);
        }
    }
}

void Engine::adopt(const Engine& o) {
    // Everything is state except what belongs to this engine's own grid and time step.
    auto own = std::make_unique<Engine>(*this);
    *this = o;
    dt = own->dt; rate = own->rate; net = own->net;
    spec.straightPipe = own->spec.straightPipe;
    std::copy(std::begin(own->plenumCell), std::end(own->plenumCell), plenumCell);
    wallCells = own->wallCells; wallC = own->wallC; wallExt = own->wallExt; wallCond = own->wallCond;
    const auto keepFlow = [](std::vector<Coupling>& mine, const std::vector<Coupling>& old) {
        // Couplings are spread along a pipe, one per cell: split the old total flow over the new number of holes
        double flow = 0; for (const Coupling& c : old) flow += c.m;
        for (size_t k = 0; k < mine.size(); ++k) mine[k].m = mine.size() == old.size() ? old[k].m : float(flow / double(mine.size()));
    };
    perf_ = own->perf_; keepFlow(perf_, o.perf_);
    filter_ = own->filter_; keepFlow(filter_, o.filter_);
    through_ = own->through_; keepFlow(through_, o.through_);
    net.resample(o.net);
    if (spec.straightPipe != o.spec.straightPipe) {      // silencers come off the shelf, or go back on it, full of plain air
        for (int id : silencers_) net.fill(id, float(ctl.pAmb), float(ctl.Tamb));
        net.primitives();
        std::fill(std::begin(radTip_), std::end(radTip_), 0.0f);
    }
    slowCount_ = 0;
}

void Engine::reset(bool warm) {
    const double Tc = warm ? 361.0 : ctl.Tamb, To = warm ? 366.0 : ctl.Tamb;
    thermal.reset(Tc, To, ctl.Tamb);
    for (size_t k = 0; k < wallCells.size(); ++k) net.Tw[wallCells[k]] = float(warm ? 520.0 : ctl.Tamb);
    for (int i = 0; i < kMass; ++i) { th[i] = 1.0; om[i] = 0; }
    theta = 1.0; omega = 0;
    for (int i = 0; i < kCyl; ++i) {
        Cylinder& c = cyl[i];
        c = Cylinder();
        const CylLayout l = cylLayout(i);
        c.id = i; c.bank = l.bank; c.thr = l.thr; c.tdc = fireAngle(spec, i);
        c.phi = wrapPos(th[2 + c.thr] - c.tdc, 4 * kPi);
        c.mo = kin.at(c.phi);
        c.x = c.mo.x;
        c.init(ctl.pAmb, warm ? 340.0 : ctl.Tamb, kin.volume(c.x));
        film[i] = inject[i] = 0;
        lastP_[i] = c.p;
    }
    ecu = Ecu();
    ecu.idleTarget = spec.idleRpm;
    for (int i = 0; i < kCyl; ++i) {   // every valve starts resting on its cam
        CamProfile(spec.intake).eval(inCamAngle(i), cyl[i].inCam, cyl[i].inSlope);
        CamProfile(spec.exhaust).eval(exCamAngle(i), cyl[i].exCam, cyl[i].exSlope);
        cyl[i].inV.y = cyl[i].inCam;
        cyl[i].exV.y = cyl[i].exCam;
    }
    car = Vehicle();
    clutchFoot_ = 0;
    mount = MountMotion();
    dyno.clear();
    time = 0; slowCount_ = 0; dynoI_ = 0; accAngle_ = accTime_ = 0;
}

double Engine::inCamAngle(int i) const { return wrapSym(cyl[i].phi - (2 * kPi + ecu.inPhase * kDeg) - dev[i].inCam, 4 * kPi); }
double Engine::exCamAngle(int i) const { return wrapSym(cyl[i].phi - (2 * kPi - ecu.exPhase * kDeg) - dev[i].exCam, 4 * kPi); }

void Engine::gasStep(float h) {
    net.primitives();
    net.predict(h);
    net.fluxes();
    const float pa = float(ctl.pAmb), Ta = float(ctl.Tamb);

    for (int id : {iPlenum, iSub, iMufA, iMufB, iMufR, iDirty[0], iDirty[1], iClean[0], iClean[1]}) { net.setWall(net.left(id)); net.setWall(net.right(id)); }
    if (spec.straightPipe) for (int id : {iTubeA[0], iTubeA[1], iTubeB[0], iTubeB[1], iTip[2]}) { net.setWall(net.left(id)); net.setWall(net.right(id)); }

    // --- Air path ---
    const Pipe& pl = net.pipes[iPlenum];
    const float flap = 0.02f + 0.98f * float(ecu.intakeFlap);
    for (int b = 0; b < 2; ++b) {
        const int d = net.pipes[iDirty[b]].o, c = net.pipes[iClean[b]].o;
        const EndFlow m1 = net.connectAtmosphere(net.left(iSnork[b]), pa, Ta, 1.0f, 0.15f, radSn_[b], h);
        const EndFlow m2 = net.connectAtmosphere(net.left(iSnork2[b]), pa, Ta, flap, 0.15f, radSn2_[b], h);
        src.snorkQ[b] = m1.vel * float(circArea(spec.snorkelDia)) + m2.vel * float(circArea(spec.snorkel2Dia));
        // The primary inlet's wall is porous: it breathes along its length, which damps the duct's own resonances
        const Pipe& sn = net.pipes[iSnork[b]];
        const float breathe = float(kPi * spec.snorkelDia * sn.dx / spec.porousWall), ra = pa / (kRgas * Ta);
        for (int k = sn.o; k < sn.o + sn.n; ++k) {
            const float Q = breathe * (pa - net.p[k]), md = Q * (Q > 0 ? ra : net.r[k]);
            net.addSource(k, md, md * 1005.0f * (Q > 0 ? Ta : net.T(k)), 0, 0);
            src.snorkQ[b] += Q;
        }
        net.connectVolume(net.right(iSnork[b]), d, 1.0f, 0.5f, 0.0f, h);
        net.connectVolume(net.right(iSnork2[b]), d, 1.0f, 0.5f, 0.0f, h);
        Coupling& f = filter_[b];
        net.connectCells(f.a, f.b, f.area, f.loss, f.len, f.m, h);
        net.connectVolume(net.left(iDuct[b]), c, 1.0f, 0.1f, 0.0f, h);
        net.connectVolume(net.right(iDuct[b]), pl.o + b, 1.0f, 0.4f, 0.0f, h);
    }
    // The tank's panels feel the pressure along its whole length: waves that slosh from end to end cancel out on them.
    // They yield to it as well, which takes the edge off the tank's own resonances.
    float sum = 0;
    const float give = float(spec.tankGive / pl.n);
    for (int k = pl.o; k < pl.o + pl.n; ++k) {
        sum += net.p[k];
        const float md = -give * (net.p[k] - tankMean_) * net.r[k];
        net.addSource(k, md, md * 1005.0f * net.T(k), md * net.y1[k], md * net.y2[k]);
    }
    tankMean_ += (sum / float(pl.n) - tankMean_) * h / 0.05f;
    src.plenumP = sum / float(pl.n) - pa;

    // --- Runners, throttles, valves, fuel ---
    const float plate = float(Ecu::plateArea(ecu.throttle));
    float uth = 0;
    const double tauF = 0.09 + 0.5 * clampv((330.0 - thermal.head[0]) / 60.0, 0.0, 1.0);
    const double X = 0.10 + 0.22 * clampv((330.0 - thermal.head[0]) / 60.0, 0.0, 1.0);
    for (int i = 0; i < kCyl; ++i) {
        Cylinder& c = cyl[i];
        net.connectVolume(net.left(iTrumpet[i]), plenumCell[i], 1.0f, 0.06f, 0.0f, h);
        const EndFlow t = net.connectThrottle(net.right(iTrumpet[i]), net.left(iPort[i]), plate);
        uth += std::fabs(t.mdot) / (1.2f * plate * float(circArea(spec.throttleDia)));
        const float Tc = float(c.T), yp = float(c.yP()), yf = float(c.yF()), gc = float(c.gamma), pc = float(c.p);
        fIn_[i] = net.connectCylinder(net.right(iPort[i]), pc, Tc, yp, yf, gc, float(PoppetValve::flowArea(spec.intake, c.inV.y)));
        fEx_[i] = net.connectCylinder(net.left(iPrimary[i]), pc, Tc, yp, yf, gc, float(PoppetValve::flowArea(spec.exhaust, c.exV.y)));
        // Port injection onto the back of the valves: part flies into the air, part wets the wall and evaporates.
        const double dose = std::min(inject[i], kInjector * h);
        const double ev = film[i] * h / tauF;
        inject[i] -= dose;
        film[i] += X * dose - ev;
        const float mf = float(((1.0 - X) * dose + ev) / h);
        const Pipe& po = net.pipes[iPort[i]];
        // Spread the spray along the port. It brings 30 % of the local specific energy, which leaves the charge
        // about 15 K cooler once evaporated: the rest of the latent heat comes from the hot port and valves.
        for (int k = 0; k < po.n; ++k) {
            const int q = po.o + k;
            const float m1 = mf / float(po.n);
            net.addSource(q, m1, 0.3f * m1 * net.p[q] / (net.gm1[q] * net.r[q]), 0.0f, m1);
        }
        accFuel_ += dose;
    }
    src.throttleU = uth / kCyl;

    // --- Exhaust ---
    for (int b = 0; b < 2; ++b) {
        PipeEnd in[kThrows];
        for (int t = 0; t < kThrows; ++t) in[t] = net.right(iPrimary[2 * t + b]);
        net.connectMerge(in, kThrows, net.left(iExh[b]));
        if (spec.straightPipe) {
            const PipeEnd end = net.right(iExh[b]);
            net.connectMerge(&end, 1, net.left(iTip[b]));
        } else {
            const double d = side(b);
            const float valve = 0.012f + 0.968f * float(ecu.exhaustFlap);                   // shut, it still leaks a little
            net.connectVolume(net.right(iExh[b]), across(iMufR, d * kPipeX), valve, 0.5f, 0.0f, h);
            net.connectVolume(net.left(iTubeA[b]), across(iMufA, d * kTubeAX), 1.0f, 0.5f, 0.0f, h);
            net.connectVolume(net.right(iTubeA[b]), across(iMufB, d * kTubeAX), 1.0f, 0.5f, 0.0f, h);
            net.connectVolume(net.left(iTubeB[b]), across(iMufB, d * kTubeBX), 1.0f, 0.5f, 0.0f, h);
            net.connectVolume(net.right(iTubeB[b]), across(iMufR, d * kTubeBX), 1.0f, 0.5f, 0.0f, h);
        }
        if (airPumpFlow > 0)
            for (int t = 0; t < kThrows; ++t) {
                const float m = float(airPumpFlow / kThrows);
                net.addSource(net.pipes[iPrimary[2 * t + b]].o + 1, m, m * 1005.0f * Ta, 0, 0);
            }
    }
    for (Coupling& q : perf_) net.connectCells(q.a, q.b, q.area, q.loss, q.len, q.m, h, float(spec.subPacking));
    for (Coupling& q : through_) net.connectCells(q.a, q.b, q.area, q.loss, q.len, q.m, h);
    src.tipU[2] = src.tipQ[2] = 0;
    for (int k = 0; k < spec.outlets(); ++k) {
        if (!spec.straightPipe) net.connectVolume(net.left(iTip[k]), across(iMufR, (k - 1) * kTipX), 1.0f, 0.4f, 0.0f, h);
        const PipeEnd mouth = net.right(iTip[k]);
        const EndFlow f = net.connectAtmosphere(mouth, pa, Ta, 1.0f, 0.3f, radTip_[k], h);
        src.tipU[k] = -f.vel;
        src.tipQ[k] = -f.vel * mouth.A;
    }
    net.update(h);
}

// Load applied to the flywheel by the dynamometer or the car.
double Engine::loadFrom(double h) {
    const double w = om[7];
    switch (ctl.mode) {
        case LoadMode::Neutral: dynoI_ = 0; return 0.6 * std::tanh(w / 20.0);
        case LoadMode::Road: dynoI_ = 0; return car.step(spec, w, ctl.pedal, ctl.Tamb, h);
        default: break;
    }
    const double target = (ctl.mode == LoadMode::DynoHold ? ctl.dynoRpm : sweepRpm) * kRpm, e = w - target;
    const double lo = ctl.ignition ? -320.0 : 0.0;
    dynoI_ = clampv(dynoI_ + 520.0 * e * h, lo, 750.0);
    return clampv(19.0 * e + dynoI_, lo, 900.0);
}

void Engine::crankStep(double h) {
    const double mRec = spec.recipMass(), Ap = kin.Ap;
    double tq[kMass]{}, Je[kMass];
    for (int i = 0; i < kMass; ++i) Je[i] = J[i];
    gasTorque = 0;
    double fTotal = 0, combust = 0;
    const double muB = muBearing_;
    for (int i = 0; i < kCyl; ++i) {
        Cylinder& c = cyl[i];
        const int m = 2 + c.thr;
        const double dx = c.mo.dx, ddx = c.mo.ddx;
        const double w = om[m], P = c.pressure(), vp = dx * w, av = std::fabs(vp);
        const double Tg = (P - crankcase) * Ap * dx;
        // Ring pack and skirt: boundary friction near the dead centres, hydrodynamic in mid stroke.
        const double muL = muLiner_[i];
        const double load = std::sqrt(1.0 + std::max(0.0, P - 1e5) / 2.2e6);
        const double Fa = (P - crankcase) * Ap - mRec * (ddx * w * w);
        sideForce[i] = Fa * c.mo.sinPsi / c.mo.cosPsi;
        const double Ff = (26.0 + 9.0e-5 * std::max(0.0, P - 1e5)) * std::exp(-av / 1.1) + 235.0 * std::sqrt(muL * av) * load +
                          640.0 * muL / (1.0 + muL / 0.06) * av +      // multigrade oil thins in the sheared skirt film
                          0.008 * std::fabs(sideForce[i]);
        const double Tf = Ff * std::fabs(dx) * std::tanh(w / 1.5);
        friction_[i] = Ff * av;
        tq[m] += Tg - mRec * dx * ddx * w * w - Tf;
        Je[m] += mRec * dx * dx;
        gasTorque += Tg;
        fTotal += Tf;
        // Valve gear: spring torque returned to the cam nose, friction at the DLC-coated follower.
        const double Tv = 2.0 * (c.inV.contact * c.inSlope + c.exV.contact * c.exSlope);
        const double Tvf = 2.0 * (c.inV.contact + c.exV.contact) * 0.0085 * 0.050 * std::tanh(w / 1.5);
        tq[1] -= Tv + Tvf;
        fTotal += Tvf;
        valveFriction_ += Tvf * std::fabs(w) * h;
        // Rod bearing load in the rotating frame of the pin.
        const double Fr = Fa / c.mo.cosPsi;
        bearing[i][0] = Fr * (c.mo.cosB * c.mo.cosPsi - c.mo.sinB * c.mo.sinPsi) - spec.rotMass() * kin.R * w * w;
        bearing[i][1] = -Fr * (c.mo.sinB * c.mo.cosPsi + c.mo.cosB * c.mo.sinPsi);
        combust += (P - lastP_[i]);
        lastP_[i] = P;
    }
    src.combustion = float(combust / h);
    const double wr = std::fabs(om[7]), sgn = std::tanh(om[7] / 1.5), n9 = wr / (9000 * kRpm);
    // Petroff friction of six main and ten rod bearings, cam bearings, windage.
    const double Tb = (1.12 * muB * wr + 0.9 + 0.8 * n9 + 6.0 * n9 * n9) * sgn;
    for (int t = 0; t < kThrows; ++t) tq[2 + t] -= Tb / kThrows;
    // Oil pressure and scavenge pumps, water pump, alternator (fans included).
    const double Tp = (oilPressure * 9.0e-6 / (2 * kPi * 0.72) + 1.3 * n9 + 2.3 * n9 * n9 +
                       (620.0 + 340.0 * (thermal.rad[0].fan + thermal.rad[1].fan)) / 0.62 / std::max(wr, 90.0)) * sgn;
    tq[1] -= Tp;
    fTotal += Tb + Tp;
    frictionTorque = fTotal;
    fricOilE_ += (Tb + Tp * 0.4) * wr * h;
    // Starter motor on the ring gear.
    const double n = om[7] / kRpm;
    starterTorque = ctl.starter && n < 520 ? 190.0 * std::max(0.0, 1.0 - n / 340.0) : 0.0;
    loadTorque = loadFrom(h);
    tq[7] += starterTorque - loadTorque;

    for (int i = 0; i < kMass - 1; ++i) {
        const double t = k_[i] * (th[i] - th[i + 1]) + c_[i] * (om[i] - om[i + 1]);
        tq[i] -= t; tq[i + 1] += t;
    }
    double Lm = 0, Jm = 0;
    for (int i = 0; i < kMass; ++i) {
        om[i] += h * tq[i] / Je[i];
        th[i] += h * om[i];
        Lm += Je[i] * om[i]; Jm += Je[i];
    }
    omega = Lm / Jm;
    theta = th[7];

    // Whole-cycle averages. The kinetic-energy change is added back so torque reads true while accelerating.
    accL_ += loadTorque * om[7] * h;
    accF_ += fTotal * omega * h;
    accAngle_ += omega * h;
    accTime_ += h;
    if (accAngle_ >= 4 * kPi) cycleEnd();
}

void Engine::cylinderStep(Cylinder& c, const EndFlow& in, const EndFlow& ex, double h) {
    const Thermo& th_ = Thermo::get();
    const int i = c.id;
    const double w = om[2 + c.thr], Sp = 2 * spec.stroke * std::fabs(omega) / (2 * kPi);
    const double phi0 = c.phi;
    c.phi = wrapPos(th[2 + c.thr] - c.tdc, 4 * kPi);
    const double x0 = c.x;
    c.mo = kin.at(c.phi);
    c.x = c.mo.x;
    c.dxdt = c.mo.dx * w;

    // --- Gas exchange ---
    auto flow = [&](const EndFlow& f, bool exhaust) {
        const double m = std::fabs(f.mdot) * h;
        if (m <= 0) return;
        if (f.mdot < 0) {
            const double hIn = th_.h(f.T0, f.y2, f.y1);
            c.mp += m * f.y1; c.mf += m * f.y2; c.ma += m * (1.0 - f.y1 - f.y2);
            c.U += m * hIn;
            if (!exhaust) { accAir_ += m * (1.0 - f.y1 - f.y2); }
            else accExH_ -= m * (hIn - kRAir * 298.15 - f.y2 * kLHV);
        } else {
            const double M = c.mass(), fr = std::min(0.5, m / M), hOut = (c.U + c.p * c.V) / M;
            if (exhaust) { c.exhM += m; c.exhH += m * c.T; accExM_ += m; accExH_ += fr * M * (hOut - kRAir * 298.15) - fr * c.mf * kLHV; }
            else accAir_ -= m * c.ma / M;
            c.U -= fr * M * hOut;
            c.ma *= 1 - fr; c.mf *= 1 - fr; c.mp *= 1 - fr;
        }
    };
    flow(in, false);
    flow(ex, true);
    // Blow-by past the rings.
    if (c.p > crankcase) {
        const double m = std::min(1e-3 * c.mass(), 0.45e-6 * c.p / std::sqrt(kRgas * c.T) * 0.66 * h), fr = m / c.mass();
        c.U -= fr * (c.U + c.p * c.V); c.ma *= 1 - fr; c.mf *= 1 - fr; c.mp *= 1 - fr;
    }

    // --- Combustion and heat transfer ---
    const double deg = c.phi / kDeg;
    const double rel = deg > 360.0 ? deg - 720.0 : deg;            // signed angle from firing TDC, so late sparks work too
    if (!c.sparked && ctl.ignition && !ctl.cylOff[i] && om[7] > 5 && rel >= -ecu.spark[i] && rel > -80.0 && rel < 40.0) { c.spark(kin, comb, time, rng); c.kTurb *= 1.0 + dev[i].burn; }
    if (c.sparked && c.burning) c.burn(kin, comb, Sp, time, h, spec.fuelRON);
    else c.heatRate = 0;
    if (c.knockAmp > 1.0) {   // first circumferential acoustic mode of the bore
        const double a = std::sqrt(c.gamma * kRgas * c.T);
        c.knockT += h * 2 * kPi * 1.841 * a / (kPi * spec.bore);
        c.knockAmp *= std::exp(-h / 6.0e-4);
    }
    c.U -= c.wallHeat(kin, comb, Sp, h) * h;
    accWall_ += c.qWall * h;

    // --- Work: predictor-corrector on pressure ---
    const double p0 = c.p, dV = kin.Ap * (c.x - x0);
    c.V = kin.volume(c.x);
    c.U -= p0 * dV;
    c.solveT(th_);
    const double corr = 0.5 * (c.p - p0) * dV;
    c.U -= corr;                                   // second pass: linear in T over such a small correction
    c.T -= corr / c.heatCap;
    c.p = c.mR * c.T / c.V;
    const double W = 0.5 * (p0 + c.p) * dV;
    if (c.phi < kPi || c.phi >= 3 * kPi) c.wGross += W; else c.wPump += W;
    if (c.p > c.pMax) { c.pMax = c.p; c.phiPmax = wrapSym(c.phi, 4 * kPi) / kDeg; }

    // --- Valve motion ---
    const double inBefore = c.inV.y;
    CamProfile(spec.intake).eval(inCamAngle(i), c.inCam, c.inSlope);
    c.inV.step(spec.intake, c.inCam, c.inSlope * w, 0.0, h);
    CamProfile(spec.exhaust).eval(exCamAngle(i), c.exCam, c.exSlope);
    c.exV.step(spec.exhaust, c.exCam, c.exSlope * w, -std::max(0.0, c.p - double(net.p[net.pipes[iPrimary[i]].o])) * circArea(spec.exhaust.dia) * (c.exV.y < 1e-3 ? 1.0 : 0.3), h);
    if (c.inV.seatHit > 0) { src.mechanical += float(c.inV.seatHit * spec.intake.mass); c.inV.seatHit = 0; }
    if (c.exV.seatHit > 0) { src.mechanical += float(c.exV.seatHit * spec.exhaust.mass); c.exV.seatHit = 0; }

    // --- Cycle events ---
    const double inj0 = 380.0 - std::min(330.0, ecu.fuelCmd[i] / kInjector * omega / kDeg);     // injection ends as the intake opens
    auto crossed = [&](double d) { const double a = phi0 / kDeg; return (a < d && deg >= d) || (deg < a - 360 && (d > a || d <= deg)); };
    if (!c.injected && deg > std::max(30.0, inj0) && deg < 420.0) { inject[i] += ecu.fuelCmd[i] * (1.0 + dev[i].fuel); c.fuelIn = ecu.fuelCmd[i]; c.injected = true; }
    // Tip-in: top up a cylinder whose intake valves are still open if the ECU now expects more air.
    if (c.injected && deg < 470.0 && ecu.fuelCmd[i] > 1.06 * c.fuelIn + 0.2e-6) {
        inject[i] += (ecu.fuelCmd[i] - c.fuelIn) * (1.0 + dev[i].fuel);
        c.fuelIn = ecu.fuelCmd[i];
    }
    if (crossed(600.0)) c.injected = false;
    if (inBefore > 0 && c.inV.y <= 0 && deg > 500 && deg < 660) {                                // intake valve closing
        c.airTrap = c.ma; c.pIvc = c.p; c.TIvc = c.T; c.VIvc = c.V;
    }
    if (crossed(150.0)) c.sparked = false;
    if (crossed(180.0)) {
        const double Vd = spec.sweptVol();
        auto& L = c.last;
        L.imep = c.wGross / Vd; L.pmep = c.wPump / Vd;
        L.air = c.airTrap; L.fuel = c.fuelIn;
        L.pMax = c.pMax; L.phiPmax = c.phiPmax;
        L.ca10 = c.ca10; L.ca50 = c.ca50; L.ca90 = c.ca90;
        L.resid = c.resid; L.knock = c.knocked; L.misfire = c.misfire || c.fuelIn < 1e-8;
        L.lambda = c.phiEq > 0.05 ? 1.0 / c.phiEq : 20.0;
        if (c.exhM > 0) L.egt = c.exhH / c.exhM;
        c.wGross = c.wPump = 0; c.pMax = 0; c.exhM = c.exhH = 0; c.knocked = false;
        ecu.onCycle(*this, i);
    }

    // --- Traces, one value per crank degree. A step can span more than a degree, so every degree passed is filled in ---
    TracePoint& q = last_[i];
    const TracePoint now{deg, float(c.pressure()), in.pFace, ex.pFace, float(gasTorque - frictionTorque)};
    double span = deg - q.deg;
    if (span < -360.0) span += 720.0;
    const bool jump = span <= 0 || span > 20;                       // first step, or the crank rocking back as it stops
    for (int b = jump ? int(deg) : int(std::floor(q.deg)) + 1; b <= (jump ? deg : q.deg + span); ++b) {
        const float f = jump ? 1.0f : float((b - q.deg) / span);
        const int k = b % kBins;
        traceP[i][k] = lerpv(q.p, now.p, f); tracePortIn[i][k] = lerpv(q.in, now.in, f); tracePortEx[i][k] = lerpv(q.ex, now.ex, f);
        if (i == 0) traceTorque[k] = lerpv(q.torque, now.torque, f);
    }
    q = now;
}

void Engine::cycleEnd() {
    const double V = spec.displacement(), T = accTime_, n = accAngle_ / (2 * kPi) / T;
    double ke = 0;
    for (int i = 0; i < kMass; ++i) ke += 0.5 * J[i] * om[i] * om[i];
    ke += 0.25 * kCyl * spec.recipMass() * sqr(spec.crankR()) * omega * omega;
    const double dKE = ke - om0_;
    om0_ = ke;
    Metrics& m = metrics;
    m.rpm = n * 60;
    m.loadTorque = accL_ / accAngle_;
    m.torque = (accL_ + dKE) / accAngle_;
    m.powerKW = m.torque * 2 * kPi * n * 1e-3;
    m.bmep = m.torque * 4 * kPi / V;
    m.fmep = accF_ * 4 * kPi / accAngle_ / V;
    double im = 0, pm = 0, egt = 0, lam = 0, pk = 0, ca = 0, lo = 1e9, hi = -1e9;
    for (const auto& c : cyl) {
        im += c.last.imep; pm += c.last.pmep; egt += c.last.egt; lam += std::min(3.0, c.last.lambda); pk += c.last.pMax; ca += c.last.ca50;
        lo = std::min(lo, c.last.imep); hi = std::max(hi, c.last.imep);
    }
    m.imep = im / kCyl; m.pmep = pm / kCyl; m.egt = egt / kCyl; m.lambda = lam / kCyl; m.pMax = pk / kCyl; m.ca50 = ca / kCyl; m.spread = hi - lo;
    m.airflow = accAir_ / T; m.fuelflow = accFuel_ / T;
    m.ve = accAir_ / (accAngle_ / (4 * kPi)) / (ctl.pAmb / (kRAir * ctl.Tamb) * V);
    m.bsfc = m.powerKW > 1 ? m.fuelflow * 3.6e6 / m.powerKW : 0;
    m.qFuel = m.fuelflow * kLHV; m.qExhaust = accExH_ / T; m.qCool = accWall_ / T;
    if (ctl.mode == LoadMode::DynoSweep && sweepSettle_ <= 0 && !sweepDone)
        dyno.push_back({float(m.rpm), float(m.torque), float(m.powerKW), float(m.ve), float(m.bsfc), float(m.egt)});
    accL_ = accF_ = accAngle_ = accTime_ = accAir_ = accFuel_ = accExH_ = accExM_ = accWall_ = 0;
}

void Engine::wallStep(double h) {
    const double hs = h * heatRate();
    const double hx = 8.0 + 6.0 * std::sqrt(std::max(0.0, windNow)), Ta = ctl.Tamb, Ta4 = Ta * Ta * Ta * Ta;
    const size_t n = wallCells.size();
    // Reaction of unburned fuel with leftover oxygen is handled in slowStep; here only wall heat.
    double carry = 0;
    for (size_t k = 0; k < n; ++k) {
        const int i = wallCells[k];
        double T = net.Tw[i];
        double q = net.qw[i] / h;                  // W from the gas
        net.qw[i] = 0;
        const double T4 = T * T * T * T;
        q -= wallExt[k] * (hx * (T - Ta) + 0.62 * 5.670e-8 * (T4 - Ta4));
        const double cond = wallCond[k] > 0 ? wallCond[k] * (T - net.Tw[i + 1]) : 0.0;
        q += carry - cond;
        carry = cond;
        T += clampv(q * hs / wallC[k], -40.0, 40.0);
        net.Tw[i] = float(clampv(T, 230.0, 1500.0));
    }
    // The first part of every primary is the port cast into the water-cooled head.
    for (int c = 0; c < kCyl; ++c) {
        const Pipe& q = net.pipes[iPrimary[c]];
        for (int k = 0; k < q.n && (k + 0.5) * q.dx < kHeadPort; ++k) {
            const double G = 17.0, Th = thermal.head[c], dT = (net.Tw[q.o + k] - Th) * (1.0 - std::exp(-hs * G / 90.0));
            net.Tw[q.o + k] -= float(dT);
            qPortE_[c] += dT * 90.0 / heatRate();
        }
    }
}

void Engine::slowStep(double h) {
    // --- Ambient, wind, car and dyno supervision ---
    if (ctl.wind >= 0) windNow = ctl.wind;
    else if (ctl.mode == LoadMode::Road) windNow = car.v;
    else if (ctl.mode == LoadMode::Neutral) windNow = 1.5;
    else windNow = lag(windNow, 58.0 * clampv(rpm() / 9000.0, 0.0, 1.1), h, 0.8);

    if (ctl.mode == LoadMode::DynoSweep) {
        if (sweepRpm <= 0) { sweepRpm = ctl.sweepFrom; sweepSettle_ = 1.0; sweepDone = false; dyno.clear(); }
        if (std::fabs(rpm() - sweepRpm) < 250 && sweepSettle_ > 0) sweepSettle_ -= h;
        if (sweepSettle_ <= 0) sweepRpm = std::min(ctl.sweepTo, sweepRpm + ctl.sweepRate * h);
        if (sweepRpm >= ctl.sweepTo) sweepDone = true;
    } else sweepRpm = 0;

    ecu.torqueCut = 1.0;
    if (ctl.mode == LoadMode::Road) {
        car.brake = ctl.brake; car.clutchPedal = clampv(ctl.clutch, 0.0, 1.0); car.manualClutch = ctl.manualClutch;
        // The revs of an engine that the driver has disconnected say nothing about the gear: wait until the clutch has gripped
        clutchFoot_ = ctl.clutch >= 0.05 ? 0.4 : clutchFoot_ - h;
        if (ctl.autoShift && !car.shifting() && clutchFoot_ <= 0) {
            const double up = lerpv(2700.0, 0.992 * spec.redline, std::pow(ctl.pedal, 1.3)), dn = lerpv(1500.0, 5200.0, ctl.pedal * ctl.pedal);
            if (car.gear == 0 && ctl.pedal > 0.01 && ecu.running) car.request(1);
            else if (car.gear > 0 && car.gear < 6 && rpm() > up && car.slip < 0.2) car.request(car.gear + 1);
            else if (car.gear > 1 && rpm() < dn) car.request(car.gear - 1);
        }
        if (car.shifting() && car.target > 1 && car.shiftT < 0.55 * Vehicle::kShift) ecu.torqueCut = 0.0;
        else if (car.launching) ecu.torqueCut = clampv((Vehicle::kLaunchRpm + 300 - rpm()) / 500.0, 0.0, 1.0);
        else ecu.torqueCut = car.traction;
    }
    ecu.step(*this, h);
    airPumpFlow = lag(airPumpFlow, ecu.airPump, h, 0.5);

    // --- Oil circuit: gear pump feeding bearings (laminar leakage, so flow falls with viscosity) and ten piston
    // jets of 1.3 mm (orifices behind check valves that open near 2 bar), with a relief valve ---
    const double mu = ThermalSystem::oilViscosity(thermal.oilGallery), q = 9.0e-6 * std::fabs(omega) / (2 * kPi) * 0.93;
    const double kb = 1.15e-11 / mu, kj = 4.8e-7 * clampv((oilPressure - 1.8e5) / 0.8e5, 0.0, 1.0);
    const double root = (std::sqrt(kj * kj + 4.0 * kb * q) - kj) / (2.0 * kb);           // kb p + kj sqrt(p) = q
    oilPressure = lag(oilPressure, std::min(root * root, 5.2e5 + 0.7e8 * q), h, 0.06);
    oilFlow = kb * oilPressure + kj * std::sqrt(std::max(0.0, oilPressure));
    // Thick films heat themselves and shear-thin, which caps the drag of a cold engine (3 to 4 bar at -20 C)
    // and hardly matters once the oil is warm.
    const auto film = [](double m, double limit) { return m / (1.0 + m / limit); };
    muBearing_ = film(0.72 * mu, 0.35);
    for (int i = 0; i < kCyl; ++i) muLiner_[i] = film(0.8 * ThermalSystem::oilViscosity(thermal.liner[i] + 8.0), 1.2);
    crankcase = ctl.pAmb - 14e3 * clampv(rpm() / 9000.0, 0.0, 1.0);        // scavenge pumps hold a slight vacuum

    // --- Heat into the thermal network ---
    ThermalInputs in;
    in.rpm = rpm(); in.Tamb = ctl.Tamb; in.pAmb = ctl.pAmb; in.airSpeed = windNow; in.oilFlow = oilFlow;
    in.fanCmd[0] = ecu.fanCmd[0]; in.fanCmd[1] = ecu.fanCmd[1];
    wallStep(h);
    double fp = 0;
    for (int i = 0; i < kCyl; ++i) {
        Cylinder& c = cyl[i];
        in.qHead[i] = c.qHead / h; in.qPiston[i] = c.qPiston / h; in.qLiner[i] = c.qLiner / h; in.qExV[i] = c.qExV / h;
        in.qPort[i] = qPortE_[i] / h;
        c.qHead = c.qPiston = c.qLiner = c.qExV = 0; qPortE_[i] = 0;
        fp += friction_[i];
    }
    pistonP_ = lag(pistonP_, fp, h, 0.05);
    oilP_ = lag(oilP_, (fricOilE_ + valveFriction_) / h, h, 0.05);
    fricOilE_ = valveFriction_ = 0;
    in.frictionPiston = pistonP_; in.frictionOil = oilP_;
    thermal.step(in, h * heatRate());
    for (int i = 0; i < kCyl; ++i) {
        cyl[i].TwHead = thermal.head[i]; cyl[i].TwPiston = thermal.piston[i]; cyl[i].TwLiner = thermal.liner[i]; cyl[i].TwExV = thermal.exValve[i];
        const Pipe &po = net.pipes[iPort[i]], &tr = net.pipes[iTrumpet[i]];
        for (int k = 0; k < po.n; ++k) net.Tw[po.o + k] = float(lerpv(ctl.Tamb + 12.0, thermal.head[i] - 12.0, clampv((k + 1.0) / po.n, 0.0, 1.0)));
        for (int k = 0; k < tr.n; ++k) net.Tw[tr.o + k] = float(ctl.Tamb + 8.0);
    }
    for (int b = 0; b < 2; ++b) {
        const Pipe& e = net.pipes[iExh[b]];
        double T = 0; int n = 0;
        for (int k = 0; k < e.n; ++k) if (net.lin[e.o + k] > 500) { T += net.Tw[e.o + k]; ++n; }
        catT[b] = n ? T / n : ctl.Tamb;
    }

    // --- Caloric properties and wall loss of each pipe follow its temperature and composition ---
    const int k = int((slowCount_ / kSlow) % long(net.pipes.size()));
    {
        const Pipe& q2 = net.pipes[k];
        double T = 0, y = 0;
        for (int i = q2.o; i < q2.o + q2.n; ++i) { T += sampleT(i); y += net.y1[i]; }
        const float g = float(clampv(Thermo::get().gammaOf(T / q2.n, clampv(y / q2.n, 0.0, 1.0)), 1.24, 1.402));
        const float g0 = net.g[q2.o];
        if (std::fabs(g - g0) > 0.0015f) net.setGamma(k, g0 + 0.5f * (g - g0));
        net.setWallLoss(k);
    }
}

void Engine::mountStep(double h) {
    // Unbalanced inertia forces of the reciprocating parts and the reaction to crank acceleration.
    const double m = spec.recipMass(), a = 0.5 * spec.bankAngle * kDeg, w = omega;
    double F[3]{}, M[3]{};
    const double cy = 0.13, cx = -0.02;
    for (int i = 0; i < kCyl; ++i) {
        const Cylinder& c = cyl[i];
        const double f = m * c.mo.ddx * w * w, fy = f * std::cos(a), fz = (c.bank ? -1 : 1) * f * std::sin(a);
        const double X = (2 - c.thr) * spec.borePitch + (c.bank ? -0.5 : 0.5) * spec.rodWidth - cx;
        F[1] += fy; F[2] += fz;
        M[0] += -cy * fz; M[1] += -X * fz; M[2] += X * fy;
    }
    static constexpr double alphaTau = 0.004;
    static thread_local double wPrev = 0, alpha = 0;
    alpha += ((w - wPrev) / h - alpha) * std::min(1.0, h / alphaTau);
    wPrev = w;
    M[0] += inertia() * alpha;
    const double mass = 330, I[3] = {9.5, 60, 60}, kT[3] = {9e5, 1.1e6, 6e5}, kR[3] = {42e3, 3.2e5, 3.2e5};
    for (int i = 0; i < 3; ++i) {
        mount.force[i] = F[i]; mount.moment[i] = M[i];
        mount.vel[i] += h * (F[i] - kT[i] * mount.pos[i] - 2 * 0.11 * std::sqrt(kT[i] * mass) * mount.vel[i]) / mass;
        mount.pos[i] += h * mount.vel[i];
        mount.rate[i] += h * (M[i] - kR[i] * mount.rot[i] - 2 * 0.13 * std::sqrt(kR[i] * I[i]) * mount.rate[i]) / I[i];
        mount.rot[i] += h * mount.rate[i];
    }
}

void Engine::step() {
    if (slowCount_ % 4 == 0) {
        maxCfl = net.maxCfl(float(dt));
        substeps = maxCfl > 0.95 ? (maxCfl > 1.8 ? 3 : 2) : 1;     // violent events get a finer step
    }
    const double h = dt / substeps;
    src.mechanical = 0;
    for (int k = 0; k < substeps; ++k) {
        gasStep(float(h));
        crankStep(h);
        for (int i = 0; i < kCyl; ++i) cylinderStep(cyl[i], fIn_[i], fEx_[i], h);
    }
    mountStep(dt);
    if (slowCount_ % kReact == 0) {
        // Afterburning: rich exhaust meeting oxygen from a cut or misfired cylinder in a hot manifold, and the
        // same reaction over the catalyst at much lower temperature.
        const double hr = kReact * dt;
        for (size_t k = 0; k < wallCells.size(); ++k) {
            const int i = wallCells[k];
            net.burn[i] = 0;
            const float yf = net.y2[i], ya = 1.0f - net.y1[i] - yf;
            if (yf < 2e-5f || ya < 1e-4f) continue;
            const double T = sampleT(i), Ts = net.lin[i] > 500 ? net.Tw[i] : 0.0;
            double kr = 4.9e7 * std::exp(-13800.0 / std::max(T, 500.0));
            if (Ts > 450) kr += 2500.0 / (1.0 + std::exp((560.0 - Ts) / 22.0));
            kr *= clampv((2650.0 - T) / 500.0, 0.0, 1.0);      // dissociation caps the flame temperature
            // Nor can one step carry the gas past that cap, however much fuel and air have met
            const double room = net.rho[i] * net.gi[i] * kRgas * std::max(0.0, 2750.0 - T) / kLHV;
            const double df = std::min(room, net.rho[i] * std::min(double(yf), ya / kAFs) * (1.0 - std::exp(-kr * hr)));
            if (df < 1e-9) continue;
            net.ry2[i] -= float(df);
            net.ry1[i] += float(df * (1.0 + kAFs));
            net.burn[i] = float(df * kLHV / hr);
        }
    }
    if (++slowCount_ % kSlow == 0) slowStep(kSlow * dt);
    time += dt;
}

}  // namespace v10
