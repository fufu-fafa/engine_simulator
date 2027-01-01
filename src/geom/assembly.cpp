#include "assembly.h"
#include <array>
#include <iterator>
#include <mutex>
#include <thread>
#include "../render/renderer.h"

namespace geo {

Datums::Datums(const EngineSpec& s) : cylinders(s.cylinders), banks(s.banks), throws(s.throws) {
    a = float(0.5 * s.bankAngle * v10::kDeg); B = float(s.bore); R = float(s.crankR()); L = float(s.rodLength);
    pitch = float(s.borePitch); rodW = float(s.rodWidth); stag = banks > 1 ? rodW : 0; deck = float(s.deckHeight());
    mid = float(s.midThrow());
    half = mid * pitch + 0.5f * stag + 0.5f * B + (banks > 1 ? 0.011f : 0.014f);
    inAng = float(s.intakeAngle * v10::kDeg); exAng = float(s.exhaustAngle * v10::kDeg);
    if (s.machine == Machine::Miata) {
        // Cams close together above the levers, a wide pent roof, and a cover joint below the cams
        rockers = true; camEnd = 0.0190f;
        stemLen = 0.0975f; finger = 0.0400f; padOff = 0.0145f; camR = 0.0150f; padH = 0.0060f;
        roof = 0.0180f * B / 0.087f; railU = 0.099f;
        inFlange = {0, deck + 0.040f, -0.080f}; inDir = normalize({0, std::sin(0.30f), -std::cos(0.30f)});
        exFlange = {0, deck + 0.036f, 0.079f}; exDir = normalize({0, -std::sin(0.26f), std::cos(0.26f)});
        ratio = finger / (finger - padOff);
        frontX = half + 0.004f; rearX = -half - 0.004f;
        return;
    }
    if (s.machine == Machine::V4r) {
        // Narrow included angle, steep ports, short valves, and each camshaft with an opening and a closing lobe for every valve
        desmo = true; camEnd = 0.0120f;
        stemLen = 0.0840f; finger = 0.0330f; padOff = 0.0120f; camR = 0.0130f; padH = 0.0050f;
        closer = {-0.0098f, 0.0250f, 0.0198f, 0.0053f, 0.0040f};
        roof = 0.0115f * B / 0.088f; railU = 0.0880f;
        const float w = 0.4f + 0.6f * B / 0.081f;
        inFlange = {0, deck + 0.046f, -0.0600f * w}; inDir = normalize({0, 0.62f, -0.78f});
        exFlange = {0, deck + 0.036f, 0.0660f * w}; exDir = normalize({0, 0.42f, 0.91f});
        ratio = finger / (finger - padOff);
        frontX = half + 0.004f; rearX = -half - 0.004f;
        return;
    }
    if (s.machine == Machine::S1000rr) {
        // Small levers and springs, the cams apart far enough for a chain round both
        turned = true; a = float(s.lean * v10::kDeg); camEnd = 0.0120f;
        stemLen = 0.0880f; finger = 0.0330f; padOff = 0.0120f; camR = 0.0130f; padH = 0.0050f;
        springAt = 0.0460f; springLen = 0.0310f; slide = 0.0072f;
        roof = 0.0110f * B / 0.080f; railU = 0.0920f;
        const float w = 0.4f + 0.6f * B / 0.080f;
        inFlange = {0, deck + 0.050f, -0.0620f * w}; inDir = normalize({0, 0.62f, -0.78f});
        exFlange = {0, deck + 0.036f, 0.0680f * w}; exDir = normalize({0, 0.10f, 0.995f});
        ratio = finger / (finger - padOff);
        frontX = half + 0.004f; rearX = -half - 0.004f;
        return;
    }
    if (s.machine == Machine::Ca2006) {
        // A flat chamber, valves 18 degrees apart and 6 along the crank, gas springs in place of coils, steep ports out of a wide vee
        splay = float(3.0 * v10::kDeg); camEnd = 0.0110f;
        stemLen = 0.0900f; finger = 0.0325f; padOff = 0.0115f; camR = 0.0130f; padH = 0.0045f;
        roof = 0.0072f * B / 0.098f; railU = 0.0900f;
        const float w = 0.4f + 0.6f * B / 0.098f;
        inFlange = {0, deck + 0.058f, -0.0800f * w}; inDir = normalize({0, 0.74f, -0.67f});
        exFlange = {0, deck + 0.040f, 0.0760f * w}; exDir = normalize({0, 0.36f, 0.93f});
        ratio = finger / (finger - padOff);
        frontX = half + 0.004f; rearX = -half - 0.004f;
        return;
    }
    ratio = finger / (finger - padOff);
    const float k = B / 0.088f;
    roof *= k;
    inFlange = {0, deck + 0.037f, -0.079f * (0.4f + 0.6f * k)}; inDir = normalize({0, std::sin(0.21f), -std::cos(0.21f)});
    exFlange = {0, deck + 0.038f, 0.078f * (0.4f + 0.6f * k)}; exDir = normalize({0, -std::sin(0.175f), std::cos(0.175f)});
    frontX = half + 0.004f; rearX = -half - 0.004f;
}

Xform Datums::bank(int b) const {
    const float c = std::cos(a), q = std::sin(a);
    if (!b && !turned) return {{1, 0, 0}, {0, c, q}, {0, -q, c}, {}};
    return {{-1, 0, 0}, {0, c, -q}, {0, -q, -c}, {}};
}
Xform Datums::bankMirror(int b) const {
    const float c = std::cos(a), q = std::sin(a);
    if (!b && !turned) return {{1, 0, 0}, {0, c, q}, {0, -q, c}, {}};
    return {{1, 0, 0}, {0, c, -q}, {0, -q, -c}, {}};
}

Datums::Valve Datums::valve(int k) const {
    const bool in = k < 2;
    const float sx = k & 1 ? -1.0f : 1.0f, q = B / 0.088f, ang = in ? inAng : exAng, w = in ? -0.0168f * q : 0.0205f * q, x = sx * (in ? 0.0190f : 0.0165f) * q;
    Valve v;
    v.axis = {0, std::cos(ang), in ? -std::sin(ang) : std::sin(ang)};
    if (splay > 0) v.axis = normalize(v.axis + Vec3{sx * std::tan(splay), 0, 0});
    v.seat = {x, deck + roof - std::fabs(w - 0.002f) * std::tan(ang), w};
    v.tip = v.seat + v.axis * stemLen;
    v.out = in ? Vec3{0, -std::sin(ang), -std::cos(ang)} : Vec3{0, -std::sin(ang), std::cos(ang)};
    if (rockers) v.out = -v.out;
    v.pivot = v.tip + v.out * finger + v.axis * (rockers ? 0.0040f : -0.001f);
    v.cam = v.tip + v.out * padOff + v.axis * (padH + camR);
    return v;
}

std::function<float(const Vertex&)> BuildContext::cells(int pipe, float s0, float s1, float p0, float p1) const {
    const v10::Pipe& q = e.net.pipes[size_t(pipe)];
    const float o = float(q.o), n = float(q.n), len = float(q.def.length);
    return [=](const Vertex& v) {
        const float t = clampf((v.u - s0) / std::max(1e-6f, s1 - s0), 0, 1), x = mixf(p0, p1, t) / len;
        return o + clampf(x * n - 0.5f, 0.0f, n - 1.001f);
    };
}

void floorPart(BuildContext& c) {
    const float fy = float(c.lay.floorY);
    Mesh f; Vertex v; v.n = {0, 1, 0}; v.mat = kFloor;
    for (auto p : {Vec3{-14, fy, -12}, Vec3{-14, fy, 12}, Vec3{12, fy, 12}, Vec3{12, fy, -12}}) { v.p = p; f.v.push_back(v); }
    f.i = {0, 1, 2, 0, 2, 3};
    c.a.part("floor", std::move(f), gFloor, gfx::kNoShadow);
}

std::unique_ptr<v10::Engine> matchedPipes(const EngineSpec& s, const v10::Engine& ref, v10::ExhaustFit f) {
    EngineSpec m = s.fitted(f, true);
    m.exhaustFit = ref.spec.exhaustFit;
    auto e = std::make_unique<v10::Engine>(m);
    for (size_t k = 0; k < e->net.pipes.size(); ++k) {
        v10::Pipe& q = e->net.pipes[k];
        q.o = ref.net.pipes[k].o; q.n = ref.net.pipes[k].n; q.dx = float(q.def.length / q.n);
    }
    return e;
}

Assembly buildAssembly(const EngineSpec& s, const v10::Engine& e, const std::function<void(float, const char*)>& progress) {
    // The part families do not depend on each other, so each is generated on its own thread and merged in order.
    struct Family { void (*build)(BuildContext&); const char* text; float share; };
    static const Family lfa[] = {{buildBlock, "Casting the block and cylinder heads", 0.36f}, {buildRotating, "Forging the crankshaft, rods and pistons", 0.18f}, {buildIntake, "Moulding the intake", 0.16f},
                                 {buildExhaust, "Bending the equal-length manifolds", 0.14f}, {buildSystems, "Plumbing coolant and oil", 0.12f}};
    static const Family miata[] = {{buildMiataBlock, "Casting the block and the cylinder head", 0.36f}, {buildRotating, "Forging the crankshaft, rods and pistons", 0.18f}, {buildMiataIntake, "Casting the intake manifold", 0.16f},
                                   {buildMiataExhaust, "Bending the header and the exhaust", 0.14f}, {buildMiataSystems, "Fitting gearbox, radiator and belts", 0.12f}};
    static const Family v4r[] = {{buildV4rBlock, "Casting the crankcase and the cylinder heads", 0.36f}, {buildV4rRotating, "Forging the crankshaft, grinding the desmo lobes", 0.18f}, {buildBikeIntake, "Moulding the air box", 0.16f},
                                 {buildV4rExhaust, "Bending the exhaust", 0.14f}, {buildV4rSystems, "Fitting clutch, radiators and chain", 0.12f}};
    static const Family s1000rr[] = {{buildS1000rrBlock, "Casting the crankcase and the cylinder head", 0.36f}, {buildS1000rrRotating, "Forging the crankshaft, grinding two sets of lobes", 0.18f}, {buildBikeIntake, "Moulding the air box", 0.16f},
                                     {buildS1000rrExhaust, "Bending the header", 0.14f}, {buildS1000rrSystems, "Fitting gearbox, radiators and chain", 0.12f}};
    static const Family ca2006[] = {{buildCa2006Block, "Casting the crankcase and the cylinder heads", 0.36f}, {buildCa2006Rotating, "Forging the crankshaft, cutting the timing gears", 0.18f}, {buildCa2006Intake, "Laying up the air box", 0.16f},
                                    {buildCa2006Exhaust, "Bending the headers", 0.14f}, {buildCa2006Systems, "Fitting gearbox, pumps and radiators", 0.12f}};
    static_assert(std::size(lfa) == std::size(miata) && std::size(lfa) == std::size(v4r) && std::size(lfa) == std::size(s1000rr) && std::size(lfa) == std::size(ca2006));
    const Family* fam = s.machine == Machine::Miata ? miata : s.machine == Machine::V4r ? v4r : s.machine == Machine::S1000rr ? s1000rr : s.machine == Machine::Ca2006 ? ca2006 : lfa;
    constexpr size_t kN = std::size(lfa), kExhaust = 3;
    std::array<Assembly, kN + 3> part;       // the last three: the exhaust once more, behind headers that match each kind of it
    std::mutex m;
    float done = 0.02f;
    bool finished[kN]{};
    std::vector<std::thread> pool;
    if (progress) progress(done, fam[0].text);
    for (size_t k = 0; k < kN; ++k)
        pool.emplace_back([&, k] {
            BuildContext c{s, e, Datums(s), v10::Layout(s), part[k]};
            fam[k].build(c);
            for (Mesh& q : part[k].meshes) if (q.tris() < 60000) optimize(q);
            std::lock_guard<std::mutex> l(m);
            finished[k] = true;
            done += fam[k].share;
            size_t next = 0;
            while (next + 1 < kN && finished[next]) ++next;
            if (progress) progress(done, fam[next].text);
        });
    for (int f = 0; f < 3 && !s.bare; ++f)
        pool.emplace_back([&, f] {
            const v10::ExhaustFit fit = v10::ExhaustFit(f);
            const EngineSpec m = s.fitted(fit, true);
            const auto pipes = matchedPipes(s, e, fit);
            Assembly &all = part[kN + size_t(f)], own;
            BuildContext c{m, *pipes, Datums(m), v10::Layout(m), all};
            fam[kExhaust].build(c);
            static_cast<Routing&>(own) = all;
            for (Part& p : all.parts) if (fits(p.fit, fit, true)) {          // of all the exhausts it drew, only this one hangs on these headers
                Mesh q = std::move(all.meshes[size_t(p.mesh)]);
                if (q.tris() < 60000) optimize(q);
                p.mesh = own.add(std::move(q)); p.fit = Fit(8 << f); own.parts.push_back(std::move(p));
            }
            all = std::move(own);
        });
    for (auto& t : pool) t.join();
    for (Part& p : part[kExhaust].parts) p.fit = Fit(int(p.fit) & 7);
    Assembly a = std::move(part[kExhaust]);               // carries the routing results
    for (int f = 0; f < 3; ++f) a.matched[f] = part[kN + size_t(f)];
    std::vector<Part> parts;
    std::vector<Mesh> meshes;
    std::vector<ChainLoop> chains;
    for (size_t k = 0; k < part.size(); ++k) {
        Assembly& q = k == kExhaust ? a : part[k];
        const int base = int(meshes.size());
        for (Mesh& w : q.meshes) meshes.push_back(std::move(w));
        for (Part& w : q.parts) { w.mesh += base; if (w.anim == Anim::Chain) w.idx += int(chains.size()); parts.push_back(std::move(w)); }
        for (ChainLoop& w : q.chains) chains.push_back(std::move(w));
    }
    a.meshes = std::move(meshes); a.parts = std::move(parts); a.chains = std::move(chains);
    if (progress) progress(1.0f, "Uploading to the graphics card");
    static const char* enclosed[] = {"connecting rod", "piston", "intake valve", "exhaust valve", "intake spring", "exhaust spring", "intake finger", "exhaust finger", "follower pivots", "right intake camshaft", "right exhaust camshaft",
                                     "left intake camshaft", "left exhaust camshaft", "chain inner links", "chain outer links", "chain guide", "flywheel and clutch", "cylinder liners", "valve guides and seats", "spark plugs", "catalyst bricks", "muffler internals",
                                     "bypass flap", "propeller shaft", "throttle plate", "crankshaft", "VTEC intake rocker", "VTEC exhaust rocker", "rocker shafts", "intake camshaft", "exhaust camshaft",
                                     "opening rocker, intake", "opening rocker, exhaust", "closing rocker, intake", "closing rocker, exhaust", "front intake camshaft", "front exhaust camshaft", "rear intake camshaft", "rear exhaust camshaft",
                                     "gearbox gear", "gearbox input shaft", "movable horns", "filter panel", "primary idler", "camshaft caps", "alternator stator", "shift sleeves", "wet clutch, basket", "wet clutch, hub",
                                     "air springs", "follower shafts", "timing gears", "compliant gears", "pump gears", "carbon clutch, basket", "carbon clutch, hub", "bevel gears", "differential", "fuel injectors, overhead"};
    for (Part& p : a.parts) { p.tris = a.meshes[size_t(p.mesh)].tris(); for (const char* n : enclosed) p.hidden |= p.name == n; }
    return a;
}

}  // namespace geo
