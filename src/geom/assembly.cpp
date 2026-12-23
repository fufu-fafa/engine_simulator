#include "assembly.h"
#include <array>
#include <iterator>
#include <mutex>
#include <thread>

namespace geo {

Datums::Datums(const EngineSpec& s) {
    a = float(0.5 * s.bankAngle * v10::kDeg); B = float(s.bore); R = float(s.crankR()); L = float(s.rodLength);
    pitch = float(s.borePitch); stag = float(s.rodWidth); deck = float(s.deckHeight());
    half = 2 * pitch + 0.5f * stag + 0.5f * B + 0.011f;
    inAng = float(s.intakeAngle * v10::kDeg); exAng = float(s.exhaustAngle * v10::kDeg);
    ratio = finger / (finger - padOff);
    const float k = B / 0.088f;
    roof *= k;
    inFlange = {0, deck + 0.037f, -0.079f * (0.4f + 0.6f * k)}; inDir = normalize({0, std::sin(0.21f), -std::cos(0.21f)});
    exFlange = {0, deck + 0.038f, 0.078f * (0.4f + 0.6f * k)}; exDir = normalize({0, -std::sin(0.175f), std::cos(0.175f)});
    frontX = half + 0.004f; rearX = -half - 0.004f;
}

Xform Datums::bank(int b) const {
    const float c = std::cos(a), q = std::sin(a);
    if (!b) return {{1, 0, 0}, {0, c, q}, {0, -q, c}, {}};
    return {{-1, 0, 0}, {0, c, -q}, {0, -q, -c}, {}};
}
Xform Datums::bankMirror(int b) const {
    const float c = std::cos(a), q = std::sin(a);
    if (!b) return {{1, 0, 0}, {0, c, q}, {0, -q, c}, {}};
    return {{1, 0, 0}, {0, c, -q}, {0, -q, -c}, {}};
}

Datums::Valve Datums::valve(int k) const {
    const bool in = k < 2;
    const float sx = k & 1 ? -1.0f : 1.0f, q = B / 0.088f, ang = in ? inAng : exAng, w = in ? -0.0168f * q : 0.0205f * q, x = sx * (in ? 0.0190f : 0.0165f) * q;
    Valve v;
    v.axis = {0, std::cos(ang), in ? -std::sin(ang) : std::sin(ang)};
    v.seat = {x, deck + roof - std::fabs(w - 0.002f) * std::tan(ang), w};
    v.tip = v.seat + v.axis * stemLen;
    v.out = in ? Vec3{0, -std::sin(ang), -std::cos(ang)} : Vec3{0, -std::sin(ang), std::cos(ang)};
    v.pivot = v.tip + v.out * finger - v.axis * 0.001f;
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

Assembly buildAssembly(const EngineSpec& s, const v10::Engine& e, const std::function<void(float, const char*)>& progress) {
    // The part families do not depend on each other, so each is generated on its own thread and merged in order.
    struct Family { void (*build)(BuildContext&); const char* text; float share; };
    static const Family fam[] = {{buildBlock, "Casting the block and cylinder heads", 0.36f}, {buildRotating, "Forging the crankshaft, rods and pistons", 0.18f}, {buildIntake, "Moulding the intake", 0.16f},
                                 {buildExhaust, "Bending the equal-length manifolds", 0.14f}, {buildSystems, "Plumbing coolant and oil", 0.12f}};
    constexpr size_t kN = std::size(fam);
    std::array<Assembly, kN> part;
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
    for (auto& t : pool) t.join();
    Assembly a = std::move(part[3]);                      // carries the routing results
    std::vector<Part> parts;
    std::vector<Mesh> meshes;
    std::vector<ChainLoop> chains;
    for (size_t k = 0; k < kN; ++k) {
        Assembly& q = k == 3 ? a : part[k];
        const int base = int(meshes.size());
        for (Mesh& w : q.meshes) meshes.push_back(std::move(w));
        for (Part& w : q.parts) { w.mesh += base; parts.push_back(std::move(w)); }
        for (ChainLoop& w : q.chains) chains.push_back(std::move(w));
    }
    a.meshes = std::move(meshes); a.parts = std::move(parts); a.chains = std::move(chains);
    if (progress) progress(1.0f, "Uploading to the graphics card");
    static const char* enclosed[] = {"connecting rod", "piston", "intake valve", "exhaust valve", "intake spring", "exhaust spring", "intake finger", "exhaust finger", "follower pivots", "right intake camshaft", "right exhaust camshaft",
                                     "left intake camshaft", "left exhaust camshaft", "chain inner links", "chain outer links", "chain guide", "flywheel and clutch", "cylinder liners", "valve guides and seats", "spark plugs", "catalyst bricks", "muffler internals",
                                     "bypass flap", "propeller shaft", "throttle plate", "crankshaft"};
    for (Part& p : a.parts) { p.tris = a.meshes[size_t(p.mesh)].tris(); for (const char* n : enclosed) p.hidden |= p.name == n; }
    return a;
}

}  // namespace geo
