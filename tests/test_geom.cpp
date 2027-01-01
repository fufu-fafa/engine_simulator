// Mesh toolkit checks: closed surfaces, correct volumes, outward normals.
#include <chrono>
#include <cstdio>
#include <map>
#include "../src/geom/ca2006.h"
#include "../src/geom/v4r.h"
using namespace geo;
static int fails = 0;

static void check(const char* name, const Mesh& m, double want, double tol) {
    // Volume by the divergence theorem, and every directed edge matched by its opposite (positions, not indices)
    double vol = 0; long flipped = 0;
    std::map<std::array<long, 6>, int> e;
    auto key = [](Vec3 p) { return std::array<long, 3>{std::lround(p.x * 2e6), std::lround(p.y * 2e6), std::lround(p.z * 2e6)}; };
    for (size_t k = 0; k + 2 < m.i.size(); k += 3) {
        const Vertex &a = m.v[m.i[k]], &b = m.v[m.i[k + 1]], &c = m.v[m.i[k + 2]];
        vol += dot(a.p, cross(b.p, c.p)) / 6.0;
        const Vec3 fn = cross(b.p - a.p, c.p - a.p);
        if (length(fn) > 1e-10f && dot(fn, a.n + b.n + c.n) < 0) ++flipped;
        const Vertex* v[3] = {&a, &b, &c};
        for (int j = 0; j < 3; ++j) { const auto p = key(v[j]->p), q = key(v[(j + 1) % 3]->p); if (p == q) continue; ++e[{p[0], p[1], p[2], q[0], q[1], q[2]}]; --e[{q[0], q[1], q[2], p[0], p[1], p[2]}]; }
    }
    long open = 0;
    for (auto& q : e) if (q.second > 0) ++open;
    const bool ok = std::fabs(vol / want - 1) < tol && !open && flipped * 500 <= long(m.tris());
    if (!ok) ++fails;
    std::printf("  %s %-34s volume %.5g (exact %.5g)  open edges %ld  flipped %ld  %zu triangles\n", ok ? "PASS" : "FAIL", name, vol, want, open, flipped, m.tris());
}

// Smallest and largest distance between the closing rockers' pads and the lobes they ride on, over a whole turn, mm
static void padGap(const v10::EngineSpec& s, float& lo, float& hi) {
    const Datums d(s);
    lo = 1e9f; hi = -1e9f;
    for (int b = 0; b < 2; ++b) for (int e = 0; e < 2; ++e) {
        const v10::CamProfile cam(e ? s.exhaust : s.intake);
        const Xform k = d.bankMirror(b);
        const float turn = V4rLines::chainDrives(b, e) ? 1.0f : -1.0f, at = 1.234f;
        const std::vector<Vec2> o = closingOutline(d, cam, e, k, at, turn);
        const Datums::Valve v = d.valve(e ? 2 : 0);
        for (int n = 0; n < 720; ++n) {
            const float a = 2 * kPiF * float(n) / 720; double y, dy;
            cam.eval(2 * v10::wrapSym(a - at, 2 * v10::kPi), y, dy);
            const float g = d.closerAngle(float(y)), c = std::cos(g), q = std::sin(g);
            const Vec3 pad = rotX(turn * a).dir(k.dir(d.closerPivot(v) + v.axis * (d.closer.padY * c - d.closer.padZ * q) + v.out * (d.closer.padY * q + d.closer.padZ * c) - v.cam));
            const Vec2 p{pad.y, pad.z};
            float near = 1e9f; bool in = false;
            for (size_t i = 0, j = o.size() - 1; i < o.size(); j = i++) {
                const Vec2 edge = o[j] - o[i], w = p - o[i];
                near = std::min(near, length(w - edge * clampf(dot(w, edge) / dot(edge, edge), 0, 1)));
                if ((o[i].y > p.y) != (o[j].y > p.y) && p.x < (o[j].x - o[i].x) * (p.y - o[i].y) / (o[j].y - o[i].y) + o[i].x) in = !in;
            }
            const float gap = ((in ? -near : near) - d.closer.padR) * 1e3f;
            lo = std::min(lo, gap); hi = std::max(hi, gap);
        }
    }
}

int main(int argc, char** argv) {          // lfa, miata, v4r, s1000rr or ca2006: only the mesh toolkit and that machine
    const std::string only = argc > 1 ? argv[1] : "";
    const float r = 0.04f, h = 0.1f;
    check("cylinder", cylinder(r, h, 96), kPiF * r * r * h, 0.01);
    check("tube", tube(r, 0.03f, h, 96), kPiF * (r * r - 0.0009) * h, 0.02);
    check("box", box({0.03f, 0.02f, 0.05f}, 0.0005f), 0.06 * 0.04 * 0.1, 0.01);
    check("sphere", sphere(r, 96), 4.0 / 3 * kPiF * r * r * r, 0.01);
    check("torus", ring(0.05f, 0.01f, 96, 48), 2 * kPiF * kPiF * 0.05 * 1e-4, 0.01);
    {
        std::vector<Vec2> o = {{-0.05f, -0.03f}, {0.05f, -0.03f}, {0.05f, 0.03f}, {-0.05f, 0.03f}}, a, b;
        for (int k = 0; k < 40; ++k) { const float t = 2 * kPiF * float(k) / 40; a.push_back({-0.02f + 0.012f * std::cos(t), 0.012f * std::sin(t)}); b.push_back({0.025f + 0.01f * std::cos(t), 0.005f + 0.01f * std::sin(t)}); }
        check("extrusion with two holes", extrude(o, 0.01f, 0, {a, b}), (0.006 - kPiF * (1.44e-4 + 1e-4)) * 0.01, 0.005);
    }
    const Path p = bentTube({{0, 0, 0}, {0.3f, 0, 0}, {0.3f, 0.25f, 0.1f}, {0.5f, 0.3f, 0.3f}}, 0.06f);
    check("bent hollow pipe", sweep(p, [](float) { return 0.02f; }, 0.0015f, 48), kPiF * (4e-4 - 0.0185 * 0.0185) * p.len, 0.02);
    check("coil spring", helix(0.012f, 0.0018f, 0.04f, 6, 16, 64), kPiF * 0.0018 * 0.0018 * 6 * std::hypot(2 * kPiF * 0.012, 0.04 / 6), 0.03);
    const auto t0 = std::chrono::steady_clock::now();
    Sdf s;
    s.box(Sdf::Add, {}, {0.06f, 0.04f, 0.05f});
    for (int k = -1; k < 2; k += 2) s.cyl(Sdf::Sub, translate(0.025f * float(k), 0, 0), 0.018f, 0.1f);
    const Mesh m = meshSdf(s, {0.002f, 0.00008f});
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    check("dual contoured block with two bores", m, 0.12 * 0.08 * 0.1 - 2 * kPiF * 0.018 * 0.018 * 0.08, 0.005);
    int cut = 0; for (auto& v : m.v) cut += v.mat == kMachined;
    std::printf("  meshed in %.0f ms, %d of %zu vertices machined\n", ms, cut, m.v.size());
    {   // The generated machines: equal-length manifolds, clear routing, and a different engine from the same code
        auto req = [](const char* n, bool ok, double v, const char* u) { if (!ok) ++fails; std::printf("  %s %-44s %.4g %s\n", ok ? "PASS" : "FAIL", n, v, u); };
        const char* title[11] = {"Generated engine", "Generated variant: 90 degrees, 92 x 75.2 mm, 660 mm primaries", "Miata", "Miata, variant: 90 x 106 mm, header 520 + 480 mm, runners 200 mm, plenum 1.6 litres", "Miata, variant: 84 x 80 mm, header 420 + 345 mm, runners 330 mm, plenum 5 litres",
                                "Panigale V4 R", "Panigale V4 R, variant: 80 x 53.5 mm, header 425 + 465 mm, horns 70 mm",
                                "S 1000 RR", "S 1000 RR, variant: 78 x 54 mm, header 425 + 320 mm, funnels 60 mm",
                                "CA2006", "CA2006, variant: 95 x 42 mm, headers 530 mm, trumpets 80 mm"};
        for (int variant = 0; variant < 11; ++variant) {
            const bool f1 = variant > 8, bmw = variant > 6 && !f1, bike = variant > 4 && !f1, miata = variant > 1 && !bike && !f1;
            if (!only.empty() && only != (f1 ? "ca2006" : bmw ? "s1000rr" : bike ? "v4r" : miata ? "miata" : "lfa")) continue;
            v10::EngineSpec sp = f1 ? v10::cosworthCA2006() : bmw ? v10::bmwS1000RR() : bike ? v10::panigaleV4R() : miata ? v10::miataK24() : v10::EngineSpec{};
            if (variant == 1) { sp.bankAngle = 90; sp.bore = 0.092; sp.stroke = 0.0752; sp.borePitch = 0.101; sp.primaryLen = 0.66; }
            if (variant == 3) { sp.bore = 0.090; sp.stroke = 0.106; sp.borePitch = 0.095; sp.primaryLen = 0.52; sp.secondaryLen = 0.48; sp.trumpetLen = 0.20; sp.plenumVol = 0.0016; }
            if (variant == 4) { sp.bore = 0.084; sp.stroke = 0.080; sp.primaryLen = 0.42; sp.secondaryLen = 0.345; sp.trumpetLen = 0.33; sp.plenumVol = 0.0050; }
            if (variant == 6) { sp.bore = 0.080; sp.stroke = 0.0535; sp.primaryLen = 0.425; sp.secondaryLen = 0.465; sp.hornLen = 0.070; }
            if (variant == 8) { sp.bore = 0.078; sp.stroke = 0.054; sp.primaryLen = 0.425; sp.secondaryLen = 0.32; sp.hornLen = 0.060; }
            if (variant == 10) { sp.bore = 0.095; sp.stroke = 0.042; sp.primaryLen = 0.53; sp.trumpetLen = 0.080; }
            std::printf("%s\n", title[variant]);
            auto e = std::make_unique<v10::Engine>(sp);
            const auto a0 = std::chrono::steady_clock::now();
            const Assembly a = buildAssembly(sp, *e);
            const double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - a0).count();
            for (int set = 0; set < (sp.bare ? 1 : 4); ++set) {         // the headers it was sold with, then those made to match each exhaust
                static const char* const whose[4] = {"", "Headers for the stock exhaust", "Headers for the racing exhaust", "Headers for straight pipes"};
                const v10::EngineSpec q = set ? sp.fitted(v10::ExhaustFit(set - 1), true) : sp;
                const Routing& r = set ? a.matched[set - 1] : a;
                if (set) std::printf(" %s, %.0f x %.1f mm\n", whose[set], q.primaryLen * 1e3, q.primaryDia * 1e3);
                float lo = 1e9f, hi = 0;
                for (int i = 0; i < q.cylinders; ++i) { lo = std::min(lo, r.headerLen[i]); hi = std::max(hi, r.headerLen[i]); }
                req(f1 ? "spread between the eight primaries" : miata || bike ? "spread between the four primaries" : "spread between the ten primaries", hi - lo < 0.004f, (hi - lo) * 1e3, "mm");
                req("mean developed length against the solver", std::fabs(0.5f * (lo + hi) - float(q.primaryLen)) < 0.004f, 0.5 * (lo + hi) * 1e3, "mm");
                if (miata || bike) req(bike ? "length of either secondary against the solver" : "mean length of the secondaries against the solver", std::fabs(r.secondaryLen - float(q.secondaryLen)) < 0.004f, r.secondaryLen * 1e3, "mm");
                req("clearance between tubes", r.headerGap > (bike ? 0.0f : -0.004f), r.headerGap * 1e3, "mm");
                req("exhaust pipe length against the solver", std::fabs(r.pipeLen - float(q.pipeLen)) < 0.004f, r.pipeLen * 1e3, "mm");
                const double tail = miata || f1 ? q.tipLen : q.throughLen + q.openTailLen;
                req(miata || f1 ? "tailpipe against the solver" : "straight pipe's tail against the solver", std::fabs(r.openTail - float(tail)) < 0.004f, r.openTail * 1e3, "mm");
                if (!miata && !f1) req("racing exhaust, last pipe against the solver", std::fabs(r.raceTail - float(q.race.tailLen + (q.race.linkLen > 0 ? 0 : q.throughLen))) < 0.004f, r.raceTail * 1e3, "mm");
                if (q.race.linkLen > 0) req("  and the pipe up to its fork", std::fabs(r.raceLink - float(q.throughLen + q.race.linkLen)) < 0.004f, r.raceLink * 1e3, "mm");
                if (bike || f1) { req("exhaust tubes: tightest bend, in tube radii", r.bendMargin > 1.15f, r.bendMargin, ""); req("  and least room between stretches of one tube", r.selfGap > 0, r.selfGap * 1e3, "mm"); }
            }
            {   // Every exhaust is complete: each has parts of its own, and where its gas comes out there is the end of a pipe
                const v10::Layout lay(sp);
                for (bool matched : {false, true}) for (v10::ExhaustFit f : {v10::ExhaustFit::Stock, v10::ExhaustFit::Race, v10::ExhaustFit::Straight}) {
                    if (sp.bare && (matched || f != v10::ExhaustFit::Stock)) continue;        // it has only one
                    static const char* name[3] = {"outlets of the stock exhaust, from its pipes", "outlets of the racing exhaust, from its pipes", "outlets of the straight pipes, from them"};
                    const v10::EngineSpec q = sp.fitted(f, matched);
                    float off = 0; int own = 0;
                    for (const Part& p : a.parts) own += p.fit != Fit::Always && fits(p.fit, f, matched);
                    for (int k = 0; k < q.outlets(); ++k) {       // the rim, half a pipe away from its middle all round
                        const Vec3 at = v3(lay.outlet(k, f)); Vec3 mean; float n = 0;
                        for (const Part& p : a.parts) if (p.group == gExhaust && !p.hidden && fits(p.fit, f, matched)) for (const Vertex& v : a.meshes[size_t(p.mesh)].v) if (const Vec3 w = p.rest.point(v.p); length(w - at) < 0.055f && std::fabs(dot(w - at, normalize(v3(lay.out)))) < 0.006f) { mean += w; n += 1; }
                        off = std::max(off, n > 20 ? length(mean / n - at) : 1.0f);
                    }
                    req(sp.bare ? "outlets of its only exhaust, from its pipes" : name[int(f)], (sp.bare || own > 0) && off < 0.008f, off * 1e3, "mm");
                }
            }
            size_t nan = 0, empty = 0;
            for (const Mesh& q : a.meshes) { empty += q.i.empty(); for (const Vertex& v : q.v) nan += !(std::fabs(v.p.x) < 50 && std::fabs(v.p.y) < 50 && std::fabs(v.p.z) < 50); }
            req("parts generated", a.parts.size() > (miata || bike ? 80 : 100) && !empty, double(a.parts.size()), "");
            req("invalid vertices", nan == 0, double(nan), "");
            if (miata) {                           // from the gearbox to the rear wheels: an unbroken, visible line of shafts
                const v10::Layout lay(sp); float front = -1e9f, back = 1e9f, axle = 0;
                for (const Part& q : a.parts) {
                    if (q.anim == Anim::HalfShaft) axle = std::max(axle, std::fabs(q.rest.T.x - float(lay.rearDiff.x)));
                    if (q.anim == Anim::Propeller && !q.hidden) for (const Vertex& v : a.meshes[size_t(q.mesh)].v) { const float x = q.rest.point(v.p).x; front = std::max(front, x); back = std::min(back, x); }
                }
                req("drive shafts off the rear axle by", axle < 0.001f, axle * 1e3, "mm");
                req("propeller shaft in sight, short of the gearbox by", std::fabs(front - float(lay.transaxle.x)) < 0.005f, (front - lay.transaxle.x) * 1e3, "mm");
                req("  and of the rear axle by", back - lay.rearDiff.x < 0.22f, (back - lay.rearDiff.x) * 1e3, "mm");
            }
            if (f1) {                              // what is published of its size, and gears that agree with the solver
                using L = Ca2006Lines; const Datums d(sp); const L g(d);
                float lowest = 0, off = 0, front = -1e9f, back = 1e9f, side = 0;
                for (const Part& q : a.parts) if (q.group == gBlock || q.group == gFront || q.group == gHeads || q.group == gCovers) for (const Vertex& v : a.meshes[size_t(q.mesh)].v) {
                    const Vec3 w = q.rest.point(v.p);
                    if (q.name == "sump") lowest = std::min(lowest, w.y);
                    if (q.name == "cylinder block" || q.name == "timing gear case") { front = std::max(front, w.x); back = std::min(back, w.x); side = std::max(side, std::fabs(w.z)); }
                }
                req("floor of the sump under the crank's axis (58 or more)", lowest < -0.0575f && lowest > -0.0630f, -lowest * 1e3, "mm");
                req("block and gear case, length (display engine: 630 overall)", front - back > 0.45f && front - back < 0.63f, (front - back) * 1e3, "mm");
                req("bores apart by (106.5 in the rules)", std::fabs(d.pitch - 0.1065f) < 1e-5f, d.pitch * 1e3, "mm");
                const auto apart = [&](Vec3 p, Vec3 q, int a, int b) { off = std::max(off, std::fabs(std::hypot(p.y - q.y, p.z - q.z) - 0.5f * g.module * float(a + b))); };
                for (int b = 0; b < 2; ++b) { apart({}, g.pair[b], L::kCrank, L::kBig); apart(g.pair[b], g.idler[b], L::kSmall, L::kIdler); for (int e = 0; e < 2; ++e) apart(g.idler[b], g.cam[b][e], L::kIdler, L::kCam); apart({}, g.pumpIdler[b], L::kNose, L::kPumpIdler); apart(g.pumpIdler[b], g.pump[b], L::kPumpIdler, L::kPump); }
                req("timing gears: axes out of mesh by at most", off < 2e-5f, off * 1e3, "mm");
                double wrong = std::fabs(double(L::kCrown) / L::kBevel * L::kAxle / L::kDrop / sp.finalDrive - 1);
                for (int k = 0; k < sp.gearCount; ++k) wrong = std::max(wrong, std::fabs(double(L::kGearOut[k]) / L::kGearIn[k] / sp.gears[k] - 1));
                req("gearbox: teeth against the solver's ratios", wrong < 1e-9, wrong * 100, "%");
            }
            // Every part must be a closed surface: capped sections and glass views rely on it
            std::vector<long> open(a.parts.size(), 0);
            parallelFor(int(a.parts.size()), [&](int k) {
                const Mesh& q = a.meshes[size_t(a.parts[size_t(k)].mesh)];
                std::map<std::array<long, 6>, int> ed;
                auto key = [](Vec3 p) { return std::array<long, 3>{std::lround(p.x * 4e6), std::lround(p.y * 4e6), std::lround(p.z * 4e6)}; };
                for (size_t t = 0; t + 2 < q.i.size(); t += 3) for (size_t j = 0; j < 3; ++j) { const auto u = key(q.v[q.i[t + j]].p), w = key(q.v[q.i[t + (j + 1) % 3]].p); if (u == w) continue; ++ed[{u[0], u[1], u[2], w[0], w[1], w[2]}]; --ed[{w[0], w[1], w[2], u[0], u[1], u[2]}]; }
                for (auto& x : ed) open[size_t(k)] += x.second > 0;
            });
            long worst = 0; const char* who = "";
            for (size_t k = 0; k < a.parts.size(); ++k) if (a.parts[k].group != gFloor && open[k] > worst) { worst = open[k]; who = a.parts[k].name.c_str(); }
            req("open edges in the worst part (8 or fewer)", worst <= 8, double(worst), who);
            if (bike && !bmw) { float gap, far; padGap(sp, gap, far); req("closing rockers clear their lobes by at least", gap > 0.05f, gap, "mm"); req("  and stay in touch with them, never further than", far < 0.20f, far, "mm"); }
            std::printf("  built in %.1f s, %.2f M triangles\n", sec, double(a.tris()) * 1e-6);
        }
    }
    std::printf(fails ? "\n%d FAILED\n" : "\nAll geometry tests passed\n", fails);
    return fails ? 1 : 0;
}
