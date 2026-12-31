// What both motorcycles are made of, see bike.h
#include "bike.h"
#include "fittings.h"
#include "rotating.h"
#include "../render/renderer.h"

namespace geo {

using gfx::kClipCross;

std::vector<Vec2> spur(int teeth, float m, float phase) {
    const float r = 0.5f * m * float(teeth), pitch = 2 * kPiF / float(teeth);
    std::vector<Vec2> o;
    for (int k = 0; k < teeth; ++k)
        for (const Vec2& q : {Vec2{-0.37f, -1.15f}, Vec2{-0.23f, 0.0f}, Vec2{-0.12f, 0.95f}, Vec2{0.12f, 0.95f}, Vec2{0.23f, 0.0f}, Vec2{0.37f, -1.15f}}) {
            const float g = phase + pitch * (float(k) + q.x), l = r + q.y * m;
            o.push_back({l * std::cos(g), l * std::sin(g)});
        }
    return o;
}

float meshPhase(int na, float pa, int nb, Vec2 a, Vec2 b) {
    const Vec2 ab = b - a;
    const float to = std::atan2(ab.y, ab.x), da = 2 * kPiF / float(na), db = 2 * kPiF / float(nb);
    const float g = (pa - to) / da, f = g - std::floor(g);             // how far past the line of centres the next tooth of A is
    return to + kPiF - (f + 0.5f) * db;
}

Mesh clutchPlate(float ro, float ri, float t, int tabs, bool outside) {
    std::vector<Vec2> o, i;
    const int n = tabs * 4;
    for (int k = 0; k < n; ++k) { const float g = 2 * kPiF * float(k) / float(n), tab = (k / 2) % 2 ? 0.0f : 0.0045f; o.push_back({(ro + (outside ? tab : 0)) * std::cos(g), (ro + (outside ? tab : 0)) * std::sin(g)}); i.push_back({(ri - (outside ? 0 : tab)) * std::cos(g), (ri - (outside ? 0 : tab)) * std::sin(g)}); }
    return extrude(o, t, 0.0002f, {i});
}

void gearPairs(BuildContext& c, Mesh& shaft, const int (&in)[6], const int (&out)[6], const int (&place)[6], Vec3 from, Vec3 to, float x0, float span, float turn, Vec3 explode) {
    const float dist = length(to - from), w = 0.0068f;
    const Vec2 A = yz(from), B = yz(to);
    for (int p = 0; p < 6; ++p) {
        const int g = place[p];
        const float x = x0 + span * float(p) / 5, mod = 2 * dist / float(in[g] + out[g]), pa = std::atan2(B.y - A.y, B.x - A.x);
        shaft.append(extrude(spur(in[g], mod, pa), 2 * w, 0.0005f, {circle(0.0104f, 28)}).paint(kSteel), translate(x - w, 0, 0) * kAlongX);
        std::vector<std::vector<Vec2>> h = {circle(0.0118f, 32)};
        const float rr = 0.5f * mod * float(out[g]);
        if (rr > 0.030f) for (int k = 0; k < 6; ++k) { const float q = 2 * kPiF * float(k) / 6; h.push_back(circle(0.0044f, 18, {0.0205f * std::cos(q), 0.0205f * std::sin(q)})); }
        Mesh m = extrude(spur(out[g], mod, meshPhase(in[g], pa, out[g], A, B)), 2 * w, 0.0005f, h).paint(kDarkSteel).transformed(translate(x - w, 0, 0) * kAlongX);
        m.bind(kFieldLump, channel(lump::kOilGallery));
        Part& q = c.a.part("gearbox gear", std::move(m), gDrive, kClipCross, cSteel);
        q.anim = Anim::ClutchHub; q.ratio = turn * float(in[g]) / float(out[g]); q.rest = translate(to); q.explode = explode; q.onEngine = true;
    }
}

std::vector<Vec2> driveSprocket(float pitch, int teeth, float& pr) {
    std::vector<Vec2> o = sprocket(pitch, teeth, pr);
    for (Vec2& q : o) { const float r = length(q); q = q * ((pr + (r - pr) * 1.9f) / r); }
    return o;
}

void finalDrive(BuildContext& c, Vec3 out, Vec3 rear, float x, float pitch, int small, int big, float side, float turn) {
    float r0, r1;
    driveSprocket(pitch, small, r0);
    const std::vector<Vec2> outline = driveSprocket(pitch, big, r1);
    std::vector<std::vector<Vec2>> h = {circle(0.0400f, 60)};
    for (int k = 0; k < 6; ++k) { const float g = 2 * kPiF * float(k) / 6; h.push_back(circle(0.0190f, 36, {0.0720f * std::cos(g), 0.0720f * std::sin(g)})); }
    Mesh wheel = extrude(outline, 0.0058f, 0.0008f, h).paint(kMachined).transformed(translate(x + 0.0029f, 0, 0) * kToCrank);
    wheel.append(lathe({{0.0150f, 0}, {0.0300f, 0}, {0.0480f, 0.0230f}, {0.0480f, 0.0290f}, {0.0150f, 0.0290f}}, 56).paint(kRedPaint), alignY({x - side * 0.0320f, 0, 0}, {side, 0, 0}));
    for (int k = 0; k < 6; ++k) { const float g = 2 * kPiF * (float(k) + 0.5f) / 6; wheel.append(nut(0.0075f).paint(kSteel), alignY({x + side * 0.0029f, 0.0440f * std::cos(g), 0.0440f * std::sin(g)}, {side, 0, 0})); }
    Part& rs = c.a.part("rear sprocket", std::move(wheel), gDrive, 0); rs.anim = Anim::Output; rs.ratio = turn * float(small) / float(big); rs.rest = translate(rear);
    const Path run = beltRun({{{out.z, out.y}, r0}, {{rear.z, rear.y}, r1}}, x);
    ChainLoop loop;
    std::vector<Vec3> pts = run.p; loop.path = makePath(pts, 0.004f);
    loop.links = int(std::lround(loop.path.len / pitch)); loop.links -= loop.links % 2; loop.pitch = loop.path.len / float(loop.links); loop.teeth = 0; loop.sprocket = -turn * float(small);      // the wheel turns against the path or with it
    for (int o = 0; o < 2; ++o) {
        std::vector<Vec2> pl;
        for (int e = 0; e < 2; ++e) for (int j = 0; j < 9; ++j) { const float g = (e ? 0.5f : -0.5f) * kPiF + kPiF * float(j) / 8; pl.push_back({(e ? -0.5f : 0.5f) * loop.pitch + 0.0072f * std::cos(g), 0.0072f * std::sin(g)}); }
        Mesh k; const float off = o ? 0.0066f : 0.0046f;
        for (int q2 = -1; q2 < 2; q2 += 2) k.append(extrude(pl, 0.0018f, 0.0003f).paint(o ? kBrass : kChain), translate(0, 0, float(q2) * off - 0.0009f));
        if (!o) for (int q2 = -1; q2 < 2; q2 += 2) { k.append(cylinder(0.0051f, 0.0070f, 18, 0.0003f).paint(kSteel), translate(float(q2) * loop.pitch * 0.5f, 0, 0) * alignY({0, 0, -0.0035f}, {0, 0, 1})); k.append(cylinder(0.0025f, 0.0172f, 12, 0.0002f).paint(kSteel), translate(float(q2) * loop.pitch * 0.5f, 0, 0) * alignY({0, 0, -0.0086f}, {0, 0, 1})); }
        Part& p = c.a.part(o ? "drive chain outer links" : "drive chain inner links", std::move(k), gDrive, gfx::kNoShadow);
        p.anim = Anim::Chain; p.idx = 0; p.sub = o; p.count = loop.links / 2;
    }
    c.a.chains.push_back(std::move(loop));
}

void bikeRadiator(BuildContext& c, const Xform& f, const Xform& g, Vec3 inlet, Vec3 outlet, Vec3 ahead) {
    Assembly& a = c.a;
    const float W = float(c.s.radWidth), H = float(c.s.radHeight), T = float(c.s.radDepth);
    const Vec3 low = Vec3{0, -0.06f, 0} + ahead * 0.24f;
    Part& p = a.part("radiator core", coreMesh(W, H, T), gCooling, 0);
    p.rest = f; p.idx = 1; p.explode = ahead * 0.24f;
    Sdf q(kMachined, kMachined);
    for (int e = -1; e < 2; e += 2) { q.box(Sdf::Add, translate(float(e) * (W * 0.5f + 0.0140f), 0, 0), {0.0150f, H * 0.5f + 0.0050f, T * 0.5f + 0.0050f}, 0.010f); q.box(Sdf::Add, translate(0, float(e) * (H * 0.5f + 0.0030f), 0), {W * 0.5f, 0.0030f, T * 0.5f + 0.0020f}, 0.001f); }
    for (const Vec3& e : {inlet, outlet}) q.cyl(Sdf::Add, {e.x, e.y, 0}, e, 0.0130f, 0.001f, 0.005f);
    q.cyl(Sdf::Add, {-W * 0.5f - 0.0140f, H * 0.5f, 0}, {-W * 0.5f - 0.0140f, H * 0.5f + 0.0200f, 0}, 0.0140f, 0.001f, 0.004f);
    Mesh tk = meshSdf(q, {0.0021f, 0.00012f}); tk.bind(kFieldLump, channel(lump::kRadOut));
    tk.append(lathe({{0, 0}, {0.0210f, 0}, {0.0220f, 0.002f}, {0.0220f, 0.0090f}, {0.0170f, 0.0125f}, {0, 0.0130f}}, 32).paint(kStainless), translate(-W * 0.5f - 0.0140f, H * 0.5f + 0.0190f, 0));
    a.part("radiator tanks", std::move(tk), gCooling, 0).rest = f; a.parts.back().explode = ahead * 0.24f;
    const float fr = std::min(0.0880f, H * 0.5f - 0.028f);
    for (int e = -1; e < 2; e += 2) {
        const float x0 = float(e) * W * 0.25f;
        Sdf sh(kPlastic, kPlastic);
        sh.cyl(Sdf::Add, {x0, 0, -T * 0.5f - 0.0360f}, {x0, 0, -T * 0.5f - 0.0015f}, fr + 0.0070f, 0.002f);
        sh.cyl(Sdf::Sub, {x0, 0, -T * 0.5f - 0.06f}, {x0, 0, -T * 0.5f + 0.02f}, fr + 0.0035f);
        for (int j = 0; j < 4; ++j) { const float g = kPiF / 2 * float(j) + 0.4f; sh.capsule(Sdf::Add, {x0 + 0.02f * std::cos(g), 0.02f * std::sin(g), -T * 0.5f - 0.0330f}, {x0 + (fr + 0.005f) * std::cos(g + 0.2f), (fr + 0.005f) * std::sin(g + 0.2f), -T * 0.5f - 0.0330f}, 0.0034f, 0.0030f, 0.004f); }
        sh.cyl(Sdf::Add, {x0, 0, -T * 0.5f - 0.0460f}, {x0, 0, -T * 0.5f - 0.0290f}, 0.0280f, 0.003f, 0.004f);
        a.part("fan shroud", meshSdf(sh, {0.0020f, 0.00013f, 28, 0.0009f, false}), gCooling, 0).rest = f; a.parts.back().explode = ahead * 0.16f;
        Part& fn = a.part("cooling fan", fanMesh(0.10f), gCooling, 0);
        for (auto& v : a.meshes.back().v) v.p = v.p * (fr / 0.1015f);
        fn.anim = Anim::Fan; fn.idx = 0; fn.rest = f * translate(x0, 0, -T * 0.5f - 0.0170f) * Xform{{1, 0, 0}, {0, 0, -1}, {0, 1, 0}, {}}; fn.explode = ahead * 0.10f;
    }
    Part& o = a.part("oil cooler core", coreMesh(0.250f, 0.105f, 0.030f), gOil, 0);
    o.rest = g; o.idx = 3; o.explode = low;
    Mesh t;
    for (int e = -1; e < 2; e += 2) { t.append(box({0.0110f, 0.0570f, 0.0180f}, 0.006f).paint(kMachined), translate(float(e) * 0.1350f, 0, 0)); t.append(cylinder(0.0085f, 0.0260f, 24, 0.001f).paint(kMachined), alignY({float(e) * 0.1350f, 0.0350f, -0.0160f}, {0, 0, -1})); }
    t.bind(kFieldLump, channel(lump::kOilReturn));
    a.part("oil cooler tanks", std::move(t), gOil, 0).rest = g; a.parts.back().explode = low;
}

Mesh bead(float r, float t) { return ring(r + 0.0002f, t, 40, 8).paint(kStainless); }

Mesh mergeTwo(Vec3 p, Vec3 q, float rIn, Vec3 hub, Vec3 ax, float rOut, float len, float wall) {
    Sdf f(kStainless, kStainless);
    const auto bundle = [&](Sdf::Mode m, float in) {
        f.begin();
        for (const Vec3& e : {p, q}) f.capsule(Sdf::Add, e - ax * (in > 0 ? 0.02f : 0.0f), hub + ax * (len * 0.80f) + (e - hub) * 0.14f, rIn + 0.0006f - in, rOut * 0.90f - in, in > 0 ? 0.0f : 0.007f);
        f.capsule(Sdf::Add, hub + ax * (len * 0.62f), hub + ax * (len + 0.03f), rOut + 0.0026f - in, rOut + 0.0002f - in, 0.010f);
        f.end(m);
    };
    bundle(Sdf::Add, 0);
    const Vec3 apart = normalize(q - p);
    const float gap = 0.5f * length(q - p), R = rIn + 0.0020f;
    std::vector<Vec2> rim;
    for (int k = 0; k <= 20; ++k) { const float g = -kPiF / 2 + kPiF * float(k) / 20; rim.push_back({gap + R * std::cos(g), R * std::sin(g)}); }
    for (int k = 0; k <= 20; ++k) { const float g = kPiF / 2 + kPiF * float(k) / 20; rim.push_back({-gap + R * std::cos(g), R * std::sin(g)}); }
    f.prism(Sdf::Add, Xform{apart, cross(ax, apart), ax, hub + ax * 0.006f}, rim, 0.014f, 0.0015f, 0.006f);      // a collar around both, solid between them
    bundle(Sdf::Sub, wall);
    f.half(Sdf::And, -ax, -dot(ax, hub)).half(Sdf::And, ax, dot(ax, hub) + len);
    Mesh m = meshSdf(f, {0.0015f, 0.00010f, 28, 0.0009f, false});
    for (auto& v : m.v) v.u = dot(v.p - hub, ax);
    return m;
}

}  // namespace geo
