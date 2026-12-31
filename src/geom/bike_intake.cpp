// Intake of both motorcycles: four throttle bodies, in the Panigale's vee or in a row behind the BMW's head, short fixed
// trumpets with a movable horn above each, the air box around them, its filter, and two ram ducts from the nose. The Ducati has
// two injectors for every cylinder, one on either side of the plate, the BMW one. Everything is laid out in the Ducati's
// coordinates, X to the left of the bike and Z ahead, and turned about for the BMW at the end.
#include "fittings.h"
#include "../render/renderer.h"

namespace geo {

using gfx::kCasing;
using gfx::kClip;
using gfx::kClipCross;

namespace {

constexpr float kInHead = 0.062f;               // of the port's length
struct Runner { Vec3 at, dir; float out, plate, mouth, horn; Vec3 p(float s) const { return at + dir * s; } };      // straight up from the head; distances from the flange; out: the side its injectors are on, 1 ahead

Runner runner(const BuildContext& c, int i) {
    const Xform q = c.d.cyl(i);
    Runner r;
    r.at = q.point(c.d.inFlange); r.dir = q.dir(c.d.inDir);
    if (c.d.turned) { r.at = {-r.at.x, r.at.y, -r.at.z}; r.dir = {-r.dir.x, r.dir.y, -r.dir.z}; }
    r.out = c.d.turned || i % 2 ? -1.0f : 1.0f;
    r.plate = std::max(0.040f, float(c.s.portLen) - kInHead); r.mouth = r.plate + float(c.s.trumpetLen); r.horn = r.mouth + float(c.s.hornLen);
    return r;
}

Mesh bodyMesh(float ri) {                       // bore along +Y, plate shaft along X, plate at y = 0
    Sdf f(kCastAlu, kMachined);
    const float ro = ri + 0.0040f;
    f.cyl(Sdf::Add, {0, -0.0200f, 0}, {0, 0.0300f, 0}, ro, 0.001f);
    f.cyl(Sdf::Add, {0, 0.0250f, 0}, {0, 0.0300f, 0}, ro + 0.0050f, 0.001f, 0.003f);
    f.cyl(Sdf::Add, {-ri - 0.0125f, 0, 0}, {ri + 0.0125f, 0, 0}, 0.0078f, 0.0015f, 0.005f);
    f.cyl(Sdf::Sub, {0, -0.03f, 0}, {0, 0.04f, 0}, ri);
    f.cyl(Sdf::Sub, {-0.06f, 0, 0}, {0.06f, 0, 0}, 0.0040f);
    return meshSdf(f, {0.0014f, 0.00007f});
}

struct Box { float y0, ys, y1, x, z0, z1, zf; };                 // floor, joint, roof; half width; rear, filter, front

Mesh boxMesh(const Box& b, bool upper, const std::vector<Runner>& run, float rm, float rd, const Vec3* duct) {
    const Mat skin = upper ? kCarbon : kPlastic;
    Sdf f(skin, skin);
    const auto body = [&](Sdf::Mode m, float in) {
        f.begin();
        f.box(Sdf::Add, translate(0, 0.5f * (b.y0 + b.y1), 0.5f * (b.z0 + b.zf)), {b.x - in, 0.5f * (b.y1 - b.y0) - in, 0.5f * (b.zf - b.z0) - in}, 0.038f - in);
        f.box(Sdf::Add, translate(0, b.ys + 0.004f, 0.5f * (b.zf - 0.04f + b.z1)), {0.80f * b.x - in, 0.0560f - in, 0.5f * (b.z1 - b.zf + 0.04f) - in}, 0.024f - in, 0.020f);
        f.end(m).finish(skin);
    };
    body(Sdf::Add, 0);
    if (upper) for (int k = -2; k <= 2; ++k) f.capsule(Sdf::Add, {float(k) * 0.052f, b.y1 - 0.0010f, b.z0 + 0.045f}, {float(k) * 0.052f, b.y1 - 0.0010f, b.zf - 0.045f}, 0.0040f, 0.0040f, 0.008f);
    f.box(Sdf::Add, translate(0, b.ys, 0.5f * (b.z0 + b.zf)), {b.x + 0.0060f, 0.0042f, 0.5f * (b.zf - b.z0) + 0.0060f}, 0.0030f, 0.002f);
    for (int k = 0; k < 2; ++k) f.cyl(Sdf::Add, duct[k] + Vec3{0, 0, -0.030f}, duct[k] + Vec3{0, 0, 0.014f}, rd + 0.0045f, 0.001f, 0.006f);
    body(Sdf::Sub, 0.0036f);
    for (int k = 0; k < 2; ++k) f.cyl(Sdf::Sub, duct[k] + Vec3{0, 0, -0.05f}, duct[k] + Vec3{0, 0, 0.03f}, rd);
    if (!upper) for (const Runner& r : run) f.cyl(Sdf::Sub, r.p(r.plate + 0.01f), r.p(r.horn), rm + 0.0045f);
    f.half(Sdf::And, {0, upper ? -1.0f : 1.0f, 0}, upper ? -(b.ys + 0.0004f) : b.ys - 0.0004f);
    return meshSdf(f, {0.0022f, 0.00012f, 28, 0.0009f, false});
}

}  // namespace

void buildBikeIntake(BuildContext& c) {
    const Datums& d = c.d;
    const bool bmw = d.turned;
    const size_t before = c.a.parts.size();
    const v10::EngineSpec& s = c.s;
    Assembly& a = c.a;
    const float rt = 0.5f * float(s.throttleDia), rp = 0.5f * float(s.portDia), rm = 0.5f * float(s.trumpetDia), rd = 0.5f * float(s.snorkelDia);
    std::vector<Runner> run;
    for (int i = 0; i < d.cylinders; ++i) run.push_back(runner(c, i));
    const float up = 0.42f;                                 // of the lot in the exploded view

    Mesh stubs, bodies, trumpets, injectors, clampsM;
    const Mesh body = bodyMesh(rt);
    for (int i = 0; i < d.cylinders; ++i) {
        const Runner& r = run[size_t(i)];
        const float out = r.out;                            // away from the middle of the vee
        const Xform fr = [&] { const Vec3 y = r.dir, x{1, 0, 0}; return Xform{x, y, cross(x, y), r.p(r.plate)}; }();
        const Path all = makePath({r.at, r.p(r.horn + 0.02f)}, 0.004f);
        // Rubber sleeve between head and throttle body
        Mesh m = sweep(all, [&](float q) { return mixf(rp, rt, smoothf(0, r.plate, q)) + 0.0046f; }, 0.0046f, 40, 0.0004f, r.plate - 0.0205f).paint(kRubber);
        m.bind(kFieldGas, c.cells(c.e.iPort[i], 0, r.plate, s.portLen - kInHead, 0));
        stubs.append(m);
        for (float q : {0.008f, r.plate - 0.030f}) clampsM.append(hoseClamp(mixf(rp, rt, smoothf(0, r.plate, q)) + 0.0046f), all.frame(q));
        bodies.append(body, fr);
        Mesh t = sweep(all, [&](float q) { return mixf(rt, rm, clampf((q - r.plate) / float(s.trumpetLen), 0, 1)) + 0.0022f; }, 0.0022f, 44, r.plate + 0.0305f, r.mouth).paint(kMachined);
        t.bind(kFieldGas, c.cells(c.e.iTrumpet[i], r.plate, r.mouth, s.trumpetLen, 0));
        trumpets.append(t);
        trumpets.append(ring(rm + 0.0012f, 0.0018f, 44, 10).paint(kMachined), all.frame(r.mouth - 0.0004f));
        // Horn in the frame of its mouth end, so that it can be raised along the trumpet
        const float L = float(s.hornLen);
        const Path hp = makePath({{0, 0, 0}, {0, L, 0}}, 0.002f);
        const auto flare = [&](float q) { const float u = clampf(q / L, 0, 1); return mixf(rm, 1.10f * rm, u) + 0.0024f + 0.0120f * std::pow(smoothf(0.55f, 1.0f, u), 1.8f); };
        Mesh h = sweep(hp, flare, 0.0024f, 48, 0.0008f, L).paint(kCarbon);
        h.append(ring(flare(L) - 0.0012f, 0.0020f, 48, 10).paint(kCarbon), translate(0, L, 0));
        h.append(tube(rm + 0.0046f, rm + 0.0026f, 0.0085f, 44).paint(kPlastic), translate(0, 0.0010f, 0));
        for (int k = -1; k < 2; k += 2) h.append(cylinder(0.0026f, L + 0.012f, 14, 0.0004f).paint(kSteel), translate(float(k) * (rm + 0.0095f), -0.0060f, 0));      // slides on rods
        h.bind(kFieldGas, c.cells(c.e.iHorn[i], 0, L, s.hornLen, 0));
        for (auto& v : h.v) { const v10::Pipe& q = c.e.net.pipes[size_t(c.e.iHorn[i])]; v.field = float(q.o) + clampf((1.0f - v.p.y / L) * float(q.n) - 0.5f, 0.0f, float(q.n) - 1.001f); }
        Part& p = a.part("movable horns", std::move(h), gIntake, kClip, cResin);
        p.anim = Anim::Horn; p.rest = Xform{fr.X, fr.Y, fr.Z, r.p(r.mouth)}; p.explode = {0, up + 0.10f, 0};
        // Throttle plate
        Mesh pm = cylinder(rt - 0.0002f, 0.0016f, 40, 0.0003f).paint(kBrass).transformed(translate(0, -0.0008f, 0));
        pm.append(cylinder(0.0038f, 2 * rt + 0.0280f, 16, 0.0004f).paint(kSteel), alignY({-rt - 0.0140f, 0, 0}, {1, 0, 0}));
        for (int k = -1; k < 2; k += 2) pm.append(capScrew(0.0026f).paint(kDarkSteel), translate(float(k) * 0.010f, 0.0030f, 0));
        Part& pl = a.part("throttle plate", std::move(pm), gIntake, kClipCross, cSteel);
        pl.anim = Anim::Plate; pl.rest = fr; pl.explode = {0, up - 0.06f, 0};
        // Injectors below and above the plate, on the outer side
        for (int k = 0; k < (bmw ? 1 : 2); ++k) {
            const Vec3 tip = r.p(k ? r.plate + 0.0180f : r.plate - 0.0260f) + Vec3{0.0165f * (k ? -1.0f : 1.0f), 0, out * (rt - 0.0010f)}, ax = normalize(Vec3{0, k ? 0.62f : 0.55f, out * 0.80f});
            Mesh in = lathe({{0, 0}, {0.0038f, 0}, {0.0038f, 0.008f}, {0.0060f, 0.009f}, {0.0060f, 0.028f}, {0.0048f, 0.030f}, {0.0048f, 0.040f}, {0, 0.040f}}, 20).paint(kPlastic);
            in.append(lathe({{0.0035f, 0.0350f}, {0.0064f, 0.0350f}, {0.0064f, 0.0380f}, {0.0035f, 0.0380f}}, 20).paint(kRubber));
            in.append(box({0.0040f, 0.0065f, 0.0085f}, 0.001f).paint(kPlastic), translate(0, 0.020f, 0.0095f));
            injectors.append(in, alignY(tip, ax));
        }
    }
    // Rails, one for each bank and level
    const float railX = bmw ? 1.5f * d.pitch + 0.0350f : 0.0880f;
    for (int b = 0; b < d.banks; ++b) for (int k = 0; k < (bmw ? 1 : 2); ++k) {
        const Runner& r = run[size_t(b)];
        const float out = r.out;
        const Vec3 tip = r.p(k ? r.plate + 0.0180f : r.plate - 0.0260f) + Vec3{0, 0, out * (rt - 0.0010f)}, ax = normalize(Vec3{0, k ? 0.62f : 0.55f, out * 0.80f}), q = tip + ax * 0.0440f;
        injectors.append(box({railX, 0.0070f, 0.0070f}, 0.0028f).paint(kMachined), translate(0, q.y, q.z));
        for (int e = -1; e < 2; e += 2) injectors.append(cylinder(0.0055f, 0.008f, 18, 0.001f).paint(kBrass), alignY({float(e) * (railX - 0.0010f), q.y, q.z}, {float(e), 0, 0}));
    }
    a.part("intake sleeves", std::move(stubs), gIntake, kClip, cResin).explode = {0, up - 0.12f, 0};
    a.part("sleeve clamps", std::move(clampsM), gIntake, kClipCross, cSteel).explode = {0, up - 0.12f, 0};
    a.part("throttle bodies", std::move(bodies), gIntake, kClip, cAlu).explode = {0, up - 0.06f, 0};
    a.part("fixed trumpets", std::move(trumpets), gIntake, kClip, cAlu).explode = {0, up, 0};
    a.part("fuel injectors and rails", std::move(injectors), gIntake, kClipCross, cSteel).explode = {0, up - 0.06f, 0};

    Mesh act;                                               // a motor for every two throttles; on the BMW those are neighbours
    for (int b = 0; b < 2; ++b) {
        const Runner &r0 = run[size_t(bmw ? 3 - 2 * b : b)], &r1 = run[size_t(bmw ? 2 - 2 * b : 2 + b)];
        const Vec3 p0 = r0.p(r0.plate), p1 = r1.p(r1.plate);
        act.append(cylinder(0.0045f, p0.x - p1.x - 2 * rt + 0.004f, 16).paint(kSteel), alignY({p1.x + rt - 0.002f, p1.y, p1.z}, {1, 0, 0}));
        const float x = b ? p1.x - rt - 0.0280f : p0.x + rt + 0.0280f;
        act.append(box({0.0130f, 0.0220f, 0.0200f}, 0.004f).paint(kPlastic), translate(x, p0.y + 0.002f, p0.z));
        act.append(cylinder(0.0125f, 0.0400f, 28, 0.002f).paint(kDarkSteel), alignY({x, p0.y + 0.0180f, p0.z}, {0, 1, 0}));
    }
    a.part("throttle actuators", std::move(act), gIntake, kClipCross, cSteel).explode = {0, up - 0.06f, 0};

    // --- Air box ---
    float mouth = -1, horn = -1;
    for (const Runner& r : run) { mouth = std::max(mouth, r.p(r.mouth).y); horn = std::max(horn, r.p(r.horn).y); }
    const float y0 = mouth - 0.0340f, y1 = std::max(horn + float(s.hornRise) + 0.0480f, y0 + 0.170f);
    const Box b = bmw ? Box{y0, mixf(y0, y1, 0.46f), y1, 1.5f * d.pitch + 0.0560f, -0.1300f, 0.2350f, 0.1450f} : Box{y0, mixf(y0, y1, 0.46f), y1, 0.1620f, -0.1500f, 0.2550f, 0.1600f};
    const float yd = b.ys + 0.004f;
    const Vec3 duct[2] = {{bmw ? -0.0560f : -0.0720f, yd, b.z1 + 0.004f}, {bmw ? 0.0560f : 0.0720f, yd, b.z1 + 0.004f}};
    const v10::Pipe& pl = c.e.net.pipes[size_t(c.e.iPlenum)];
    for (int u = 0; u < 2; ++u) {
        Mesh m = boxMesh(b, u == 1, run, rm, rd, duct);
        m.bind(kFieldGas, [&](const Vertex& v) { return float(pl.o) + clampf((0.5f - (bmw ? -v.p.x : v.p.x) / float(s.plenumLen)) * float(pl.n) - 0.5f, 0.0f, float(pl.n) - 1.01f); });
        a.part(u ? "air box lid" : "air box", std::move(m), gIntake, kClip | kCasing, cResin).explode = {0, u ? up + 0.36f : up + 0.18f, 0};
    }
    {   // Pleated filter panel between the front chamber and the rest
        Mesh m; const int n = 26; const float hx = 0.112f, hy = 0.044f;
        for (int k = 0; k < n; ++k) for (int q = 0; q < 2; ++q) {
            const float x = mixf(-hx, hx, (float(k) + 0.25f + 0.5f * float(q)) / float(n)), g = (q ? -1.0f : 1.0f) * 0.24f;
            m.append(box({0.0006f, hy, 0.0105f}, 0.0002f).paint(kBluePaint), translate(x, yd, b.zf + 0.0100f) * rotY(g));
        }
        for (int q = -1; q < 2; q += 2) { m.append(box({hx + 0.0060f, 0.0045f, 0.0130f}, 0.0015f).paint(kRubber), translate(0, yd + float(q) * (hy + 0.0030f), b.zf + 0.0100f)); m.append(box({0.0045f, hy + 0.0060f, 0.0130f}, 0.0015f).paint(kRubber), translate(float(q) * (hx + 0.0040f), yd, b.zf + 0.0100f)); }
        a.part("filter panel", std::move(m), gIntake, kClip, cResin).explode = {0, up + 0.27f, 0.10f};
    }
    Mesh screws;
    for (int k = 0; k < 5; ++k) for (int q = -1; q < 2; q += 2) screws.append(capScrew(0.0042f).paint(kSteel), translate(float(q) * (b.x + 0.0015f), b.ys + 0.0040f, mixf(b.z0 + 0.025f, b.zf - 0.030f, float(k) / 4)));
    a.part("air box screws", std::move(screws), gIntake, kClip | kCasing, cSteel).explode = {0, up + 0.40f, 0};

    // --- Ram ducts ---
    Mesh ducts;
    for (int k = 0; k < 2; ++k) {
        const Vec3 e = duct[k] + Vec3{0, 0, 0.0100f}, w = v3(c.lay.snorkel[k]), m = bmw ? Vec3{-w.x, w.y, -w.z} : w;
        const Path p = spline({e, e + Vec3{0, 0, 0.040f}, lerp(e, m, 0.55f) + Vec3{0, 0.010f, 0}, m - Vec3{0, 0, 0.050f}, m}, 0.006f);
        Mesh q = sweep(p, [&](float x) { const float u = x / p.len; return rd * mixf(1.0f, 1.12f, u) + 0.0024f + 0.0100f * std::pow(clampf(u, 0, 1), 10.0f); }, 0.0024f, 44).paint(kCarbon);
        q.bind(kFieldGas, c.cells(c.e.iSnork[k], 0, p.len, s.snorkelLen, 0));
        ducts.append(q);
        ducts.append(ring(rd * 1.12f + 0.0112f, 0.0022f, 44, 10).paint(kPlastic), p.frame(p.len - 0.0005f));
    }
    a.part("ram ducts", std::move(ducts), gIntake, kClip, cResin).explode = {0, up + 0.18f, 0.16f};
    if (!bmw) return;
    const Xform about = rotY(kPiF);
    for (size_t k = before; k < a.parts.size(); ++k) { Part& p = a.parts[k]; p.rest = about * p.rest; p.explode = about.dir(p.explode); }
}

}  // namespace geo
