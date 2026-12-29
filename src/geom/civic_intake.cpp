// K24 air path and fuel: open filter, intake pipe, one throttle body, a cast manifold with four runners, injectors and rail.
#include "fittings.h"
#include "router.h"
#include "../render/renderer.h"

namespace geo {

using gfx::kCasing;
using gfx::kClip;
using gfx::kClipCross;

namespace {

constexpr float kCast = 0.0042f;         // wall of the manifold

// Centreline of one runner from the head's flange, out over the front of the engine and down into the plenum
Path runner(const BuildContext& c, int i) {
    const Datums& d = c.d;
    const Vec3 p0 = d.inFlange + Vec3{d.cylX(i), 0, 0}, u = d.inDir;
    const Path whole = spline({p0 - u * 0.012f, p0, p0 + u * 0.050f, p0 + Vec3{0, 0.0060f, -0.1000f}, p0 + Vec3{0, -0.0290f, -0.1420f}, p0 + Vec3{0, -0.0820f, -0.1560f}, p0 + Vec3{0, -0.1500f, -0.1580f}, p0 + Vec3{0, -0.2600f, -0.1580f}}, 0.004f);
    std::vector<Vec3> cut;                                       // from the flange on, as long as the simulated runner
    const float L = float(c.s.trumpetLen);
    for (int k = 0; k <= 64; ++k) cut.push_back(whole.at(0.012f + L * float(k) / 64));
    return makePath(cut, 0.004f);
}

struct Plenum { Vec3 c, half; };         // a box with round edges around the ends of the runners

Plenum plenumBox(const BuildContext& c, Vec3 mouth) {
    const float hx = 0.5f * float(c.s.plenumLen), area = float(c.s.plenumVol / c.s.plenumLen), w = 0.0520f;
    const float h = 0.5f * area / (2 * w * 0.94f);              // the rounding takes some of the box away
    return {{0, mouth.y - h + 0.012f, mouth.z - 0.004f}, {hx, h, w}};
}

Mesh manifoldMesh(const BuildContext& c, const std::vector<Path>& run, const Plenum& q, float neckR) {
    const Datums& d = c.d;
    const float r0 = 0.5f * float(c.s.runnerDia), r1 = 0.5f * float(c.s.trumpetDia);
    Sdf f(kCastAlu, kMachined);
    const auto shape = [&](Sdf::Mode m, float grow) {
        f.begin();
        f.box(Sdf::Add, translate(q.c), q.half + Vec3{grow, grow, grow}, 0.0300f + grow);
        for (const Path& p : run) {
            std::vector<Vec3> pts; std::vector<float> r;
            for (int k = 0; k <= 14; ++k) { const float t = float(k) / 14; pts.push_back(p.at(p.len * t)); r.push_back(mixf(r0, r1, t) + grow + 0.0045f * smoothf(0.86f, 1.0f, t)); }
            if (m == Sdf::Sub) { pts.insert(pts.begin(), p.at(0) - d.inDir * 0.02f); r.insert(r.begin(), r0); }
            f.duct(Sdf::Add, pts, r, m == Sdf::Add ? 0.012f : 0.005f);
        }
        const Vec3 n{q.c.x - q.half.x, q.c.y + 0.004f, q.c.z};                    // neck towards the throttle, at the gearbox end
        f.capsule(Sdf::Add, n + Vec3{0.040f, 0, 0}, n + Vec3{-float(c.s.neckLen), 0, 0}, neckR * 1.08f + grow, neckR + grow, 0.012f);
        if (m == Sdf::Sub) f.cyl(Sdf::Add, n + Vec3{-float(c.s.neckLen) - 0.05f, 0, 0}, n + Vec3{-0.01f, 0, 0}, neckR);
        f.end(m);
        if (m == Sdf::Sub) f.finish(kCastAlu);
    };
    shape(Sdf::Add, kCast);
    // Flange to the head, webs between the runners, ribs and a machined plate on the plenum
    const Vec3 z = d.inDir;
    const Xform fl{{1, 0, 0}, normalize(cross(z, {1, 0, 0})), z, d.inFlange + z * 0.0055f};
    f.box(Sdf::Add, fl, {d.half - 0.024f, 0.0275f, 0.0050f}, 0.004f, 0.004f);
    for (int t = 0; t + 1 < d.throws; ++t) {
        const Vec3 a = lerp(run[size_t(t)].at(0.10f), run[size_t(t + 1)].at(0.10f), 0.5f), b = lerp(run[size_t(t)].at(0.21f), run[size_t(t + 1)].at(0.21f), 0.5f);
        f.box(Sdf::Add, Xform{{1, 0, 0}, normalize(b - a), cross(Vec3{1, 0, 0}, normalize(b - a)), (a + b) * 0.5f}, {0.5f * d.pitch, 0.5f * length(b - a), 0.0024f}, 0.001f, 0.005f);
    }
    for (int k = -3; k <= 3; ++k) f.box(Sdf::Add, translate(q.c + Vec3{float(k) * 0.047f, 0, -q.half.z - kCast + 0.001f}), {0.0022f, q.half.y * 0.72f, 0.0045f}, 0.0015f, 0.004f);
    f.box(Sdf::Add, translate(q.c + Vec3{0.018f, q.half.y * 0.10f, -q.half.z - kCast - 0.0025f}), {0.070f, 0.0150f, 0.0045f}, 0.003f, 0.002f).finish(kMachined);
    for (int i = 0; i < d.cylinders; ++i) {                      // injector bosses, on top just before the head
        const Vec3 p = run[size_t(i)].at(0.030f), up = normalize(Vec3{0, 0.86f, -0.50f});
        f.cyl(Sdf::Add, p + up * 0.012f, p + up * (r0 + 0.0150f), 0.0115f, 0.0015f, 0.005f);
    }
    const Vec3 te{q.c.x - q.half.x - float(c.s.neckLen), q.c.y + 0.004f, q.c.z};
    f.cyl(Sdf::Add, te, te + Vec3{0.0095f, 0, 0}, neckR + 0.0185f, 0.0015f, 0.004f);
    shape(Sdf::Sub, 0);
    f.half(Sdf::And, -z, -dot(z, d.inFlange) - 0.0006f).half(Sdf::And, {-1, 0, 0}, -te.x);
    for (int i = 0; i < d.cylinders; ++i) { const Vec3 p = run[size_t(i)].at(0.030f), up = normalize(Vec3{0, 0.86f, -0.50f}); f.cyl(Sdf::Sub, p, p + up * 0.08f, 0.0070f); }
    Mesh m = meshSdf(f, {0.0023f, 0.00012f, 28, 0.0009f, false});
    flatten(m);
    // Every point shows the gas next to it: that of its runner, or the plenum's
    const v10::Pipe& pl = c.e.net.pipes[size_t(c.e.iPlenum)];
    std::vector<std::function<float(const Vertex&)>> along;
    for (int i = 0; i < d.cylinders; ++i) along.push_back(c.cells(c.e.iTrumpet[i], 0, run[size_t(i)].len, c.s.trumpetLen, 0));
    m.bind(kFieldGas, [&](const Vertex& v) {
        const Vec3 o = v.p - q.c;
        if (o.y < q.half.y - 0.006f && o.z < q.half.z + 0.012f) return float(pl.o) + clampf((0.5f - v.p.x / float(c.s.plenumLen)) * float(pl.n) - 0.5f, 0.0f, float(pl.n) - 1.01f);
        const int i = int(clampf(std::round(d.mid - v.p.x / d.pitch), 0, float(d.cylinders - 1)));
        const Path& p = run[size_t(i)];
        size_t best = 0; float far = 1e9f;
        for (size_t k = 0; k < p.p.size(); ++k) if (const float l = length(p.p[k] - v.p); l < far) { far = l; best = k; }
        Vertex w = v; w.u = p.len * float(best) / float(p.p.size() - 1);
        return along[size_t(i)](w);
    });
    return m;
}

Mesh throttleBody(float ri) {            // bore along Y, upstream at +Y, plate shaft along X, plate at y = 0
    Sdf f(kCastAlu, kMachined);
    const float ro = ri + 0.0058f;
    f.cyl(Sdf::Add, {0, -0.0300f, 0}, {0, 0.0340f, 0}, ro, 0.001f);
    f.box(Sdf::Add, translate(0, -0.0255f, 0), {ro + 0.0060f, 0.0045f, ro + 0.0060f}, 0.012f, 0.003f);
    f.cyl(Sdf::Add, {0, 0.0270f, 0}, {0, 0.0340f, 0}, ro + 0.0022f, 0.001f, 0.002f);
    f.cyl(Sdf::Add, {-ri - 0.0240f, 0, 0}, {ri + 0.0200f, 0, 0}, 0.0105f, 0.0015f, 0.005f);
    f.box(Sdf::Add, translate(0.006f, -0.004f, ro + 0.0080f), {0.0220f, 0.0190f, 0.0130f}, 0.004f, 0.005f);                 // idle air valve
    f.cyl(Sdf::Sub, {0, -0.04f, 0}, {0, 0.05f, 0}, ri);
    f.cyl(Sdf::Sub, {-0.09f, 0, 0}, {0.09f, 0, 0}, 0.0051f);
    Mesh m = meshSdf(f, {0.0016f, 0.00008f});
    m.append(box({0.0095f, 0.0150f, 0.0190f}, 0.0025f).paint(kPlastic), translate(ri + 0.0285f, 0, 0));                       // position sensor
    m.append(box({0.0170f, 0.0120f, 0.0100f}, 0.0025f).paint(kPlastic), translate(0.006f, -0.004f, ro + 0.0300f));
    for (int k = 0; k < 4; ++k) m.append(capScrew(0.0060f).paint(kSteel), alignY({(k & 1 ? 1.0f : -1.0f) * (ri + 0.0030f), -0.0212f, (k & 2 ? 1.0f : -1.0f) * (ri + 0.0030f)}, {0, 1, 0}));
    // Pulley for the throttle cable and its return spring
    m.append(lathe({{0, 0}, {0.0240f, 0}, {0.0250f, 0.0010f}, {0.0225f, 0.0030f}, {0.0225f, 0.0045f}, {0.0250f, 0.0065f}, {0.0240f, 0.0075f}, {0, 0.0075f}}, 40).paint(kSteel), alignY({-ri - 0.0260f, 0, 0}, {-1, 0, 0}));
    m.append(helix(0.0130f, 0.0011f, 0.0100f, 4.0f, 8, 24).paint(kSpring), alignY({-ri - 0.0145f, 0, 0}, {-1, 0, 0}));
    return m;
}

Mesh pleatedCone(float r0, float r1, float h, int pleats) {      // closed, axis +Y from 0 to h, its folds as deep as a paper element's
    Mesh m;
    const int n = pleats * 4, rows = 7;
    for (int j = 0; j <= rows; ++j) for (int k = 0; k < n; ++k) {
        const float t = float(j) / rows, g = 2 * kPiF * float(k) / float(n), fold = k % 4 == 0 ? 1.0f : k % 4 == 2 ? 0.0f : 0.5f, r = mixf(r0, r1, t) - 0.0085f * (1 - fold);
        const float side = k % 4 == 1 ? 1.0f : k % 4 == 3 ? -1.0f : 0.0f;
        Vertex v; v.p = {r * std::cos(g), h * t, r * std::sin(g)};
        v.n = normalize(Vec3{std::cos(g) - side * 1.4f * std::sin(g), 0.12f, std::sin(g) + side * 1.4f * std::cos(g)}); v.u = h * t; v.v = float(k) / float(n); v.mat = kRedPaint;
        m.v.push_back(v);
    }
    const auto at = [&](int j, int k) { return uint32_t(j * n + (k % n)); };
    for (int j = 0; j < rows; ++j) for (int k = 0; k < n; ++k) { const uint32_t a = at(j, k), b = at(j, k + 1), c = at(j + 1, k), e = at(j + 1, k + 1); m.i.insert(m.i.end(), {a, c, b, b, c, e}); }
    for (int j : {0, rows}) {                                   // end faces
        const uint32_t o = uint32_t(m.v.size());
        Vertex v; v.p = {0, j ? h : 0, 0}; v.n = {0, j ? 1.0f : -1.0f, 0}; v.mat = kRubber; m.v.push_back(v);
        for (int k = 0; k < n; ++k) { Vertex w = m.v[at(j, k)]; w.n = v.n; w.mat = kRubber; m.v.push_back(w); }
        for (int k = 0; k < n; ++k) { const uint32_t a = o + 1 + uint32_t(k), b = o + 1 + uint32_t((k + 1) % n); if (j) m.i.insert(m.i.end(), {o, b, a}); else m.i.insert(m.i.end(), {o, a, b}); }
    }
    return m;
}

}  // namespace

void buildCivicIntake(BuildContext& c) {
    const Datums& d = c.d;
    Assembly& a = c.a;
    const v10::EngineSpec& s = c.s;
    std::vector<Path> run;
    for (int i = 0; i < d.cylinders; ++i) run.push_back(runner(c, i));
    const float rt = 0.5f * float(s.throttleDia), r0 = 0.5f * float(s.runnerDia);
    Vec3 mouth = run[0].p.back(); mouth.x = 0;
    const Plenum q = plenumBox(c, mouth);
    const Vec3 out{-0.02f, 0.10f, -0.26f};                      // forward and up, away from the engine
    a.part("intake manifold", manifoldMesh(c, run, q, rt), gIntake, kClip, cAlu).explode = out;

    // --- Throttle body at the gearbox end of the plenum, bore along the crank ---
    const Vec3 te{q.c.x - q.half.x - float(s.neckLen), q.c.y + 0.004f, q.c.z};
    const Xform tb{{0, 0, 1}, {-1, 0, 0}, {0, -1, 0}, te + Vec3{-0.0305f, 0, 0}};      // local y upstream, shaft level with the road
    a.part("throttle body", throttleBody(rt), gIntake, kClipCross, cAlu).rest = tb; a.parts.back().explode = out + Vec3{-0.10f, 0, 0};
    {
        Mesh m = cylinder(rt - 0.0002f, 0.0018f, 48, 0.0003f).paint(kBrass).transformed(translate(0, -0.0009f, 0));
        m.append(cylinder(0.0049f, 2 * rt + 0.0440f, 18, 0.0004f).paint(kSteel), alignY({-rt - 0.0240f, 0, 0}, {1, 0, 0}));
        for (int k = -1; k < 2; k += 2) m.append(capScrew(0.0032f).paint(kDarkSteel), translate(float(k) * 0.010f, 0.0040f, 0));
        Part& p = a.part("throttle plate", std::move(m), gIntake, kClipCross, cSteel);
        p.anim = Anim::Plate; p.rest = tb; p.explode = out + Vec3{-0.10f, 0, 0};
    }

    // --- Injectors on the runners, fuel rail across them, feed line ---
    Mesh injectors, rail;
    const Vec3 up = normalize(Vec3{0, 0.86f, -0.50f});
    Vec3 first, last;
    for (int i = 0; i < d.cylinders; ++i) {
        const Vec3 p = run[size_t(i)].at(0.030f) + up * (r0 + 0.0020f);
        Mesh in = lathe({{0, 0}, {0.0040f, 0}, {0.0040f, 0.010f}, {0.0066f, 0.011f}, {0.0066f, 0.034f}, {0.0052f, 0.036f}, {0.0052f, 0.050f}, {0, 0.050f}}, 20).paint(kPlastic);
        in.append(lathe({{0.0035f, 0.0445f}, {0.0072f, 0.0445f}, {0.0072f, 0.0475f}, {0.0035f, 0.0475f}}, 20).paint(kRubber));
        injectors.append(in, alignY(p, up));
        injectors.append(box({0.0042f, 0.0080f, 0.0095f}, 0.001f).paint(kPlastic), Xform{{1, 0, 0}, up, cross(Vec3{1, 0, 0}, up), p + up * 0.026f + cross(Vec3{1, 0, 0}, up) * -0.0110f});
        (i ? last : first) = p + up * 0.0560f;
    }
    const Vec3 mid = (first + last) * 0.5f;
    rail.append(box({0.5f * length(first - last) + 0.026f, 0.0095f, 0.0095f}, 0.0035f).paint(kDarkSteel), Xform{{1, 0, 0}, up, cross(Vec3{1, 0, 0}, up), mid});
    for (int e = -1; e < 2; e += 2) rail.append(cylinder(0.0078f, 0.012f, 18, 0.001f).paint(kBrass), alignY(mid + Vec3{float(e) * (0.5f * length(first - last) + 0.024f), 0, 0}, {float(e), 0, 0}));
    for (int t = 0; t + 1 < d.throws; t += 2) {
        const Vec3 p = mid + Vec3{d.mainX(t + 1), 0, 0};
        rail.append(box({0.0070f, 0.0200f, 0.0045f}, 0.0015f).paint(kMachined), Xform{{1, 0, 0}, up, cross(Vec3{1, 0, 0}, up), p - up * 0.0190f});
        rail.append(capScrew(0.0055f).paint(kSteel), alignY(p + up * 0.0098f, up));
    }
    const Vec3 e0 = mid + Vec3{-0.5f * length(first - last) - 0.036f, 0, 0};
    const Path feed = spline({e0, e0 + Vec3{-0.030f, 0.002f, 0}, {-0.248f, e0.y - 0.020f, e0.z + 0.050f}, {-0.268f, e0.y - 0.034f, 0.060f}, {-0.272f, e0.y - 0.090f, 0.130f}}, 0.006f);
    rail.append(sweep(feed, [](float) { return 0.0050f; }, 0, 14).paint(kBraid));
    const Xform fe = feed.frame(feed.len);
    rail.append(fitting(0.0058f), Xform{fe.X, -fe.Y, -fe.Z, fe.T});
    a.part("fuel injectors", std::move(injectors), gIntake, kClipCross, cSteel).explode = out + Vec3{0, 0.10f, 0};
    a.part("fuel rail", std::move(rail), gIntake, kClipCross, cSteel).explode = out + Vec3{0, 0.15f, 0};

    // --- Intake pipe, as long as the simulated one, down to the filter behind the front bumper ---
    std::vector<RoutedTube> T(1);
    const float rp = 0.5f * float(s.ductDia) + 0.0016f;
    {
        RoutedTube& t = T[0];
        t.p0 = tb.point({0, 0.0340f, 0}); t.d0 = {-1, 0, 0};
        t.p1 = v3(c.lay.snorkel[0]); t.d1 = normalize({-0.25f, -0.62f, -0.74f});
        t.length = float(s.ductLen); t.radius = rp;
        t.guide = {t.p0 + Vec3{-0.13f, 0, 0}, t.p0 + Vec3{-0.21f, -0.02f, -0.07f}};
        RouterOptions o; o.points = 40; o.iterations = 1200; o.straight = 0.070f;
        route(T, o);
    }
    const Path duct = spline(T[0].p, 0.006f);
    const float cuff = 0.050f;
    Mesh pipe = sweep(duct, [&](float x) { return rp + 0.0008f * smoothf(0.012f, 0.0f, std::fabs(x - cuff * 0.5f)); }, 0.0016f, 44, 0.012f, duct.len).paint(kMachined);
    pipe.bind(kFieldGas, c.cells(c.e.iDuct[0], 0, duct.len, s.ductLen, 0));
    a.part("intake pipe", std::move(pipe), gIntake, kClipCross, cThin).explode = {-0.22f, 0, -0.30f};
    Mesh soft, clamps;
    soft.append(sweep(duct, [&](float x) { return mixf(rt + 0.0120f, rp + 0.0046f, smoothf(0.010f, 0.032f, x)); }, 0.0040f, 44, 0.0f, cuff).paint(kRubber));
    for (float x : {0.008f, cuff - 0.009f}) clamps.append(hoseClamp(mixf(rt + 0.0122f, rp + 0.0048f, smoothf(0.010f, 0.032f, x))), duct.frame(x));

    // --- Cone filter: rubber base over the end of the pipe, pleated element, domed end cap ---
    const Xform end = duct.frame(duct.len - 0.030f);
    const float R0 = 0.0780f, R1 = 0.0560f, H = 0.150f;
    soft.append(lathe({{rp + 0.0002f, 0}, {rp + 0.0050f, 0}, {rp + 0.0060f, 0.022f}, {R0 + 0.0035f, 0.030f}, {R0 + 0.0045f, 0.034f}, {R0 + 0.0045f, 0.048f}, {R0 - 0.0080f, 0.050f}, {rp + 0.0002f, 0.034f}}, 56).paint(kRubber), end);
    clamps.append(hoseClamp(rp + 0.0056f), end * translate(0, 0.0110f, 0));
    Mesh filter = pleatedCone(R0, R1, H, 46).transformed(end * translate(0, 0.0480f, 0));
    filter.append(lathe({{0, 0}, {R1 + 0.0030f, 0}, {R1 + 0.0040f, 0.0020f}, {R1 + 0.0040f, 0.0110f}, {R1 - 0.0060f, 0.0190f}, {0.0300f, 0.0230f}, {0, 0.0235f}}, 56).paint(kStainless), end * translate(0, 0.0480f + H, 0));
    a.part("air filter", std::move(filter), gIntake, kClipCross, cResin).explode = {-0.30f, -0.04f, -0.42f};
    a.part("intake couplings", std::move(soft), gIntake, kClipCross, cResin).explode = {-0.22f, 0, -0.30f};
    a.part("hose clamps", std::move(clamps), gIntake, kClipCross, cSteel).explode = {-0.22f, 0, -0.30f};
    Mesh nuts;
    for (int j = 0; j <= d.throws; ++j) {
        const Vec3 z = d.inDir, y = normalize(cross(z, {1, 0, 0}));
        nuts.append(nut(0.0080f).paint(kSteel), alignY(d.inFlange + Vec3{clampf(d.mainX(j), -d.half + 0.032f, d.half - 0.032f), 0, 0} + z * 0.0106f + y * (j & 1 ? 0.0175f : -0.0175f), z));
    }
    a.part("manifold nuts", std::move(nuts), gIntake, kClipCross, cSteel).explode = {0, 0.05f, -0.12f};
}

}  // namespace geo
