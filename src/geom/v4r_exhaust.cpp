// The Panigale's exhaust: the two front cylinders into one pipe, the two rear ones into another, a catalyst in each, both
// into a short common pipe and a silencer of two chambers behind the sump, with an outlet on either side. Straight-piped,
// catalysts and silencer are gone and the common pipe runs on to a single open end on the right.
#include "fittings.h"
#include "router.h"
#include "v4r.h"
#include "../render/renderer.h"

namespace geo {

using gfx::kClip;
using gfx::kCasing;

namespace {

constexpr float kInHead = 0.075f, kWall = 0.0012f;

Mesh bead(float r, float t = 0.0013f) { return ring(r + 0.0002f, t, 40, 8).paint(kStainless); }

// Two tubes side by side melting into one along ax
Mesh merge(Vec3 p, Vec3 q, float rIn, Vec3 hub, Vec3 ax, float rOut, float len) {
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
    bundle(Sdf::Sub, 0.0019f);
    f.half(Sdf::And, -ax, -dot(ax, hub)).half(Sdf::And, ax, dot(ax, hub) + len);
    Mesh m = meshSdf(f, {0.0015f, 0.00010f, 28, 0.0009f, false});
    for (auto& v : m.v) v.u = dot(v.p - hub, ax);
    return m;
}

// Keeps the pipes out of crankcase, gearbox and sump, and off the ground
Vec3 clear(const V4rLines& l, Vec3 p, float r) {
    Vec3 out;
    const float need = r + 0.0080f;
    const auto rod = [&](Vec3 a, Vec3 b, float R) {         // infinitely long across the bike
        const Vec2 A{a.y, a.z}, B{b.y, b.z}, P{p.y, p.z}, e = B - A;
        const float t = clampf(dot(P - A, e) / std::max(1e-9f, dot(e, e)), 0, 1);
        const Vec2 o = P - (A + e * t); const float q = length(o);
        if (q < R + need && q > 1e-5f) { const float k = (R + need - q) / q; out.y += o.x * k; out.z += o.y * k; }
    };
    if (std::fabs(p.x) < 0.130f) {
        rod({}, {}, 0.0720f); rod({}, l.clutch, 0.0500f); rod(l.clutch, l.out, 0.0480f);
        rod({0, l.sumpBottom + 0.032f, 0.0140f}, {0, l.sumpBottom + 0.032f, -0.0720f}, 0.0330f);                  // sump, rounded off
        rod({0, l.sumpTop - 0.030f, 0.0200f}, {0, l.sumpTop - 0.030f, -0.0900f}, 0.0330f);
        rod({0, -0.0050f, 0.1050f}, {0, -0.0050f, 0.1050f}, 0.0290f);                                            // starter
    }
    if (p.y < -0.2750f + r) out.y += -0.2750f + r - p.y;
    return out * 0.7f;
}

// A tube along a clamped cubic B-spline over its two ends, a lead of the given length at either and three points between
// them. Those are moved away from the straight line between the ends, or towards it, until the length is right
void bendAlong(RoutedTube& q, float leadIn, const Vec3 (&via)[3], float leadOut, int points) {
    const auto curve = [&](float f) {
        std::vector<Vec3> c{q.p0, q.p0 + q.d0 * leadIn};
        for (int k = 0; k < 3; ++k) { const Vec3 m = lerp(q.p0, q.p1, 0.25f * float(k + 1)); c.push_back(m + (via[k] - m) * f); }
        c.push_back(q.p1 - q.d1 * leadOut); c.push_back(q.p1);
        const int spans = int(c.size()) - 3;
        const auto knot = [&](int k) { return clampf(float(k - 3), 0, float(spans)); };
        std::vector<Vec3> p;
        for (int k = 0; k <= 160; ++k) {                    // de Boor
            const float u = float(spans) * float(k) / 160;
            const int j = 3 + std::min(spans - 1, int(u));
            Vec3 d[4];
            for (int i = 0; i < 4; ++i) d[i] = c[size_t(j - 3 + i)];
            for (int r = 1; r < 4; ++r) for (int i = 3; i >= r; --i) { const float a = knot(i + j - 3); d[i] = lerp(d[i - 1], d[i], (u - a) / (knot(i + 1 + j - r) - a)); }
            p.push_back(d[3]);
        }
        return p;
    };
    float lo = 0.6f, hi = 1.6f;
    for (int k = 0; k < 22; ++k) { const float m = 0.5f * (lo + hi); (developedLength(curve(m)) < q.length ? lo : hi) = m; }
    const Path even = makePath(curve(0.5f * (lo + hi)), 0.002f);
    q.p.clear();
    for (int k = 0; k < points; ++k) q.p.push_back(even.frame(even.len * float(k) / float(points - 1)).T);
    q.p.front() = q.p0; q.p.back() = q.p1;
}

}  // namespace

void buildV4rExhaust(BuildContext& c) {
    const Datums& d = c.d;
    const v10::EngineSpec& s = c.s;
    const v10::Engine& e = c.e;
    const v10::Layout& L = c.lay;
    const V4rLines l(d);
    Assembly& a = c.a;
    const float r1 = 0.5f * float(s.primaryDia) + kWall, rs = 0.5f * float(s.secondaryDia) + kWall, rp = 0.5f * float(s.pipeDia) + kWall, rk = 0.5f * float(s.catDia) + kWall, cone = 0.060f;
    Mesh tubes, beads, flanges, merges, studs;

    // --- Primaries, a pair for every bank ---
    const Vec3 hub[2] = {{0, -0.0950f, 0.1750f}, {0, -0.0200f, -0.3300f}}, down[2] = {normalize({0, -0.75f, -0.66f}), normalize({0, -0.99f, 0.12f})};
    std::vector<RoutedTube> T(4);
    const float gap = r1 * 1.05f;
    for (int i = 0; i < 4; ++i) {
        RoutedTube& q = T[size_t(i)];
        const int b = i % 2;
        const Xform k = d.cyl(i);
        q.p0 = k.point(d.exFlange); q.d0 = k.dir(d.exDir);
        q.p1 = hub[b] + Vec3{q.p0.x > 0 ? gap : -gap, 0, 0}; q.d1 = down[b];
        q.length = float(s.primaryLen) - kInHead; q.radius = r1;
        const float o = b ? -1.0f : 1.0f;
        q.guide = {q.p0 + q.d0 * 0.060f + Vec3{-0.15f * q.p0.x, -0.010f, 0}, {0.5f * (q.p0.x + q.p1.x), 0.5f * (q.p0.y + q.p1.y), std::max(q.p0.z * o, q.p1.z * o) * o + 0.060f * o}};
    }
    RouterOptions o; o.points = 38; o.iterations = 2200; o.gap = 0.005f; o.straight = 0.020f; o.stiffEnds = true;
    o.push = [&](Vec3 p, float r) { return clear(l, p, r); };
    route(T, o);
    const auto judge = [&](const RoutedTube& q) { a.bendMargin = std::min(a.bendMargin, bendMargin(q)); a.selfGap = std::min(a.selfGap, selfGap(q)); };
    for (const RoutedTube& q : T) judge(q);
    a.headerGap = minimumGap(T); a.headerBend = 1e9f;
    for (int i = 0; i < 4; ++i) {
        a.headerBend = std::min(a.headerBend, minimumBend(T[size_t(i)].p));
        const Path path = spline(T[size_t(i)].p, 0.005f);
        a.headers[size_t(i)] = path.p; a.headerLen[i] = path.len + kInHead;
        Mesh q = sweep(path, [&](float) { return r1; }, kWall, 30).paint(kStainless);
        q.bind(kFieldGas, c.cells(e.iPrimary[i], 0, path.len, kInHead, s.primaryLen));
        tubes.append(q);
        for (float f : {0.05f, 0.36f, 0.70f}) { Mesh w = bead(r1, 0.0011f); w.bind(kFieldGas, c.cells(e.iPrimary[i], 0, 1, kInHead + f * path.len, kInHead + f * path.len + 0.001f)); beads.append(w, path.frame(f * path.len)); }
        const Xform k = d.cyl(i);                           // flange with two studs
        const Vec3 z = k.dir(d.exDir), x{1, 0, 0};
        const Xform w{x, cross(z, x), z, k.point(d.exFlange)};
        std::vector<Vec2> rim, hole;
        for (int j = 0; j < 44; ++j) { const float g = 2 * kPiF * float(j) / 44, cg = std::cos(g), sg = std::sin(g); rim.push_back({cg * 0.0250f + (cg > 0 ? 0.0085f : -0.0085f) * cg * cg, sg * 0.0232f}); hole.push_back({(r1 - kWall) * cg, (r1 - kWall) * sg}); }
        Mesh f = extrude(rim, 0.0070f, 0.0009f, {hole}).paint(kStainless);
        f.bind(kFieldGas, c.cells(e.iPrimary[i], 0, 1, kInHead, kInHead + 0.001f));
        flanges.append(f, w * translate(0, 0, 0.0004f));
        for (int j = -1; j < 2; j += 2) { studs.append(nut(0.0062f).paint(kBrass), w * translate(float(j) * 0.0282f, 0, 0.0074f) * rotX(kPiF / 2)); studs.append(cylinder(0.0030f, 0.018f, 12).paint(kSteel), w * translate(float(j) * 0.0282f, 0, 0.002f) * rotX(kPiF / 2)); }
    }

    // --- Two into one behind each bank, then both into the common pipe ---
    const float z0 = float(L.muffler.z) + 0.5f * float(L.mufflerDepth), pipe = float(s.pipeLen), lc = float(s.collectorLen);
    const Vec3 back{0, 0, -1}, end{0, float(L.muffler.y), z0}, last = end - back * pipe;
    std::vector<RoutedTube> S(2);
    for (int b = 0; b < 2; ++b) {
        Mesh m = merge(T[size_t(b)].p1, T[size_t(2 + b)].p1, r1, hub[b], down[b], rs, cone);
        m.bind(kFieldGas, c.cells(e.iSecondary[b], 0, cone, 0, cone));
        merges.append(m);
        RoutedTube& q = S[size_t(b)];
        q.p0 = hub[b] + down[b] * cone; q.d0 = down[b]; q.p1 = last + Vec3{b ? 1.03f * rs : -1.03f * rs, 0, 0}; q.d1 = back;
        q.length = float(s.secondaryLen) - cone; q.radius = rs;
        if (!b) q.guide = {q.p0 + Vec3{0, -0.045f, -0.030f}, {-0.020f, l.sumpBottom - rk - 0.010f, 0.080f}, {-0.025f, l.sumpBottom - rk - 0.010f, -0.060f}};
    }
    o.points = 40; o.iterations = 2200; o.straight = 0.020f; o.gap = 0.004f;
    std::vector<RoutedTube> front{S[0]};
    route(front, o);
    S[0] = front[0];
    // The rear bank's has to turn by three quarters of a circle in little room, more than the router can do without a crease.
    // It goes round on the right, away from the chain, over the front bank's catalyst; the points are the result of a search
    // for the widest bends, for the catalyst too, that stay clear of everything around
    bendAlong(S[1], 0.0427f, {{-0.1062f, -0.1663f, -0.3153f}, {-0.1197f, -0.0815f, -0.1660f}, {0.0319f, -0.1503f, -0.0805f}}, 0.0298f, o.points);
    for (const RoutedTube& q : S) judge(q);
    a.headerGap = std::min(a.headerGap, minimumGap(S));
    Mesh plain, cats, bricks;                               // the stretch with the catalyst, or a plain one in its place
    for (int b = 0; b < 2; ++b) {
        const Path path = spline(S[size_t(b)].p, 0.004f);
        if (!b || std::fabs(path.len + cone - float(s.secondaryLen)) > std::fabs(a.secondaryLen - float(s.secondaryLen))) a.secondaryLen = path.len + cone;      // the one further off
        const float c0 = float(e.catalystAt()) - cone, c1 = c0 + float(s.catLen), p0 = std::max(0.004f, c0 - 0.030f), p1 = std::min(path.len - 0.004f, c1 + 0.030f);
        const auto bind = c.cells(e.iSecondary[b], 0, path.len, cone, s.secondaryLen);
        const auto add = [&](Mesh& to, const std::function<float(float)>& r, float from, float till) { Mesh q = sweep(path, r, kWall, 36, from, till).paint(kStainless); q.bind(kFieldGas, bind); to.append(q); };
        const auto even = [&](float) { return rs; };
        add(tubes, even, 0, p0); add(tubes, even, p1, path.len); add(plain, even, p0, p1);
        add(cats, [&](float x) { return mixf(rs, rk, smoothf(p0, c0, x) * (1 - smoothf(c1, p1, x))); }, p0, p1);
        Mesh k = sweep(path, [&](float) { return rk - kWall - 0.0004f; }, 0, 36, c0 + 0.002f, c1 - 0.002f).paint(kCatBrick);
        k.bind(kFieldGas, bind); bricks.append(k);
        for (float x : {0.006f, p0, p1, path.len - 0.006f}) { Mesh w = bead(rs); w.bind(kFieldGas, c.cells(e.iSecondary[b], 0, 1, cone + x, cone + x + 0.001f)); beads.append(w, path.frame(x)); }
        const Xform f = path.frame(std::max(0.030f, c0 - 0.045f)); const Vec3 n = normalize(Vec3{-0.8f, b ? -0.2f : 0.25f, b ? -0.5f : 0.5f} - f.Y * dot(Vec3{-0.8f, b ? -0.2f : 0.25f, b ? -0.5f : 0.5f}, f.Y));      // oxygen sensor ahead of the catalyst
        studs.append(lathe({{0, 0}, {0.0082f, 0}, {0.0082f, 0.006f}, {0.0060f, 0.007f}, {0.0060f, 0.030f}, {0.0040f, 0.034f}, {0.0040f, 0.043f}, {0, 0.043f}}, 20).paint(kSteel), alignY(f.T + n * (rs - 0.001f), n));
    }
    Mesh col = merge(S[0].p1, S[1].p1, rs, last, back, rp, lc);
    col.bind(kFieldGas, c.cells(e.iExh[0], 0, lc, 0, lc));
    merges.append(col);
    const Path common = makePath({last + back * lc, end}, 0.004f);
    { Mesh q = sweep(common, [&](float) { return rp; }, kWall, 44).paint(kStainless); q.bind(kFieldGas, c.cells(e.iExh[0], 0, common.len, lc, pipe)); tubes.append(q); }
    beads.append(bead(rp, 0.0018f), common.frame(common.len - 0.003f));
    a.pipeLen = common.len + lc; a.pipeBend = 1e9f;
    const Vec3 lift{0, -0.15f, 0};
    const auto part = [&](const char* n, Mesh m, int cap, Fit fit = Fit::Always) -> Part& { Part& p = a.part(n, std::move(m), gExhaust, kClip, cap); p.explode = lift; p.onEngine = true; p.fit = fit; return p; };
    part("exhaust tubes", std::move(tubes), cThin); part("exhaust welds", std::move(beads), -1); part("exhaust flanges", std::move(flanges), cThin); part("exhaust merges", std::move(merges), cThin); part("exhaust studs and sensors", std::move(studs), -1);
    part("catalyst shells", std::move(cats), cThin, Fit::Stock); part("catalyst bricks", std::move(bricks), cThin, Fit::Stock); part("pipes in place of the catalysts", std::move(plain), cThin, Fit::Straight);

    // --- Silencer: a flat box across the bike, cut in two by a wall. The pipe runs through the first chamber, its end full
    // of holes, to a valve in that wall; two short tubes lead from the first chamber to the second as well ---
    {
        const Vec3 m = v3(L.muffler);
        const float hx = 0.5f * float(s.mufflerWidth), hy = 0.5f * float(L.mufflerHeight), hz = 0.5f * float(L.mufflerDepth), wall = m.z + hz - 2 * hz * float(s.mufflerIn);
        Sdf f(kStainless, kStainless);
        f.box(Sdf::Add, translate(m), {hx, hy, hz}, 0.022f);
        for (int k = -2; k <= 2; ++k) f.capsule(Sdf::Add, {float(k) * 0.045f, m.y - hy + 0.0008f, m.z - hz + 0.030f}, {float(k) * 0.045f, m.y - hy + 0.0008f, m.z + hz - 0.030f}, 0.0030f, 0.0030f, 0.004f);
        f.box(Sdf::Sub, translate(m), {hx - 0.0022f, hy - 0.0022f, hz - 0.0022f}, 0.020f);
        f.cyl(Sdf::Sub, {0, m.y, m.z + hz - 0.02f}, {0, m.y, m.z + hz + 0.02f}, rp + 0.0002f);
        const float rt = 0.5f * float(s.tipDia) + kWall;
        for (int k = 0; k < 2; ++k) { const Vec3 q = v3(L.tip[k]), u = v3(L.out); f.cyl(Sdf::Sub, q - u * float(s.tipLen), q, rt + 0.0002f); }
        Mesh shell = meshSdf(f, {0.0021f, 0.00012f, 28, 0.0009f, false});
        const v10::Pipe &A = e.net.pipes[size_t(e.iMufA)], &B = e.net.pipes[size_t(e.iMufB)];
        const auto chamber = [&](const Vertex& v) { const v10::Pipe& q = v.p.z > wall ? A : B; return float(q.o) + clampf((v.p.x / (2 * hx) + 0.5f) * float(q.n) - 0.5f, 0.0f, float(q.n) - 1.001f); };
        shell.bind(kFieldGas, chamber);
        a.part("silencer", std::move(shell), gExhaust, kClip | kCasing, cThin).fit = Fit::Stock; a.parts.back().explode = lift;
        Sdf g(kStainless, kStainless);
        g.box(Sdf::Add, translate(0, m.y, wall), {hx - 0.0030f, hy - 0.0030f, 0.0012f}, 0.0004f);
        for (int k = -1; k < 2; k += 2) g.cyl(Sdf::Add, {float(k) * 0.30f * 2 * hx, m.y, wall - 0.5f * float(s.transferLen)}, {float(k) * 0.30f * 2 * hx, m.y, wall + 0.5f * float(s.transferLen)}, 0.5f * float(s.transferDia) + 0.0014f);
        g.cyl(Sdf::Add, {0, m.y, wall - 0.004f}, {0, m.y, m.z + hz - 0.001f}, rp);
        for (int k = -1; k < 2; k += 2) g.cyl(Sdf::Sub, {float(k) * 0.30f * 2 * hx, m.y, wall - 0.06f}, {float(k) * 0.30f * 2 * hx, m.y, wall + 0.06f}, 0.5f * float(s.transferDia));
        g.cyl(Sdf::Sub, {0, m.y, wall - 0.02f}, {0, m.y, m.z + hz + 0.02f}, rp - kWall);
        for (int j = 0; j < 5; ++j) for (int q = 0; q < 10; ++q) { const float w = 2 * kPiF * (float(q) + 0.5f * float(j & 1)) / 10, zz = mixf(wall + 0.014f, m.z + hz - 0.020f, float(j) / 4); g.cyl(Sdf::Sub, {rp * 0.8f * std::cos(w), m.y + rp * 0.8f * std::sin(w), zz}, {rp * 1.2f * std::cos(w), m.y + rp * 1.2f * std::sin(w), zz}, 0.0046f); }
        Mesh in = meshSdf(g, {0.0014f, 0.00010f, 28, 0.0009f, false});
        in.bind(kFieldGas, chamber);
        Part& q = a.part("muffler internals", std::move(in), gExhaust, kClip, cThin); q.fit = Fit::Stock; q.explode = lift;
        Mesh flap = cylinder(rp - kWall - 0.0006f, 0.0018f, 36, 0.0003f).paint(kDarkSteel).transformed(translate(0, -0.0009f, 0));
        flap.append(cylinder(0.0034f, 2 * rp + 0.012f, 14, 0.0004f).paint(kSteel), alignY({0, 0, -rp - 0.006f}, {0, 0, 1}));
        Part& v = a.part("bypass flap", std::move(flap), gExhaust, kClip, cSteel);      // turns about its local Y: shut across the pipe, open along it
        v.anim = Anim::Flap; v.fit = Fit::Stock; v.explode = lift; v.rest = Xform{{0, 0, 1}, {0, 1, 0}, {-1, 0, 0}, {0, m.y, wall + 0.004f}};
        { Mesh& fm = a.meshes[size_t(v.mesh)]; const Xform turn{{0, 1, 0}, {-1, 0, 0}, {0, 0, 1}, {}}; Mesh w; w.append(fm, turn); Xform up{{1, 0, 0}, {0, 0, 1}, {0, -1, 0}, {}}; Mesh z; for (auto& x : w.v) (void)x; z.append(w, up); fm = std::move(z); }
        Mesh tips;
        for (int k = 0; k < 2; ++k) {
            const Vec3 t = v3(L.tip[k]), u = v3(L.out);
            const Path p = makePath({t - u * float(s.tipLen), t}, 0.005f);
            Mesh w = sweep(p, [&](float x) { return rt + 0.0030f * smoothf(0.55f, 1.0f, x / p.len); }, kWall + 0.0004f, 44).paint(kStainless);
            w.bind(kFieldGas, c.cells(e.iTip[k], 0, p.len, 0, s.tipLen));
            tips.append(w);
            tips.append(ring(rt + 0.0024f, 0.0022f, 44, 10).paint(kStainless), p.frame(p.len));
            if (!k) a.openTail = p.len;
        }
        a.part("outlets", std::move(tips), gExhaust, kClip, cThin).fit = Fit::Stock; a.parts.back().explode = lift;
    }
    {   // The open pipe instead
        std::vector<RoutedTube> P(1);
        RoutedTube& q = P[0];
        q.p0 = end; q.d0 = back; q.p1 = v3(L.openTip); q.d1 = v3(L.out); q.length = float(s.throughLen + s.openTailLen); q.radius = rp;
        q.guide = {lerp(q.p0, q.p1, 0.5f) + Vec3{0.02f, -0.02f, 0}};
        RouterOptions w; w.points = 34; w.iterations = 900; w.straight = 0.030f; w.stiffEnds = true;
        w.push = [&](Vec3 p, float r) { return p.y < -0.2750f + r ? Vec3{0, 0.7f * (-0.2750f + r - p.y), 0} : Vec3{}; };
        route(P, w);
        judge(q);
        const Path p = spline(q.p, 0.005f);
        a.openTail = p.len;
        Mesh m = sweep(p, [&](float x) { return rp + 0.0040f * smoothf(p.len - 0.02f, p.len, x); }, kWall, 44).paint(kTitanium);
        const float in = float(s.throughLen);
        const auto f0 = c.cells(e.iExh[0], 0, in, s.pipeLen, s.pipeLen + s.throughLen), f1 = c.cells(e.iTip[0], in, p.len, 0, s.tipLen);
        m.bind(kFieldGas, [&](const Vertex& v) { return v.u < in ? f0(v) : f1(v); });
        for (float x : {0.05f, 0.18f, 0.31f}) m.append(bead(rp), p.frame(x));
        a.part("straight pipe", std::move(m), gExhaust, kClip, cThin).fit = Fit::Straight; a.parts.back().explode = lift;
    }
}

}  // namespace geo
