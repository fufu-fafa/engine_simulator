// The BMW's exhaust: four pipes down in front of the engine, the outer two into one and the inner two into another, a catalyst
// in each of those side by side under the sump, both into a short common pipe and a silencer of two chambers under the
// gearbox; from there one pipe through a second, packed silencer on the right. With the racing exhaust all of that makes way for one pipe that runs
// through a single packed silencer on the right. Straight-piped, catalysts and both silencers
// are gone and the common pipe runs on to a single open end.
#include "fittings.h"
#include "router.h"
#include "s1000rr.h"
#include "../render/renderer.h"

namespace geo {

using gfx::kClip;
using gfx::kCasing;

namespace {

constexpr float kInHead = 0.075f, kWall = 0.0012f, kGround = -0.2900f;

}  // namespace

void buildS1000rrExhaust(BuildContext& c) {
    const Datums& d = c.d;
    const v10::EngineSpec& s = c.s;
    const v10::Engine& e = c.e;
    const v10::Layout& L = c.lay;
    const S1000rrLines l(d);
    Assembly& a = c.a;
    const float r1 = 0.5f * float(s.primaryDia) + kWall, rs = 0.5f * float(s.secondaryDia) + kWall, rp = 0.5f * float(s.pipeDia) + kWall, rk = 0.5f * float(s.catDia) + kWall, rt = 0.5f * float(s.tipDia) + kWall, cone = 0.060f;
    Mesh tubes, beads, flanges, merges, studs;

    // --- Primaries: cylinders 1 and 4 meet on the right, 2 and 3 next to them, one pipe behind the other in either pair, so that
    // the one from cylinder 4 can cross over behind its neighbours' ---
    const float gap = r1 * 1.05f, apart = rk + 0.0010f;
    const Vec3 down = normalize({0, -0.75f, 0.66f}), behind = cross(down, Vec3{1, 0, 0}) * gap, hub[2] = {{apart, -0.1400f, -0.1850f}, {-apart, -0.1400f, -0.1850f}};
    // The points come out of a search for the widest bends that stay clear of engine, fans and each other for any length from
    // 425 to 470 mm: no bend is tighter than three times a tube's radius
    static const struct { float leadIn, leadOut; Vec3 via[3]; } course[4] = {
        {0.0247f, 0.0449f, {{0.1734f, 0.0415f, -0.2428f}, {0.1085f, 0.0152f, -0.2772f}, {0.1148f, -0.0987f, -0.2910f}}},
        {0.0580f, 0.0235f, {{0.0448f, 0.0874f, -0.2721f}, {0.0111f, -0.0432f, -0.2805f}, {-0.0526f, -0.0473f, -0.2312f}}},
        {0.0463f, 0.0354f, {{-0.0050f, 0.0621f, -0.2479f}, {-0.0427f, -0.0026f, -0.2719f}, {-0.0821f, -0.0928f, -0.2571f}}},
        {0.0418f, 0.0447f, {{-0.1217f, 0.0628f, -0.2187f}, {-0.0722f, 0.0136f, -0.2280f}, {0.0351f, -0.0006f, -0.2016f}}}};
    std::vector<RoutedTube> T(4);
    for (int i = 0; i < 4; ++i) {
        RoutedTube& q = T[size_t(i)];
        const Xform k = d.cyl(i);
        const int b = v10::secondaryOf(s, i);
        q.p0 = k.point(d.exFlange); q.d0 = k.dir(d.exDir);
        q.p1 = hub[b] + (i % 2 ? behind : -behind); q.d1 = down;
        q.length = float(s.primaryLen) - kInHead; q.radius = r1;
        bendAlong(q, course[i].leadIn, course[i].via, course[i].leadOut, 38);
    }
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
        for (float f : {0.05f, 0.38f, 0.72f}) { Mesh w = bead(r1, 0.0011f); w.bind(kFieldGas, c.cells(e.iPrimary[i], 0, 1, kInHead + f * path.len, kInHead + f * path.len + 0.001f)); beads.append(w, path.frame(f * path.len)); }
        const Xform k = d.cyl(i);                           // flange with two studs
        const Vec3 z = k.dir(d.exDir), x{1, 0, 0};
        const Xform w{x, cross(z, x), z, k.point(d.exFlange)};
        std::vector<Vec2> rim, hole;
        for (int j = 0; j < 44; ++j) { const float g = 2 * kPiF * float(j) / 44, cg = std::cos(g), sg = std::sin(g); rim.push_back({cg * 0.0245f + (cg > 0 ? 0.0085f : -0.0085f) * cg * cg, sg * 0.0226f}); hole.push_back({(r1 - kWall) * cg, (r1 - kWall) * sg}); }
        Mesh f = extrude(rim, 0.0070f, 0.0009f, {hole}).paint(kStainless);
        f.bind(kFieldGas, c.cells(e.iPrimary[i], 0, 1, kInHead, kInHead + 0.001f));
        flanges.append(f, w * translate(0, 0, 0.0004f));
        for (int j = -1; j < 2; j += 2) { studs.append(nut(0.0062f).paint(kBrass), w * translate(float(j) * 0.0277f, 0, 0.0074f) * rotX(kPiF / 2)); studs.append(cylinder(0.0030f, 0.018f, 12).paint(kSteel), w * translate(float(j) * 0.0277f, 0, 0.002f) * rotX(kPiF / 2)); }
    }

    // --- Two into one, twice over, then both side by side under the sump and into the common pipe ---
    const float z0 = float(L.muffler.z) - 0.5f * float(L.mufflerDepth), pipe = float(s.pipeLen), lc = float(s.collectorLen);
    const Vec3 back{0, 0, 1}, end{0, float(L.muffler.y), z0}, last = end - back * pipe;
    std::vector<RoutedTube> S(2);
    for (int b = 0; b < 2; ++b) {
        const size_t i0 = b ? 1 : 0, i1 = b ? 2 : 3;
        Mesh m = mergeTwo(T[i0].p1, T[i1].p1, r1, hub[b], down, rs, cone, 0.0032f);
        m.bind(kFieldGas, c.cells(e.iSecondary[b], 0, cone, 0, cone));
        merges.append(m);
        const float side = b ? -1.0f : 1.0f, half = rk + 0.0025f;      // apart from each other, for the catalysts
        RoutedTube& q = S[size_t(b)];
        q.p0 = hub[b] + down * cone; q.d0 = down; q.p1 = last + Vec3{side * 1.03f * rs, 0, 0}; q.d1 = back;
        q.length = float(s.secondaryLen) - cone; q.radius = rs;
        const Vec3 way[3] = {{side * half, -0.2430f, -0.1020f}, {side * half, -0.2510f, -0.0400f}, {side * half, -0.2330f, 0.0220f}};
        bendAlong(q, 0.034f, way, 0.034f, 40);
        judge(q);
    }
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
        const Xform f = path.frame(std::max(0.018f, c0 - 0.040f)); const Vec3 want{b ? -0.95f : 0.95f, -0.25f, 0}, n = normalize(want - f.Y * dot(want, f.Y));      // oxygen sensor ahead of the catalyst [P]
        studs.append(lathe({{0, 0}, {0.0082f, 0}, {0.0082f, 0.006f}, {0.0060f, 0.007f}, {0.0060f, 0.030f}, {0.0040f, 0.034f}, {0.0040f, 0.043f}, {0, 0.043f}}, 20).paint(kSteel), alignY(f.T + n * (rs - 0.001f), n));
    }
    Mesh col = mergeTwo(S[0].p1, S[1].p1, rs, last, back, rp, lc, 0.0032f);
    col.bind(kFieldGas, c.cells(e.iExh[0], 0, lc, 0, lc));
    merges.append(col);
    const Path common = makePath({last + back * lc, end}, 0.004f);
    { Mesh q = sweep(common, [&](float) { return rp; }, kWall, 44).paint(kStainless); q.bind(kFieldGas, c.cells(e.iExh[0], 0, common.len, lc, pipe)); tubes.append(q); }
    beads.append(bead(rp, 0.0018f), common.frame(common.len - 0.003f));
    a.pipeLen = common.len + lc; a.pipeBend = 1e9f;
    const Vec3 lift{0, -0.15f, 0};
    const auto part = [&](const char* n, Mesh m, int cap, Fit fit = Fit::Always) -> Part& { Part& p = a.part(n, std::move(m), gExhaust, kClip, cap); p.explode = lift; p.onEngine = true; p.fit = fit; return p; };
    part("exhaust tubes", std::move(tubes), cThin); part("exhaust welds", std::move(beads), -1); part("exhaust flanges", std::move(flanges), cThin); part("exhaust merges", std::move(merges), cThin); part("exhaust studs and sensors", std::move(studs), -1);
    part("catalyst shells", std::move(cats), cThin, Fit::Stock); part("catalyst bricks", std::move(bricks), cThin, Fit::Stock); part("pipes in place of the catalysts", std::move(plain), cThin, Fit::Modified);

    // --- First silencer: a box under the gearbox, cut in two by a wall. The pipe runs through the first chamber, its end full
    // of holes, to a valve in that wall; two short tubes lead from the first chamber to the second as well ---
    const Vec3 m = v3(L.muffler);
    const float hx = 0.5f * float(s.mufflerWidth), hy = 0.5f * float(L.mufflerHeight), hz = 0.5f * float(L.mufflerDepth), wall = m.z - hz + 2 * hz * float(s.mufflerIn);
    const Vec3 way = v3(L.out), leave{0.42f * 2 * hx, m.y, m.z + hz};      // where the last pipe comes out of it
    {
        Sdf f(kStainless, kStainless);
        f.box(Sdf::Add, translate(0, m.y, m.z), {hx, hy, hz}, 0.022f);
        for (int k = -2; k <= 2; ++k) f.capsule(Sdf::Add, {float(k) * 0.042f, m.y - hy + 0.0008f, m.z - hz + 0.030f}, {float(k) * 0.042f, m.y - hy + 0.0008f, m.z + hz - 0.030f}, 0.0030f, 0.0030f, 0.004f);
        f.box(Sdf::Sub, translate(0, m.y, m.z), {hx - 0.0022f, hy - 0.0022f, hz - 0.0022f}, 0.020f);
        f.cyl(Sdf::Sub, {0, m.y, m.z - hz - 0.02f}, {0, m.y, m.z - hz + 0.02f}, rp + 0.0002f);
        f.cyl(Sdf::Sub, leave - back * 0.03f, leave + back * 0.03f, rt + 0.0002f);
        Mesh shell = meshSdf(f, {0.0021f, 0.00012f, 28, 0.0009f, false});
        const v10::Pipe &A = e.net.pipes[size_t(e.iMufA)], &B = e.net.pipes[size_t(e.iMufB)];
        const auto chamber = [&](const Vertex& v) { const v10::Pipe& q = v.p.z < wall ? A : B; return float(q.o) + clampf((v.p.x / (2 * hx) + 0.5f) * float(q.n) - 0.5f, 0.0f, float(q.n) - 1.001f); };
        shell.bind(kFieldGas, chamber);
        a.part("silencer", std::move(shell), gExhaust, kClip | kCasing, cThin).fit = Fit::Stock; a.parts.back().explode = lift;
        Sdf g(kStainless, kStainless);
        g.box(Sdf::Add, translate(0, m.y, wall), {hx - 0.0030f, hy - 0.0030f, 0.0012f}, 0.0004f);
        for (int k = -1; k < 2; k += 2) g.cyl(Sdf::Add, {float(k) * 0.60f * hx, m.y, wall - 0.5f * float(s.transferLen)}, {float(k) * 0.60f * hx, m.y, wall + 0.5f * float(s.transferLen)}, 0.5f * float(s.transferDia) + 0.0014f);
        g.cyl(Sdf::Add, {0, m.y, m.z - hz + 0.001f}, {0, m.y, wall + 0.004f}, rp);
        for (int k = -1; k < 2; k += 2) g.cyl(Sdf::Sub, {float(k) * 0.60f * hx, m.y, wall - 0.06f}, {float(k) * 0.60f * hx, m.y, wall + 0.06f}, 0.5f * float(s.transferDia));
        g.cyl(Sdf::Sub, {0, m.y, m.z - hz - 0.02f}, {0, m.y, wall + 0.02f}, rp - kWall);
        for (int j = 0; j < 5; ++j) for (int q = 0; q < 10; ++q) { const float w = 2 * kPiF * (float(q) + 0.5f * float(j & 1)) / 10, zz = mixf(m.z - hz + 0.020f, wall - 0.014f, float(j) / 4); g.cyl(Sdf::Sub, {rp * 0.8f * std::cos(w), m.y + rp * 0.8f * std::sin(w), zz}, {rp * 1.2f * std::cos(w), m.y + rp * 1.2f * std::sin(w), zz}, 0.0046f); }
        Mesh in = meshSdf(g, {0.0014f, 0.00010f, 28, 0.0009f, false});
        in.bind(kFieldGas, chamber);
        Part& q = a.part("muffler internals", std::move(in), gExhaust, kClip, cThin); q.fit = Fit::Stock; q.explode = lift;
        // The power valve turns about an upright shaft: shut across the pipe, open along it
        Mesh flap = cylinder(rp - kWall - 0.0006f, 0.0018f, 36, 0.0003f).paint(kDarkSteel).transformed(alignY({0, 0, -0.0009f}, {0, 0, 1}));
        flap.append(cylinder(0.0034f, 2 * rp + 0.012f, 14, 0.0004f).paint(kSteel), translate(0, -rp - 0.006f, 0));
        Part& v = a.part("bypass flap", std::move(flap), gExhaust, kClip, cSteel);
        v.anim = Anim::Flap; v.fit = Fit::Stock; v.explode = lift; v.rest = translate(0, m.y, wall - 0.004f);
    }

    // --- One pipe on, through the second silencer: a can full of packing around a stretch full of holes ---
    {
        const float straight = 0.150f;                      // of its length before the can, which stands in line with the outlet
        const Vec3 tip = v3(L.tip[0]);
        std::vector<RoutedTube> P(1);
        RoutedTube& q = P[0];
        q.p0 = leave; q.d0 = back; q.p1 = tip - way * (float(s.tipLen) - straight); q.d1 = way; q.length = straight; q.radius = rt;
        const Vec3 a1 = q.p0 + back * 0.050f, a2 = q.p1 - way * 0.050f, via[3] = {a1, (a1 + a2) * 0.5f, a2};
        bendAlong(q, 0.025f, via, 0.025f, 24);
        judge(q);
        std::vector<Vec3> pts = q.p;
        for (int k = 1; k <= 20; ++k) pts.push_back(q.p1 + way * ((float(s.tipLen) - straight) * float(k) / 20));
        const Path p = spline(pts, 0.005f);
        Mesh t = sweep(p, [&](float x) { return rt + 0.0025f * smoothf(p.len - 0.02f, p.len, x); }, kWall, 40).paint(kStainless);
        t.bind(kFieldGas, c.cells(e.iTip[0], 0, p.len, 0, s.tipLen));
        for (float x : {0.010f, 0.120f}) t.append(bead(rt), p.frame(x));
        const float len = float(s.mufLen), R = std::sqrt(float(s.mufVol) / (len * kPiF) + rt * rt), x0 = float(s.mufStart);
        const Xform at = p.frame(x0);
        const Vec3 up = normalize(Vec3{0, 1, 0} - way * way.y), sideways = cross(up, way);
        const std::vector<Vec2> prof = {{rt + 0.0004f, 0}, {R - 0.022f, 0.0040f}, {R - 0.004f, 0.0180f}, {R, 0.0300f}, {R, len - 0.0140f}, {R + 0.0016f, len - 0.0120f}, {R + 0.0016f, len - 0.0020f}, {R - 0.002f, len}, {R - 0.012f, len - 0.0040f}, {rt + 0.0004f, len - 0.0060f},
                                        {rt + 0.0004f, len - 0.0076f}, {R - 0.0128f, len - 0.0058f}, {R - 0.0016f, len - 0.0150f}, {R - 0.0016f, 0.0305f}, {R - 0.0054f, 0.0190f}, {R - 0.0226f, 0.0056f}, {rt + 0.0004f, 0.0016f}};
        Mesh can = lathe(prof, 64).paint(kTitanium);
        for (auto& v : can.v) v.u = v.p.y;
        can.bind(kFieldGas, c.cells(e.iMufR, 0, len, 0, len));
        for (auto& v : can.v) {                             // higher than wide
            const float k = smoothf(rt + 0.004f, R - 0.014f, std::hypot(v.p.x, v.p.z)), sx = mixf(1, 0.86f, k), sz = mixf(1, 1.16f, k);
            v.p.x *= sx; v.p.z *= sz; v.n = normalize(Vec3{v.n.x / sx, v.n.y, v.n.z / sz});
        }
        a.part("link pipe and outlet", std::move(t), gExhaust, kClip, cThin).fit = Fit::Stock; a.parts.back().explode = lift;
        a.part("rear silencer", can.transformed(Xform{sideways, way, up, at.T}), gExhaust, kClip | kCasing, cThin).fit = Fit::Stock; a.parts.back().explode = lift;
        Mesh strap;                                         // band and bracket to the footrest plate
        const Vec3 mid = at.T + way * (0.60f * len);
        strap.append(tube(R + 0.0032f, R + 0.0010f, 0.0160f, 64, 0.0005f).paint(kPlastic).transformed(translate(0, -0.0080f, 0)), Xform{sideways * 0.86f, way, up * 1.16f, mid});
        strap.append(box({0.0040f, 0.0320f, 0.0110f}, 0.002f).paint(kMachined), translate(mid + up * (1.16f * R + 0.0310f)));
        strap.append(hexBolt(0.0070f).paint(kSteel), alignY(mid + up * (1.16f * R + 0.0500f) + Vec3{0.0040f, 0, 0}, {1, 0, 0}));
        a.part("rear silencer bracket", std::move(strap), gExhaust, 0).fit = Fit::Stock; a.parts.back().explode = lift;
    }
    {   // Racing exhaust: one pipe out to the right and up, straight through a single silencer
        const float len = float(s.race.canLen), R = canRadius(s.race.canVol, s.race.canLen, rp), in = float(s.throughLen), rest = float(s.race.tailLen - s.race.canStart) + 0.030f;
        const Vec3 tip = v3(L.raceTip[0]);
        std::vector<RoutedTube> P(1);
        RoutedTube& q = P[0];
        q.p0 = end; q.d0 = back; q.p1 = tip - way * rest; q.d1 = way; q.length = in + float(s.race.tailLen) - rest; q.radius = rp;
        const Vec3 a1 = q.p0 + back * 0.120f, a2 = q.p1 - way * 0.110f;
        bendAlong(q, 0.050f, {a1, (a1 + a2) * 0.5f, a2}, 0.050f, 34);
        judge(q);
        std::vector<Vec3> pts = q.p;
        for (int k = 1; k <= 24; ++k) pts.push_back(q.p1 + way * (rest * float(k) / 24));
        const Path p = spline(pts, 0.005f);
        a.raceTail = p.len;
        Mesh t = sweep(p, [&](float x) { return rp + 0.0035f * smoothf(p.len - 0.02f, p.len, x); }, kWall, 44).paint(kTitanium);
        const auto f0 = c.cells(e.iExh[0], 0, in, s.pipeLen, s.pipeLen + s.throughLen), f1 = c.cells(e.iTip[0], in, p.len, 0, e.net.pipes[size_t(e.iTip[0])].def.length);
        t.bind(kFieldGas, [&](const Vertex& v) { return v.u < in ? f0(v) : f1(v); });
        for (float x : {0.05f, 0.17f, 0.30f}) t.append(bead(rp).paint(kTitanium), p.frame(x));
        const Vec3 up = normalize(Vec3{0, 1, 0} - way * way.y);
        const Xform at{cross(up, way), way, up, p.frame(in + float(s.race.canStart)).T};
        Mesh can = canShell(rp, R, len, kTitanium);
        for (auto& v : can.v) v.u = v.p.y;
        can.bind(kFieldGas, c.cells(e.iMufR, 0, len, 0, e.net.pipes[size_t(e.iMufR)].def.length));
        a.part("racing exhaust", std::move(t), gExhaust, kClip, cThin).fit = Fit::Race; a.parts.back().explode = lift;
        a.part("racing silencer", can.transformed(at), gExhaust, kClip | kCasing, cThin).fit = Fit::Race; a.parts.back().explode = lift;
        a.part("racing silencer strap", canStrap(R).transformed(at * translate(0, 0.55f * len, 0)), gExhaust, 0).fit = Fit::Race; a.parts.back().explode = lift;
        Stand st{{}, float(L.floorY)};                      // it hangs from a gallows, as the stock one does
        const Vec3 h = at.point({0, 0.55f * len, R + 0.0280f});
        st.post(h.x + 0.1150f, h.z, h.y + 0.0100f); st.beam({h.x - 0.0060f, h.y, h.z}, {h.x + 0.1200f, h.y, h.z}, 0.0085f);
        a.part("racing silencer stand", std::move(st.m), gStand, 0).fit = Fit::Race;
    }
    {   // The open pipe instead of all that
        std::vector<RoutedTube> P(1);
        RoutedTube& q = P[0];
        q.p0 = end; q.d0 = back; q.p1 = v3(L.openTip); q.d1 = way; q.length = float(s.throughLen + s.openTailLen); q.radius = rp;
        q.guide = {lerp(q.p0, q.p1, 0.5f) + Vec3{0.01f, -0.02f, 0}};
        RouterOptions w; w.points = 34; w.iterations = 900; w.straight = 0.030f; w.stiffEnds = true;
        w.push = [&](Vec3 p, float r) { return p.y < kGround + r ? Vec3{0, 0.7f * (kGround + r - p.y), 0} : Vec3{}; };
        route(P, w);
        judge(q);
        const Path p = spline(q.p, 0.005f);
        a.openTail = p.len;
        Mesh t = sweep(p, [&](float x) { return rp + 0.0040f * smoothf(p.len - 0.02f, p.len, x); }, kWall, 44).paint(kTitanium);
        const float in = float(s.throughLen);
        const auto f0 = c.cells(e.iExh[0], 0, in, s.pipeLen, s.pipeLen + s.throughLen), f1 = c.cells(e.iTip[0], in, p.len, 0, s.tipLen);
        t.bind(kFieldGas, [&](const Vertex& v) { return v.u < in ? f0(v) : f1(v); });
        for (float x : {0.05f, 0.20f, 0.36f, 0.48f}) t.append(bead(rp), p.frame(std::min(x, p.len - 0.03f)));
        a.part("straight pipe", std::move(t), gExhaust, kClip, cThin).fit = Fit::Straight; a.parts.back().explode = lift;
    }
}

}  // namespace geo
