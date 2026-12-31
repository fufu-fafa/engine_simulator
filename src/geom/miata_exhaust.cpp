// The Miata's exhaust: a 4-2-1 header down the right side of the engine, a flexible joint, one wide pipe under the floor with
// a resonator and a muffler around it, one outlet at the right rear. Straight-piped, the two cans are simply not there.
#include "fittings.h"
#include "router.h"
#include "../render/renderer.h"

namespace geo {

using gfx::kClip;

namespace {

constexpr float kInHead = 0.075f, kWall = 0.0015f;

Mesh bead(float r, float t = 0.0016f) { return ring(r + 0.0002f, t, 40, 8).paint(kStainless); }

// Several tubes melting into one: from and dirs at the inlets, all ending in a cone along ax
Mesh merge(const std::vector<Vec3>& from, float rIn, Vec3 hub, Vec3 ax, float rOut, float len) {
    Sdf f(kStainless, kStainless);
    const auto bundle = [&](Sdf::Mode m, float in) {
        f.begin();
        for (const Vec3& p : from) f.capsule(Sdf::Add, p - ax * (in > 0 ? 0.02f : 0.0f), hub + ax * (len * 0.80f) + (p - hub) * 0.16f, rIn + 0.0008f - in, rOut * 0.90f - in, in > 0 ? 0.0f : 0.007f);
        f.capsule(Sdf::Add, hub + ax * (len * 0.60f), hub + ax * (len + 0.03f), rOut + 0.0030f - in, rOut + 0.0002f - in, 0.010f);
        f.end(m);
    };
    bundle(Sdf::Add, 0);
    // A collar around both tubes, solid between them, or their thin walls would run out into a ragged edge where they meet
    const Vec3 apart = normalize(from.back() - from.front());
    const float gap = 0.5f * length(from.back() - from.front()), R = rIn + 0.0024f;
    std::vector<Vec2> rim;
    for (int k = 0; k <= 20; ++k) { const float g = -kPiF / 2 + kPiF * float(k) / 20; rim.push_back({gap + R * std::cos(g), R * std::sin(g)}); }
    for (int k = 0; k <= 20; ++k) { const float g = kPiF / 2 + kPiF * float(k) / 20; rim.push_back({-gap + R * std::cos(g), R * std::sin(g)}); }
    f.prism(Sdf::Add, Xform{apart, cross(ax, apart), ax, hub + ax * 0.006f}, rim, 0.016f, 0.0015f, 0.006f);
    bundle(Sdf::Sub, 0.0022f);
    f.half(Sdf::And, ax, dot(ax, hub) + len).half(Sdf::And, -ax, -dot(ax, hub) + 0.010f);
    Mesh m = meshSdf(f, {0.0016f, 0.00010f});
    for (auto& v : m.v) v.u = dot(v.p - hub, ax);
    return m;
}

// Keeps the header clear of block, bedplate, oil filter, bell housing and ground
Vec3 clear(const Datums& d, float floorY, Vec3 p, float r) {
    Vec3 out;
    const float need = r + 0.009f;
    if (std::fabs(p.x) < d.half + 0.03f) {
        const float wall = p.y > d.deck - 0.02f ? 0.084f : p.y > 0.11f ? 0.0660f : 0.1120f;      // the engine's right side, by height
        if (p.y > -0.18f && p.y < d.deck + 0.10f && p.z < wall + need) out.z += wall + need - p.z;
    }
    const auto rod = [&](Vec3 a, Vec3 b, float R) {             // out of a cylinder
        const float t = clampf(dot(p - a, b - a) / dot(b - a, b - a), 0, 1);
        const Vec3 o = p - lerp(a, b, t); const float l = length(o);
        if (l < R + need && l > 1e-5f) out += o * ((R + need - l) / l);
    };
    rod({0.132f, 0.030f, 0.10f}, {0.132f, 0.030f, 0.205f}, 0.036f);
    if (p.x < d.rearX + 0.01f && p.x > d.rearX - 0.20f) { const Vec3 o{0, p.y, p.z}; const float l = length(o); if (l < 0.165f + need) out += o * ((0.165f + need - l) / l); }
    if (p.y < floorY + 0.20f + r) out.y += floorY + 0.20f + r - p.y;
    return out * 0.7f;
}

}  // namespace

void buildMiataExhaust(BuildContext& c) {
    const Datums& d = c.d;
    const v10::EngineSpec& s = c.s;
    const v10::Engine& e = c.e;
    const v10::Layout& L = c.lay;
    Assembly& a = c.a;
    const float r1 = 0.5f * float(s.primaryDia) + kWall, r2 = 0.5f * float(s.primaryDia2) + kWall, rs = 0.5f * float(s.secondaryDia) + kWall, rc = 0.5f * float(s.collectorDia) + kWall, rp = 0.5f * float(s.pipeDia) + kWall;
    const uint32_t cut = kClip;
    const Vec3 lift{0, -0.04f, 0.26f};                           // away from the engine in the exploded view
    const float hx = -0.050f;                                    // the pairs meet a little behind the middle
    Mesh tubes, beads, flanges, merges, studs;

    // --- Primaries. Cylinders 1 and 4 meet, and 2 and 3: they fire half a cycle apart ---
    const float yLen = 0.070f;
    const Vec3 down = normalize({0, -0.995f, 0.10f});
    const float drop = 0.040f - 0.7f * (float(s.primaryLen) - 0.450f);      // longer tubes reach further down, or they would have to coil
    const Vec3 hub[2] = {{hx, drop, 0.266f}, {hx, drop, 0.208f}};      // four tubes in a square, as in the real one
    std::vector<RoutedTube> T(4);
    for (int i = 0; i < 4; ++i) {
        RoutedTube& q = T[size_t(i)];
        const int b = i == 0 || i == 3 ? 0 : 1;
        const float gap = r2 * 1.04f;
        q.p0 = d.exFlange + Vec3{d.cylX(i), 0, 0}; q.d0 = d.exDir;
        q.p1 = hub[b] + Vec3{i < 2 ? gap : -gap, 0, 0}; q.d1 = down;
        q.length = float(s.primaryLen) - kInHead; q.radius = r2;
        q.guide = {q.p0 + Vec3{(b ? 0.35f : 0.05f) * (q.p1.x - q.p0.x), -0.030f, 0.085f}, lerp(q.p0, q.p1, 0.62f) + Vec3{0, 0.020f, 0.055f}};
    }
    RouterOptions o; o.points = 40; o.iterations = 2600; o.gap = 0.005f; o.straight = 0.022f;
    o.push = [&](Vec3 p, float r) { return clear(d, float(L.floorY), p, r); };
    route(T, o);
    a.headerGap = minimumGap(T); a.headerBend = 1e9f;
    const float step = 0.55f * float(s.primaryLen) - kInHead;      // where the bore steps up
    for (int i = 0; i < 4; ++i) {
        a.headerBend = std::min(a.headerBend, minimumBend(T[size_t(i)].p));
        const Path path = spline(T[size_t(i)].p, 0.005f);
        a.headers[size_t(i)] = path.p; a.headerLen[i] = path.len + kInHead;
        Mesh q = sweep(path, [&](float x) { return mixf(r1, r2, smoothf(step, step + 0.010f, x)); }, kWall, 30).paint(kStainless);
        q.bind(kFieldGas, c.cells(e.iPrimary[i], 0, path.len, kInHead, s.primaryLen));
        tubes.append(q);
        for (float f : {0.06f, 0.36f, step / path.len + 0.02f, 0.80f}) { const float x = f * path.len; Mesh w = bead(x < step ? r1 : r2, 0.0012f); w.bind(kFieldGas, c.cells(e.iPrimary[i], 0, 1, kInHead + x, kInHead + x + 0.001f)); beads.append(w, path.frame(x)); }
    }
    {   // One thick flange across all four ports
        const Vec3 z = d.exDir;
        const Xform w{{1, 0, 0}, normalize(cross(z, {1, 0, 0})), z, d.exFlange};
        const float ex = d.half - 0.024f;
        std::vector<Vec2> rim;
        for (int q = 0; q < 2; ++q) for (int k = 0; k <= 48; ++k) {      // waisted between the ports
            const float x = mixf(-ex, ex, float(q ? 48 - k : k) / 48), y = 0.0245f + 0.0055f * std::cos(2 * kPiF * (x / d.pitch - 0.5f));
            rim.push_back({x, q ? y : -y});
        }
        std::vector<std::vector<Vec2>> holes;
        for (int i = 0; i < 4; ++i) { std::vector<Vec2> h; for (int k = 0; k < 40; ++k) { const float g = 2 * kPiF * float(k) / 40; h.push_back({d.cylX(i) + (r1 - kWall) * std::cos(g), (r1 - kWall) * std::sin(g)}); } holes.push_back(h); }
        Mesh f = extrude(rim, 0.0110f, 0.0012f, holes).paint(kStainless);
        f.bind(kFieldGas, c.cells(e.iPrimary[1], 0, 1, kInHead, kInHead + 0.001f));
        flanges.append(f, w * translate(0, 0, 0.0004f));
        for (int j = 0; j <= d.throws; ++j) {
            const float x = clampf(d.mainX(j), -ex + 0.014f, ex - 0.014f), y = j & 1 ? 0.0150f : -0.0150f;
            studs.append(nut(0.0080f).paint(kBrass), w * translate(x, y, 0.0116f) * rotX(kPiF / 2)); studs.append(cylinder(0.0038f, 0.024f, 12).paint(kSteel), w * translate(x, y, 0.003f) * rotX(kPiF / 2));
        }
    }

    // --- Two into one, twice over; the second pair turns to the rear side by side ---
    const Vec3 back = normalize({-1.0f, -0.03f, -0.05f});
    const float longer = float(s.secondaryLen) - 0.34f;
    const Vec3 last{hx - 0.158f - 1.0f * longer, drop - 0.226f - 0.20f * longer, 0.222f};      // where the secondaries meet
    std::vector<RoutedTube> S(2);
    for (int b = 0; b < 2; ++b) {
        std::vector<Vec3> in;
        for (int i = 0; i < 4; ++i) if ((i == 0 || i == 3 ? 0 : 1) == b) in.push_back(T[size_t(i)].p1);
        Mesh m = merge(in, r2, hub[b], down, rs, yLen);
        m.bind(kFieldGas, c.cells(e.iSecondary[b], 0, yLen, 0, yLen));
        merges.append(m);
        RoutedTube& q = S[size_t(b)];
        q.p0 = hub[b] + down * yLen; q.d0 = down; q.p1 = last + Vec3{0, 0, b ? -1.03f * rs : 1.03f * rs}; q.d1 = back;
        q.length = float(s.secondaryLen) - yLen; q.radius = rs;
        q.guide = {q.p0 + Vec3{-0.015f, -0.09f, 0}, q.p1 + Vec3{0.09f, 0.015f, 0}};
    }
    o.points = 34; o.iterations = 1600; o.straight = 0.020f;
    route(S, o);
    a.headerGap = std::min(a.headerGap, minimumGap(S));
    for (int b = 0; b < 2; ++b) {
        const Path path = spline(S[size_t(b)].p, 0.005f);
        a.secondaryLen = path.len + yLen;
        Mesh q = sweep(path, [&](float) { return rs; }, kWall, 30).paint(kStainless);
        q.bind(kFieldGas, c.cells(e.iSecondary[b], 0, path.len, yLen, s.secondaryLen));
        tubes.append(q);
        for (float f : {0.02f, 0.5f, 0.98f}) { Mesh w = bead(rs, 0.0013f); w.bind(kFieldGas, c.cells(e.iSecondary[b], 0, 1, yLen + f * path.len, yLen + f * path.len + 0.001f)); beads.append(w, path.frame(f * path.len)); }
    }
    const float lc = float(s.collectorLen);
    Mesh col = merge({S[0].p1, S[1].p1}, rs, last, back, rc, lc);
    col.bind(kFieldGas, c.cells(e.iExh[0], 0, lc, 0, lc));
    merges.append(col);
    const auto header = [&](const char* n, Mesh m, int cap) { Part& p = a.part(n, std::move(m), gExhaust, cut, cap); p.explode = lift; p.onEngine = true; };
    header("header tubes", std::move(tubes), cThin); header("header welds", std::move(beads), -1); header("header flange", std::move(flanges), cThin); header("header merges", std::move(merges), cThin); header("header studs", std::move(studs), -1);

    // --- Pipe under the car, routed to its exact simulated length ---
    std::vector<RoutedTube> P(1);
    const Vec3 mu = v3(L.muffler), end{float(L.tip[0].x + s.tipLen), mu.y, mu.z};
    {
        RoutedTube& q = P[0];
        q.p0 = last + back * lc; q.d0 = {-1, 0, 0}; q.p1 = end; q.d1 = {-1, 0, 0};
        q.length = float(s.pipeLen) - lc; q.radius = rp;
        const float y = float(L.subMuffler.y), z = float(L.subMuffler.z), axle = float(L.rearDiff.x);
        q.guide = {{-0.90f, y, 0.16f}, {-1.12f, y, z}, {-1.55f, y, z}, {axle + 0.26f, y, 0.18f}, {axle, y, 0.26f}, {axle - 0.20f, 0.5f * (y + mu.y), mu.z - 0.02f}};
        o = RouterOptions(); o.points = 80; o.iterations = 2600; o.straight = 0.48f;
        o.push = [&, y, z, axle](Vec3 p, float r) {
            Vec3 v;
            if (p.x < -1.05f && p.x > -1.60f) v = Vec3{0, (y - p.y) * 0.05f, (z - p.z) * 0.05f};                    // straight through the tunnel
            if (std::fabs(p.x - axle) < 0.15f) { v.y += (y - p.y) * 0.05f; if (p.z < 0.24f) v.z += (0.24f - p.z) * 0.1f; }     // under the drive shaft, past the differential
            if (p.y < float(L.floorY) + 0.18f + r) v.y += float(L.floorY) + 0.18f + r - p.y;
            return v;
        };
        route(P, o);
        a.pipeBend = minimumBend(P[0].p); a.pipeLen = developedLength(P[0].p) + lc;
    }
    const Path path = spline(P[0].p, 0.006f);
    const auto arc = [&](double x) { return float(x) - lc; };      // from the simulated pipe's coordinate to this path's
    const auto bindP = c.cells(e.iExh[0], 0, path.len, lc, s.pipeLen);
    const float f0 = arc(0.20), f1 = arc(0.36), w0 = arc(s.flexEnd), w1 = arc(s.flexEnd + 0.06);
    Mesh pipe = sweep(path, [&](float x) { return mixf(rc, rp, smoothf(w0, w1, x)); }, kWall, 44).paint(kStainless);
    pipe.bind(kFieldGas, bindP);
    a.part("exhaust pipe", std::move(pipe), gExhaust, cut, cThin);
    Mesh flex = sweep(path, [&](float x) { const float m = std::min(x - f0, f1 - x); return rc + 0.0040f + 0.0060f * smoothf(0.0f, 0.022f, m) + 0.0011f * std::sin(x * 2 * kPiF / 0.0065f) * smoothf(0.018f, 0.026f, m); }, 0.0020f, 48, f0, f1).paint(kBraid);
    flex.bind(kFieldGas, bindP);
    Mesh hw;
    for (float x : {f0, f1}) hw.append(tube(rc + 0.0058f, rc + 0.0002f, 0.0140f, 44, 0.0006f).paint(kStainless), path.frame(x) * translate(0, -0.0070f, 0));
    a.part("flexible joint", std::move(flex), gExhaust, cut, cThin);
    for (float x : {arc(0.12), arc(0.78), arc(s.mufStart - 0.10)}) {          // two-bolt flanges with their gaskets
        const Xform f = path.frame(x);
        const float r = x < w0 ? rc : rp;
        std::vector<Vec2> rim, hole;
        for (int k = 0; k < 48; ++k) { const float g = 2 * kPiF * float(k) / 48, cg = std::cos(g), sg = std::sin(g); rim.push_back({cg * (r + 0.0100f) + (cg > 0 ? 0.0200f : -0.0200f) * cg * cg * cg * cg, sg * (r + 0.0085f)}); hole.push_back({(r + 0.0002f) * cg, (r + 0.0002f) * sg}); }
        const Mesh pl = extrude(rim, 0.0090f, 0.0010f, {hole}).paint(kSteel).transformed(rotX(-kPiF / 2));
        hw.append(pl, f * translate(0, 0.0008f, 0)); hw.append(pl, f * translate(0, -0.0098f, 0));
        for (int k = -1; k < 2; k += 2) { hw.append(hexBolt(0.0085f).paint(kSteel), f * translate(float(k) * (r + 0.0205f), 0.0098f, 0)); hw.append(nut(0.0085f).paint(kSteel), f * translate(float(k) * (r + 0.0205f), -0.0098f, 0) * rotX(kPiF)); }
    }
    for (double x : {s.flexEnd, s.flexEnd + 0.06, 1.50, 1.80}) hw.append(bead(x < s.flexEnd + 0.01 ? rc : rp, 0.0015f), path.frame(arc(x)));
    {   // Oxygen sensor just behind the collector
        const Xform f = path.frame(arc(0.155)); const Vec3 n = normalize(Vec3{0, 0.85f, 0.5f});
        hw.append(lathe({{0, 0}, {0.0095f, 0}, {0.0095f, 0.007f}, {0.0070f, 0.008f}, {0.0070f, 0.036f}, {0.0045f, 0.040f}, {0.0045f, 0.050f}, {0, 0.050f}}, 20).paint(kSteel), alignY(f.T + n * (rc - 0.001f), n));
        hw.append(sweep(spline({f.T + n * (rc + 0.048f), f.T + n * (rc + 0.085f), f.T + n * (rc + 0.10f) + Vec3{0, 0.05f, 0.05f}, f.T + Vec3{0.02f, 0.20f, 0.16f}}), [](float) { return 0.0024f; }, 0, 8).paint(kRubber));
    }
    a.part("exhaust hardware", std::move(hw), gExhaust, cut);

    // --- Resonator and muffler: cans full of packing around the pipe, whose wall is full of holes inside them ---
    Mesh cans, canHw;
    const auto can = [&](double start, double len, double vol, int cells, int ribs, bool oval) {
        const float x0 = arc(start), x1 = arc(start + len);
        const float R = std::sqrt(float(vol / (len * v10::kPi)) + rp * rp);
        const float sx = oval ? 1.22f : 1.0f, sz = oval ? 0.82f : 1.0f;
        const Xform f0 = path.frame(x0), f1 = path.frame(x1);
        const Vec3 ax = normalize(f1.T - f0.T), up = normalize(Vec3{0, 1, 0} - ax * ax.y), side = cross(up, ax);
        std::vector<Vec2> prof = {{rp + 0.0004f, 0.0f}, {R - 0.012f, 0.0060f}, {R - 0.0020f, 0.0110f}, {R, 0.0180f}};
        for (int k = 1; k <= ribs; ++k) { const float y = float(len) * float(k) / float(ribs + 1); prof.push_back({R, y - 0.0060f}); prof.push_back({R + 0.0022f, y - 0.0025f}); prof.push_back({R + 0.0022f, y + 0.0025f}); prof.push_back({R, y + 0.0060f}); }
        const float l = float(len);
        for (const Vec2& v : {Vec2{R, l - 0.0180f}, Vec2{R - 0.0020f, l - 0.0110f}, Vec2{R - 0.012f, l - 0.0060f}, Vec2{rp + 0.0004f, l}, Vec2{rp + 0.0004f, l - 0.0016f}, Vec2{R - 0.0130f, l - 0.0078f}, Vec2{R - 0.0016f, l - 0.0190f}, Vec2{R - 0.0016f, 0.0190f}, Vec2{R - 0.0130f, 0.0078f}, Vec2{rp + 0.0004f, 0.0016f}}) prof.push_back(v);
        Mesh m = lathe(prof, 64).paint(kStainless);
        for (auto& v : m.v) v.u = v.p.y;
        m.bind(kFieldGas, c.cells(cells, 0, l, 0, len));
        const Xform w = Xform{side, ax, up, f0.T};
        for (auto& v : m.v) { const float rr = std::hypot(v.p.x, v.p.z), k = smoothf(rp + 0.004f, R - 0.012f, rr); v.p.x *= mixf(1, sx, k); v.p.z *= mixf(1, sz, k); v.n = normalize(Vec3{v.n.x / mixf(1, sx, k), v.n.y, v.n.z / mixf(1, sz, k)}); }
        cans.append(m, w);
        for (float x : {x0, x1}) canHw.append(bead(rp, 0.0020f), path.frame(x));
        return w * translate(0, 0.5f * l, 0);
    };
    can(s.subStart, s.subLen, s.subVol, e.iSub, 2, false);
    const Xform mid = can(s.mufStart, s.mufLen, s.mufVol, e.iMufA, 3, true);
    a.part("resonator and muffler", std::move(cans), gExhaust, cut, cThin).fit = Fit::Stock;
    const float hang = mu.y + 0.150f;
    for (int k = -1; k < 2; k += 2) { const Vec3 p = mid.T + Vec3{float(k) * 0.130f, 0.055f, 0.075f}; canHw.append(sweep(bentTube({p, {p.x, hang, p.z}, {p.x, hang, p.z + 0.055f}}, 0.014f), [](float) { return 0.0055f; }, 0, 12).paint(kSteel)); }
    a.part("can hardware", std::move(canHw), gExhaust, cut).fit = Fit::Stock;
    {   // Racing exhaust: no resonator, and one short round can in the muffler's place, from the same hooks
        const float x0 = arc(s.race.canStart), len = float(s.race.canLen), R = canRadius(s.race.canVol, s.race.canLen, rp);
        const Vec3 q0 = path.at(x0), ax = normalize(path.at(x0 + len) - q0), up = normalize(Vec3{0, 1, 0} - ax * ax.y);
        const Xform w{cross(up, ax), ax, up, q0};
        Mesh m = canShell(rp, R, len, kStainless), h;
        for (auto& v : m.v) v.u = v.p.y;
        m.bind(kFieldGas, c.cells(e.iMufA, 0, len, 0, e.net.pipes[size_t(e.iMufA)].def.length));
        a.part("racing silencer", m.transformed(w), gExhaust, cut, cThin).fit = Fit::Race;
        for (float x : {x0, x0 + len}) h.append(bead(rp, 0.0020f), path.frame(x));
        for (int k = -1; k < 2; k += 2) {
            const float y = clampf(dot(Vec3{mid.T.x + float(k) * 0.130f, 0, 0} - Vec3{q0.x, 0, 0}, ax), 0.050f, len - 0.050f);
            const Vec3 p = w.point({0, y, R - 0.0015f});
            h.append(sweep(bentTube({p, {p.x, hang, p.z}, {p.x, hang, mu.z + 0.130f}}, 0.014f), [](float) { return 0.0055f; }, 0, 12).paint(kSteel));
        }
        a.part("racing silencer hangers", std::move(h), gExhaust, cut).fit = Fit::Race;
    }

    // --- Outlet ---
    {
        const Path tp = makePath({end, v3(L.tip[0])}, 0.006f);
        const float r = 0.5f * float(s.tipDia) + kWall;
        Mesh t = sweep(tp, [&](float x) { return r + 0.0065f * smoothf(0.30f, 0.44f, x / tp.len); }, kWall + 0.0004f, 48).paint(kStainless);
        t.bind(kFieldGas, c.cells(e.iTip[0], 0, tp.len, 0, s.tipLen));
        t.append(ring(r + 0.0056f, 0.0028f, 48, 12).paint(kStainless), tp.frame(tp.len));
        a.part("tailpipe", std::move(t), gExhaust, cut, cThin);
        a.openTail = tp.len;
    }
    Mesh hang2;
    for (float x : {arc(1.45), arc(2.06)}) { const Vec3 p = path.at(x) + Vec3{0, rp - 0.001f, 0}; hang2.append(sweep(bentTube({p, p + Vec3{0, 0.050f, 0}, p + Vec3{0, 0.050f, 0.060f}}, 0.014f), [](float) { return 0.0055f; }, 0, 12).paint(kSteel)); }
    a.part("exhaust hangers", std::move(hang2), gExhaust, cut);

    // --- What carries it on display: low frames under the pipe, and a gallows for the muffler, which hangs as it does in the car ---
    Stand st{{}, float(L.floorY)};
    for (float x : {arc(0.84), arc(1.62)}) {
        const Vec3 p = path.at(x) - Vec3{0, rp + 0.0150f, 0};
        st.post(p.x, p.z - 0.13f, p.y); st.post(p.x, p.z + 0.13f, p.y); st.beam(p - Vec3{0, 0, 0.14f}, p + Vec3{0, 0, 0.14f}, 0.0100f);
        st.m.append(cylinder(0.0200f, 0.0090f, 24, 0.002f).paint(kRubber), translate(p + Vec3{0, 0.0070f, 0}));
    }
    for (int k = -1; k < 2; k += 2) { const float x = mid.T.x + float(k) * 0.130f; st.post(x, mu.z + 0.230f, hang + 0.010f); st.beam({x, hang, mu.z + 0.120f}, {x, hang, mu.z + 0.235f}, 0.0085f); }
    a.part("exhaust stand", std::move(st.m), gStand, 0);
    Mesh hooks;                                               // the bare pipe hangs from the same place
    for (int k = -1; k < 2; k += 2) {
        const Vec3 p = path.at(arc(s.mufStart + 0.5 * s.mufLen + k * 0.130)) + Vec3{0, rp - 0.001f, 0};
        hooks.append(sweep(bentTube({p, {p.x, hang, p.z}, {p.x, hang, mu.z + 0.130f}}, 0.014f), [](float) { return 0.0055f; }, 0, 12).paint(kSteel));
    }
    a.part("pipe hooks", std::move(hooks), gExhaust, cut).fit = Fit::Straight;
}

}  // namespace geo
