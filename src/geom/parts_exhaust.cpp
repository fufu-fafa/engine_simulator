// Exhaust: routed equal-length manifolds, merge collectors, catalysts, twin pipes through the tunnel, sub muffler,
// two-stage main muffler with its bypass flaps, three outlets. And what replaces most of that on a car with a racing exhaust,
// or a straight-piped one.
#include "assembly.h"
#include "fittings.h"
#include "router.h"
#include "../render/renderer.h"

namespace geo {

using gfx::kClip;

namespace {
constexpr float kInHead = 0.075f;      // port length inside the head
constexpr float kWall = 0.0012f;

// Weld bead around a pipe
Mesh bead(float r, float t = 0.0016f) { return ring(r + 0.0002f, t, 40, 8).paint(kStainless); }
}  // namespace

// Rough distance of a point to the outside of the engine, used to keep the manifolds clear of it.
static Vec3 clearEngine(const Datums& d, float floorY, Vec3 p, float r) {
    Vec3 out;
    const float need = r + 0.010f, side = p.z < 0 ? -1.0f : 1.0f;
    // Block and crankcase: capsule around the crank axis plus the leaning bank slab
    if (std::fabs(p.x) < d.half + 0.02f + r) {
        const float l = std::sqrt(p.y * p.y + p.z * p.z), c = 0.128f + need;
        if (l < c && l > 1e-5f) { out.y += p.y / l * (c - l); out.z += p.z / l * (c - l); }
        const Xform b = d.bankMirror(p.z < 0 ? 1 : 0);
        const float u = dot(p, b.Y), w = dot(p, b.Z), lim = u > d.deck + 0.066f ? 0.112f : 0.5f * d.B + 0.026f;
        if (u > 0.03f && u < d.deck + 0.17f && w < lim + need) out += b.Z * ((lim + need - w) * (u > d.deck + 0.004f && u < d.deck + 0.066f ? 0.25f : 1.0f));
    }
    // Bell housing
    if (p.x < d.rearX + 0.03f + r && p.x > d.rearX - 0.16f - r) { const float l = std::sqrt(p.y * p.y + p.z * p.z), c = 0.172f + need; if (l < c && l > 1e-5f) { out.y += p.y / l * (c - l); out.z += p.z / l * (c - l); } }
    // Engine bay: side members and ground clearance
    if (side * p.z > 0.470f - r) out.z -= side * (side * p.z - (0.470f - r));
    if (p.y < floorY + 0.29f + r) out.y += floorY + 0.29f + r - p.y;
    if (p.x > d.half + 0.02f - r) out.x -= p.x - (d.half + 0.02f - r);
    return out * 0.7f;
}

void buildExhaust(BuildContext& c) {
    const Datums& d = c.d;
    const v10::EngineSpec& s = c.s;
    const v10::Engine& e = c.e;
    const v10::Layout& L = c.lay;
    Assembly& a = c.a;
    const float rp = float(s.primaryDia) * 0.5f + kWall, rx = float(s.pipeDia) * 0.5f + kWall, developed = float(s.primaryLen) - kInHead;
    const Vec3 colDir = normalize({-1.0f, -0.10f, -0.14f});
    Mesh prim, flanges, merges, beads, studs;
    Vec3 colP[2], colD[2];

    // --- Manifolds. The right side is routed and mirrored, shifted by the bank stagger ---
    std::vector<RoutedTube> T(d.throws);
    // Everything below is laid out relative to the exhaust ports and scaled with the tube length, so other bank
    // angles, bores and primary lengths route themselves. Short primaries pull the collector forward.
    const Vec3 port = d.cyl(0).point(d.exFlange);
    const float grow = developed / 0.628f;
    Vec3 hub{d.rearX - 0.075f, port.y - 0.213f, port.z + 0.064f};
    while (hub.x < d.rearX + 0.16f && 1.07f * length(hub - port) > 0.985f * developed) hub.x += 0.005f;
    const float pr = rp / std::sin(kPiF / 5) * 1.05f;            // five tubes in a ring
    {
        const Vec3 ax = colDir, u = normalize(cross(ax, Vec3{0, 0, 1})), w = cross(ax, u);
        // One lane each: the front tube runs back along the block, the next two below and outside it, and the rear
        // pair first loops forward over the top to use up its length.
        const int slot[5] = {1, 2, 3, 4, 0};
        for (int t = 0; t < d.throws; ++t) {
            RoutedTube& q = T[size_t(t)];
            const Xform cy = d.cyl(2 * t);
            q.p0 = cy.point(d.exFlange); q.d0 = cy.dir(d.exDir);
            const float g = 2 * kPiF * (float(slot[t]) + 0.25f) / 5;
            q.p1 = hub + (u * std::cos(g) + w * std::sin(g)) * pr; q.d1 = ax;
            q.length = developed; q.radius = rp;
            const auto at = [&](float dx, float dy, float dz) { return q.p0 + Vec3{dx, dy, dz} * grow; };
            switch (t) {
                case 0: q.guide = {at(-0.03f, -0.108f, 0.062f), at(-0.16f, -0.198f, 0.032f), at(-0.36f, -0.218f, 0.024f)}; break;
                case 1: q.guide = {at(+0.01f, -0.103f, 0.092f), at(-0.02f, -0.223f, 0.107f), at(-0.14f, -0.303f, 0.087f), at(-0.30f, -0.288f, 0.067f)}; break;
                case 2: q.guide = {at(+0.03f, -0.073f, 0.122f), at(+0.05f, -0.173f, 0.172f), at(-0.03f, -0.263f, 0.167f), at(-0.17f, -0.273f, 0.127f)}; break;
                case 3: q.guide = {at(+0.03f, -0.048f, 0.122f), at(+0.11f, -0.078f, 0.182f), at(+0.12f, -0.153f, 0.217f), at(+0.02f, -0.198f, 0.202f), at(-0.10f, -0.203f, 0.142f)}; break;
                default: q.guide = {at(+0.03f, -0.033f, 0.102f), at(+0.13f, -0.013f, 0.142f), at(+0.18f, -0.078f, 0.152f), at(+0.10f, -0.133f, 0.132f), at(-0.02f, -0.153f, 0.092f)}; break;
            }
        }
        RouterOptions o; o.points = 42; o.iterations = 3600; o.gap = 0.007f;
        o.push = [&](Vec3 p, float r) { return clearEngine(d, float(L.floorY), p, r); };
        route(T, o);
        a.headerGap = minimumGap(T); a.headerBend = 1e9f;
        for (auto& q : T) a.headerBend = std::min(a.headerBend, minimumBend(q.p));
    }
    for (int b = 0; b < 2; ++b) {
        const Xform m = b ? translate(-d.stag, 0, 0) * scale({1, 1, -1}) : Xform{};
        for (int t = 0; t < d.throws; ++t) {
            const int i = 2 * t + b;
            std::vector<Vec3> pts;
            for (const Vec3& p : T[size_t(t)].p) pts.push_back(m.point(p));
            const Path path = spline(pts, 0.005f);
            a.headers[size_t(i)] = path.p; a.headerLen[i] = path.len + kInHead;
            Mesh q = sweep(path, [&](float) { return rp; }, kWall, 28).paint(kStainless);
            q.bind(kFieldGas, c.cells(e.iPrimary[i], 0, path.len, kInHead, s.primaryLen));
            prim.append(q);
            // Mandrel-bent sections are welded together every so often
            for (float f : {0.045f, 0.30f, 0.55f, 0.78f}) { Mesh w = bead(rp, 0.0011f); w.bind(kFieldGas, c.cells(e.iPrimary[i], 0, 1, kInHead + f * path.len, kInHead + f * path.len + 0.001f)); beads.append(w, path.frame(f * path.len)); }
            // Port flange with studs
            const Xform cy = d.cyl(i);
            const Vec3 z = cy.dir(d.exDir);
            const Xform w{cy.X, normalize(cross(z, cy.X)), z, cy.point(d.exFlange)};
            std::vector<Vec2> o, h;
            for (int k = 0; k < 44; ++k) { const float g = 2 * kPiF * float(k) / 44, x = std::cos(g), y = std::sin(g); o.push_back({x * 0.0325f + (x > 0 ? 0.0145f : -0.0145f) * x * x, y * 0.0290f}); h.push_back({(rp - kWall) * std::cos(g), (rp - kWall) * std::sin(g)}); }
            Mesh fl = extrude(o, 0.0095f, 0.0010f, {h}).paint(kStainless);
            fl.bind(kFieldGas, c.cells(e.iPrimary[i], 0, 1, kInHead, kInHead + 0.001f));
            flanges.append(fl, w * translate(0, 0, 0.0004f));
            for (int k = -1; k < 2; k += 2) { studs.append(nut(0.0078f).paint(kBrass), w * translate(float(k) * 0.0385f, 0, 0.0100f) * rotX(kPiF / 2)); studs.append(cylinder(0.0036f, 0.022f, 12).paint(kSteel), w * translate(float(k) * 0.0385f, 0, 0.002f) * rotX(kPiF / 2)); }
        }
        // Merge collector: five tubes melting into one cone
        const Vec3 h0 = m.point(hub), ax = m.dir(colDir);
        const float lc = float(s.collectorLen);
        Sdf f(kStainless, kStainless);
        auto bundle = [&](Sdf::Mode md, float in, float k) {
            f.begin();
            for (int t = 0; t < d.throws; ++t) f.capsule(Sdf::Add, m.point(T[size_t(t)].p1) - ax * (in > 0 ? 0.02f : 0.0f), h0 + ax * (lc * 0.86f) + (m.point(T[size_t(t)].p1) - h0) * 0.20f, rp + 0.0010f - in, rx * 0.86f - in, k);
            f.capsule(Sdf::Add, h0 + ax * (lc * 0.62f), h0 + ax * (lc + 0.03f), rx + 0.0040f - in, rx + 0.0002f - in, 0.012f);
            f.end(md);
        };
        bundle(Sdf::Add, 0, 0.007f);
        bundle(Sdf::Sub, 0.0024f, 0.007f);
        f.half(Sdf::And, ax, dot(ax, h0) + lc + 0.004f).half(Sdf::And, -ax, -dot(ax, h0) + 0.012f);
        Mesh q = meshSdf(f, {0.0016f, 0.00010f});
        for (auto& v : q.v) v.u = dot(v.p - h0, ax);
        q.bind(kFieldGas, c.cells(e.iExh[b], 0, lc, 0, lc));
        merges.append(q);
        colP[b] = h0 + ax * lc; colD[b] = ax;
    }
    const uint32_t cut = kClip;
    a.part("exhaust manifolds", std::move(prim), gExhaust, cut, cThin);
    a.part("manifold welds", std::move(beads), gExhaust, cut);
    a.part("port flanges", std::move(flanges), gExhaust, cut, cThin);
    a.part("merge collectors", std::move(merges), gExhaust, cut, cThin);
    a.part("manifold studs", std::move(studs), gExhaust, cut);

    // --- Pipes with catalysts, routed to their exact simulated length ---
    const Vec3 mu = v3(L.muffler);
    const float mx = 0.115f, my = 0.098f, mz = 0.5f * float(s.mufflerWidth) + 0.015f;       // muffler half sizes
    std::vector<RoutedTube> P(1);
    {
        RoutedTube& q = P[0];
        q.p0 = colP[0]; q.d0 = colD[0]; q.p1 = {mu.x + mx + 0.004f, mu.y - 0.028f, 0.205f}; q.d1 = {-1, 0, 0};
        q.length = float(s.pipeLen - s.collectorLen); q.radius = rx;
        const float ty = -0.155f;
        q.guide = {{colP[0].x - 0.30f, -0.10f, 0.185f}, {-0.92f, ty, 0.068f}, {-1.75f, ty, 0.068f}, {-2.05f, ty - 0.03f, 0.115f}, {-2.40f, ty + 0.01f, 0.20f}};
        RouterOptions o; o.points = 72; o.iterations = 3200; o.straight = float(s.catStart + s.catLen + 0.07 - s.collectorLen);
        o.push = [&](Vec3 p, float r) {
            Vec3 v;
            if (p.x < -0.80f && p.x > -1.85f) v = Vec3{0, (ty - p.y) * 0.05f, (0.068f - p.z) * 0.05f};              // run straight through the tunnel
            if (p.z < r + 0.010f) v.z += r + 0.010f - p.z;                                                   // stay on its own side
            if (p.x < -1.85f && p.x > -2.55f && p.y > -0.150f - r * 0) v.y -= (p.y + 0.150f) * 0.08f;                  // under the transaxle
            if (p.y < float(L.floorY) + 0.30f + r) v.y += float(L.floorY) + 0.30f + r - p.y;
            return v;
        };
        route(P, o);
        a.pipeBend = minimumBend(P[0].p); a.pipeLen = developedLength(P[0].p) + float(s.collectorLen);
    }
    Mesh pipes, cats, bricks, hw, silencerHw, open, openHw;      // hw: fittings that all exhausts share
    const float cs0 = float(s.catStart - s.collectorLen), cs1 = cs0 + float(s.catLen), rc = float(s.catDia) * 0.5f + kWall;
    const float ss = float(s.subStart - s.collectorLen), sl = float(s.subLen);
    Path pp[2];
    for (int b = 0; b < 2; ++b) {
        std::vector<Vec3> pts;
        for (Vec3 q : P[0].p) { if (b) { q.z = -q.z; q.x -= d.stag * smoothf(-1.6f, -0.6f, q.x); } pts.push_back(q); }
        pp[b] = spline(pts, 0.006f);
        const float len = pp[b].len;
        const auto bindP = c.cells(e.iExh[b], 0, len, s.collectorLen, s.pipeLen);
        Mesh q = sweep(pp[b], [&](float) { return rx; }, kWall, 40, 0, cs0 - 0.050f).paint(kStainless); q.bind(kFieldGas, bindP); pipes.append(q);
        q = sweep(pp[b], [&](float) { return rx; }, kWall, 40, cs1 + 0.050f, len).paint(kTitanium); q.bind(kFieldGas, bindP); pipes.append(q);
        // Catalyst can: cones, body with rolled ribs, honeycomb brick inside
        q = sweep(pp[b], [&](float x) {
            float r = x < cs0 ? mixf(rx, rc, smoothf(cs0 - 0.052f, cs0 - 0.004f, x)) : x > cs1 ? mixf(rc, rx, smoothf(cs1 + 0.004f, cs1 + 0.052f, x)) : rc;
            for (float g : {0.2f, 0.5f, 0.8f}) { const float y = (x - mixf(cs0, cs1, g)) / 0.0042f; r += 0.0024f * std::exp(-y * y); }
            return r;
        }, 0.0015f, 56, cs0 - 0.052f, cs1 + 0.052f).paint(kStainless);
        q.bind(kFieldGas, bindP); cats.append(q);
        Mesh bk = cylinder(rc - 0.0030f, float(s.catLen) - 0.006f, 48).paint(kCatBrick); bk.bind(kFieldGas, c.cells(e.iExh[b], 0, 1, (s.catStart + 0.5 * s.catLen), (s.catStart + 0.5 * s.catLen) + 0.001f));
        bricks.append(bk, pp[b].frame(cs0 + 0.003f));
        for (float x : {0.002f, cs0 - 0.052f, cs1 + 0.052f}) { Mesh w = bead(rx, 0.0015f); w.bind(kFieldGas, c.cells(e.iExh[b], 0, 1, s.collectorLen + x, s.collectorLen + x + 0.001f)); hw.append(w, pp[b].frame(x)); }
        // Oxygen sensors before and after the catalyst
        for (float x : {cs0 - 0.085f, cs1 + 0.080f}) {
            const Xform f = pp[b].frame(x);
            const Vec3 n = normalize(Vec3{0, 0.8f, b ? -0.6f : 0.6f});
            Mesh o2 = lathe({{0, 0}, {0.0095f, 0}, {0.0095f, 0.007f}, {0.0070f, 0.008f}, {0.0070f, 0.036f}, {0.0045f, 0.040f}, {0.0045f, 0.050f}, {0, 0.050f}}, 20).paint(kSteel);
            hw.append(o2, alignY(f.T + n * (rx - 0.001f), n));
            hw.append(sweep(spline({f.T + n * (rx + 0.048f), f.T + n * (rx + 0.085f), f.T + n * (rx + 0.10f) + Vec3{0.05f, 0.05f, 0}, f.T + Vec3{0.12f, 0.17f, 0}}), [](float) { return 0.0024f; }, 0, 8).paint(kRubber));
        }
        // V-band joint
        for (float x : {cs1 + 0.14f, ss - 0.05f, len - 0.045f}) {
            const Xform f = pp[b].frame(x);
            hw.append(lathe({{rx, -0.0055f}, {rx + 0.0065f, -0.0030f}, {rx + 0.0065f, 0.0030f}, {rx, 0.0055f}}, 40).paint(kSteel), f);
            hw.append(box({0.010f, 0.0065f, 0.0055f}, 0.0015f).paint(kSteel), f * translate(0, 0, rx + 0.0095f));
            hw.append(capScrew(0.0045f).paint(kDarkSteel), f * translate(0.010f, 0, rx + 0.0100f) * rotZ(-kPiF / 2));
        }
    }
    a.part("exhaust pipes", std::move(pipes), gExhaust, cut, cThin);
    a.part("catalytic converters", std::move(cats), gExhaust, cut, cThin).fit = Fit::Silenced;
    a.part("catalyst bricks", std::move(bricks), gExhaust, cut, cResin).fit = Fit::Silenced;

    // --- Shared sub muffler around both pipes ---
    {
        const Xform f0 = pp[0].frame(ss), f1 = pp[1].frame(ss);
        const Vec3 m0 = (f0.T + f1.T) * 0.5f, ax = normalize(f0.Y + f1.Y);
        const float half = 0.5f * length(f0.T - f1.T);
        const Xform w{normalize(Vec3{0, 0, 1} - ax * ax.z), ax, cross(normalize(Vec3{0, 0, 1} - ax * ax.z), ax), m0 + ax * (0.5f * sl)};
        Sdf f(kTitanium, kTitanium);
        f.box(Sdf::Add, w, {half + rx + 0.026f, 0.5f * sl, rx + 0.022f}, 0.026f);
        for (int k = -2; k <= 2; ++k) f.box(Sdf::Add, w * translate(0, float(k) * 0.040f, 0), {half + rx + 0.0285f, 0.0042f, rx + 0.0245f}, 0.004f, 0.006f);
        f.box(Sdf::Sub, w, {half + rx + 0.0225f, 0.5f * sl - 0.0035f, rx + 0.0185f}, 0.0225f);
        for (int k = -1; k < 2; k += 2) f.cyl(Sdf::Sub, w.point({float(k) * half, -sl, 0}), w.point({float(k) * half, sl, 0}), rx + 0.0006f);
        Mesh q = meshSdf(f, {0.0019f, 0.00012f, 28, 0.0009f, false});
        for (auto& v : q.v) v.u = dot(v.p - m0, ax);
        q.bind(kFieldGas, c.cells(e.iSub, 0, sl, 0, sl));
        a.part("sub muffler", std::move(q), gExhaust, cut, cThin).fit = Fit::Stock;
        for (int b = 0; b < 2; ++b) for (float x : {ss, ss + sl}) silencerHw.append(bead(rx, 0.0022f).paint(kTitanium), pp[b].frame(x));
    }

    // --- Main muffler: titanium shell, two baffles, transfer tubes, bypass flaps ---
    {
        Sdf f(kTitanium, kTitanium);
        const Xform w = translate(mu);
        auto shell = [&](Sdf::Mode m, float in) { f.box(m, w, {mx - in, my - in, mz - in}, 0.062f - in); };
        shell(Sdf::Add, 0);
        for (int k = -3; k <= 3; ++k) f.box(Sdf::Add, w * translate(0, 0, float(k) * 0.235f * mz), {mx + 0.0026f, my + 0.0026f, 0.0052f}, 0.005f, 0.007f);
        for (int k = -1; k < 2; k += 2) f.box(Sdf::Add, w * translate(0, 0, float(k) * (mz - 0.036f)), {mx + 0.0030f, my + 0.0030f, 0.0030f}, 0.003f, 0.003f);
        shell(Sdf::Sub, 0.0036f);
        // Baffles are added back after hollowing: inlet chamber in front, resonance chamber behind, inner chamber at the sides
        f.begin().box(Sdf::Add, w * translate(0.012f, 0, 0), {0.0018f, my, mz}, 0).box(Sdf::And, w, {mx - 0.001f, my - 0.001f, mz - 0.001f}, 0.060f).finish(kTitanium);
        for (int k = -1; k < 2; k += 2) f.cyl(Sdf::Sub, {mu.x - 0.05f, mu.y + 0.020f, float(k) * 0.115f}, {mu.x + 0.07f, mu.y + 0.020f, float(k) * 0.115f}, 0.0335f);
        f.end(Sdf::Add);
        for (int b = 0; b < 2; ++b) f.cyl(Sdf::Sub, {mu.x + mx - 0.03f, mu.y - 0.028f, b ? -0.205f : 0.205f}, {mu.x + mx + 0.03f, mu.y - 0.028f, b ? -0.205f : 0.205f}, rx + 0.0002f);
        for (const auto& t : L.tip) f.cyl(Sdf::Sub, {mu.x - mx + 0.03f, float(t.y), float(t.z)}, {mu.x - mx - 0.03f, float(t.y), float(t.z)}, float(s.tipDia) * 0.5f + kWall + 0.0002f);
        Mesh q = meshSdf(f, {0.0022f, 0.00014f, 28, 0.0009f, false});
        for (auto& v : q.v) v.u = v.p.z + mz;
        q.bind(kFieldGas, c.cells(e.iMufR, 0, 2 * mz, 0, s.mufflerWidth));
        a.part("main muffler", std::move(q), gExhaust, cut, cThin).fit = Fit::Stock;
        Mesh inner;
        for (int k = -1; k < 2; k += 2) {
            // The exhaust pipe runs on through the front chamber, its wall full of holes, to the valve in the baffle
            const float zi = float(k) * 0.205f, zo = float(k) * 0.115f;
            const Path tp = bentTube({{mu.x + mx - 0.004f, mu.y - 0.028f, zi}, {mu.x + 0.078f, mu.y - 0.028f, zi}, {mu.x + 0.050f, mu.y + 0.020f, zo}, {mu.x + 0.014f, mu.y + 0.020f, zo}}, 0.020f);
            Mesh t = sweep(tp, [&](float) { return 0.0335f; }, 0.0012f, 36).paint(kStainless);
            t.bind(kFieldGas, c.cells(e.iExh[k < 0], 0, tp.len, s.pipeLen, s.pipeLen + s.throughLen)); inner.append(t);
            for (int g = 1; g < 5; ++g) inner.append(bead(0.0335f, 0.0016f).paint(kStainless), tp.frame(tp.len * float(g) / 5));
            Mesh u = tube(0.0239f, 0.0227f, 0.120f, 28).paint(kStainless); u.bind(kFieldGas, c.cells(e.iTubeA[k < 0], 0, 0.12f, 0, 0.2f)); inner.append(u, alignY({mu.x + 0.075f, mu.y - 0.050f, float(k) * 0.060f}, {-1, 0, 0}));
            Mesh fp = cylinder(0.0318f, 0.0016f, 36).paint(kSteel).transformed(translate(0, -0.0008f, 0)); fp.append(cylinder(0.0035f, 0.105f, 14).paint(kSteel), alignY({0, 0, 0.034f}, {0, 0, -1}));
            // Flap in the bypass tube; its shaft rises to an actuator on the roof
            Part& p = a.part("bypass flap", std::move(fp), gExhaust, 0);
            p.fit = Fit::Stock; p.anim = Anim::Flap; p.rest = Xform{{0, 0, float(k)}, {1, 0, 0}, {0, float(k), 0}, {mu.x + 0.026f, mu.y + 0.020f, float(k) * 0.115f}} * rotY(0);
            p.rest = Xform{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {mu.x + 0.026f, mu.y + 0.020f, float(k) * 0.115f}} * Xform{{0, 0, 1}, {0, 1, 0}, {-1, 0, 0}, {}} * Xform{};
            Mesh ac = lathe({{0, 0}, {0.024f, 0}, {0.026f, 0.004f}, {0.026f, 0.018f}, {0.021f, 0.030f}, {0.008f, 0.033f}, {0, 0.033f}}, 32).paint(kDarkSteel);
            ac.append(cylinder(0.0042f, 0.030f, 12).paint(kSteel), translate(0, -0.028f, 0));
            silencerHw.append(ac, alignY({mu.x + 0.026f, mu.y + my + 0.026f, float(k) * 0.115f}, {0, 1, 0}));
        }
        a.part("muffler internals", std::move(inner), gExhaust, cut, cThin).fit = Fit::Stock;
    }

    // --- Outlets: rolled, brushed, heat-tinted at the ends ---
    Mesh tips;
    for (int k = 0; k < s.tips; ++k) {
        const Vec3 t = v3(L.tip[k]), st{mu.x - mx + 0.010f, t.y, t.z};
        const Path p = makePath({st, t}, 0.006f);
        const float r = float(s.tipDia) * 0.5f + kWall;
        Mesh m = sweep(p, [&](float x) { const float q = x / p.len; return r + 0.0062f * smoothf(0.52f, 0.66f, q); }, kWall + 0.0004f, 48).paint(kTitanium);
        m.bind(kFieldGas, c.cells(e.iTip[k], 0, p.len, 0, s.tipLen));
        tips.append(m);
        tips.append(ring(r + 0.0052f, 0.0026f, 48, 12).paint(kStainless), p.frame(p.len));
        tips.append(bead(r, 0.0020f).paint(kTitanium), p.frame(0.014f));
    }
    a.part("tailpipes", std::move(tips), gExhaust, cut, cThin).fit = Fit::Stock;
    // Hangers
    for (int k = -1; k < 2; k += 2) silencerHw.append(sweep(bentTube({{mu.x + 0.02f, mu.y + my - 0.006f, float(k) * 0.235f}, {mu.x + 0.02f, mu.y + my + 0.055f, float(k) * 0.235f}, {mu.x + 0.02f, mu.y + my + 0.055f, float(k) * 0.285f}}, 0.014f), [](float) { return 0.0055f; }, 0, 12).paint(kSteel));
    a.part("exhaust hardware", std::move(hw), gExhaust, cut);
    a.part("silencer hardware", std::move(silencerHw), gExhaust, cut).fit = Fit::Stock;

    // --- Straight-piped: plain tube in place of the catalysts, then on past where the silencer was to one outlet each ---
    for (int b = 0; b < 2; ++b) {
        const float side = b ? -1.0f : 1.0f, in = float(s.throughLen);
        Mesh m = sweep(pp[b], [&](float) { return rx; }, kWall, 40, cs0 - 0.050f, cs1 + 0.050f).paint(kStainless);
        m.bind(kFieldGas, c.cells(e.iExh[b], 0, pp[b].len, s.collectorLen, s.pipeLen)); open.append(m);
        const Vec3 t = v3(L.tip[b]), from{mu.x + mx + 0.004f, mu.y - 0.028f, side * 0.205f};
        const Path tail = bentTube({from, {mu.x + 0.070f, from.y, from.z}, {mu.x - 0.190f, t.y, t.z}, t}, 0.160f);
        m = sweep(tail, [&](float) { return rx; }, kWall, 48, 0, in).paint(kTitanium);
        m.bind(kFieldGas, c.cells(e.iExh[b], 0, in, s.pipeLen, s.pipeLen + s.throughLen)); open.append(m);
        m = sweep(tail, [&](float x) { return rx + 0.0062f * smoothf(tail.len - 0.150f, tail.len - 0.110f, x); }, kWall + 0.0004f, 48, in, tail.len).paint(kTitanium);
        const auto bindT = c.cells(e.iTip[b], in, tail.len, 0, e.net.pipes[size_t(e.iTip[b])].def.length);
        m.bind(kFieldGas, bindT); open.append(m);
        open.append(ring(rx + 0.0052f, 0.0026f, 48, 12).paint(kStainless), tail.frame(tail.len));
        for (float x : {0.0f, in}) open.append(bead(rx, 0.0018f).paint(kTitanium), tail.frame(x));
        // Hanger from the bracket that carried the silencer
        const Vec3 h = tail.at(0.100f) + Vec3{0, rx - 0.001f, 0};
        openHw.append(sweep(bentTube({h, {h.x, mu.y + my + 0.055f, h.z}, {h.x, mu.y + my + 0.055f, side * 0.285f}}, 0.014f), [](float) { return 0.0055f; }, 0, 12).paint(kSteel));
        a.openTail = tail.len;
    }
    // --- Racing exhaust: each pipe turns towards the middle, runs through a silencer of its own, and leaves where the stock outlets do ---
    Mesh race, raceCans, raceHw;
    for (int b = 0; b < 2; ++b) {
        const float side = b ? -1.0f : 1.0f, in = float(s.throughLen), want = in + float(s.race.tailLen);
        const Vec3 t = v3(L.outlet(b, v10::ExhaustFit::Race)), from{mu.x + mx + 0.004f, mu.y - 0.028f, side * 0.205f};
        // The further back it turns out of the slant again, the shorter it gets
        const auto course = [&](float x) { return bentTube({from, {mu.x + 0.090f, from.y, from.z}, {x, t.y, t.z}, t}, 0.110f); };
        float lo = mu.x - 0.380f, hi = mu.x - 0.100f;
        for (int k = 0; k < 22; ++k) { const float m = 0.5f * (lo + hi); (course(m).len < want ? lo : hi) = m; }
        const Path tail = course(0.5f * (lo + hi));
        Mesh m = sweep(tail, [&](float) { return rx; }, kWall, 48, 0, in).paint(kTitanium);
        m.bind(kFieldGas, c.cells(e.iExh[b], 0, in, s.pipeLen, s.pipeLen + s.throughLen)); race.append(m);
        m = sweep(tail, [&](float x) { return rx + 0.0062f * smoothf(tail.len - 0.075f, tail.len - 0.045f, x); }, kWall + 0.0004f, 48, in, tail.len).paint(kTitanium);
        m.bind(kFieldGas, c.cells(e.iTip[b], in, tail.len, 0, e.net.pipes[size_t(e.iTip[b])].def.length)); race.append(m);
        race.append(ring(rx + 0.0052f, 0.0026f, 48, 12).paint(kStainless), tail.frame(tail.len));
        race.append(bead(rx, 0.0018f).paint(kTitanium), tail.frame(0));
        const float x0 = float(s.race.canStart), len = float(s.race.canLen), R = canRadius(s.race.canVol, s.race.canLen, rx);
        const int can = b ? e.iMufB : e.iMufA;
        const Xform w = tail.frame(x0 + 0.5f * len) * translate(0, -0.5f * len, 0);
        m = canShell(rx, R, len, kTitanium);
        for (auto& v : m.v) v.u = v.p.y;
        m.bind(kFieldGas, c.cells(can, 0, len, 0, e.net.pipes[size_t(can)].def.length)); raceCans.append(m, w);
        for (float x : {x0, x0 + len}) raceHw.append(bead(rx, 0.0020f).paint(kTitanium), tail.frame(x));
        // Hanger from the bracket that carried the silencer
        const Vec3 ax = w.Y, up = normalize(Vec3{0, 1, 0} - ax * ax.y), mid = w.point({0, 0.55f * len, 0}), h = mid + up * (R + 0.0340f);
        raceHw.append(canStrap(R), Xform{cross(ax, up), ax, up, mid});
        raceHw.append(sweep(bentTube({h, {h.x, mu.y + my + 0.055f, h.z}, {h.x, mu.y + my + 0.055f, side * 0.285f}}, 0.014f), [](float) { return 0.0055f; }, 0, 12).paint(kSteel));
        a.raceTail = tail.len;
    }
    a.part("racing exhaust", std::move(race), gExhaust, cut, cThin).fit = Fit::Race;
    a.part("racing silencers", std::move(raceCans), gExhaust, cut, cThin).fit = Fit::Race;
    a.part("racing silencer hangers", std::move(raceHw), gExhaust, cut).fit = Fit::Race;
    a.part("straight pipes", std::move(open), gExhaust, cut, cThin).fit = Fit::Straight;
    a.part("straight pipe hangers", std::move(openHw), gExhaust, cut).fit = Fit::Straight;
}

}  // namespace geo
