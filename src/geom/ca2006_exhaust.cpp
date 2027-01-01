// The Cosworth's headers: four pipes from either bank, each widening twice on its way, all of one length, into one collector and out through
// a pipe that is hardly longer than that. Inconel, welded by hand; no catalyst, no silencer.
#include "ca2006.h"
#include "router.h"
#include "../render/renderer.h"

namespace geo {

using gfx::kClip;

namespace { constexpr float kWall = 0.0009f; }

void buildCa2006Exhaust(BuildContext& c) {
    const Datums& d = c.d;
    const v10::EngineSpec& s = c.s;
    const v10::Engine& e = c.e;
    const v10::Layout& L = c.lay;
    Assembly& a = c.a;
    const float r1 = 0.5f * float(s.primaryDia) + kWall, r2 = 0.5f * float(s.primaryDia2) + kWall, r3 = 0.5f * float(s.primaryDia3) + kWall, rx = 0.5f * float(s.pipeDia) + kWall;
    const float inHead = float(s.exPortLen), developed = float(s.primaryLen) - inHead, step1 = developed / 3, step2 = 2 * developed / 3, lc = float(s.collectorLen);
    const auto radius = [&](float x) { return x < step1 ? r1 : x < step1 + 0.008f ? mixf(r1, r2, (x - step1) / 0.008f) : x < step2 ? r2 : x < step2 + 0.008f ? mixf(r2, r3, (x - step2) / 0.008f) : r3; };
    // One side is laid out and mirrored, as in the LFA. The collector sits beside the last cylinder and points up and back
    const Vec3 hub{-0.1500f, 0.1350f, 0.3050f}, ax = normalize({-0.955f, 0.285f, -0.070f});
    std::vector<RoutedTube> T(size_t(d.throws));
    {
        const Vec3 u = normalize(cross(ax, Vec3{0, 0, 1})), w = cross(ax, u);
        const float pr = r3 * std::sqrt(2.0f) * 1.09f;
        // The front pipes run straight back along the engine, below and above; the rear ones have to use up their length in a loop forward
        const float at[4] = {0.75f, 1.25f, 0.25f, 1.75f};      // place of each in the square of four, in half turns: each on the side that it comes from
        for (int t = 0; t < d.throws; ++t) {
            RoutedTube& q = T[size_t(t)];
            const Xform cy = d.cyl(2 * t);
            q.p0 = cy.point(d.exFlange); q.d0 = cy.dir(d.exDir);
            const float g = kPiF * at[t];
            q.p1 = hub + (u * std::cos(g) + w * std::sin(g)) * pr; q.d1 = ax; q.length = developed; q.radius = r3;
            const auto from = [&](float x, float y, float z) { return q.p0 + Vec3{x, y, z}; };
            switch (t) {
                case 0: q.guide = {from(-0.020f, -0.015f, 0.070f), from(-0.120f, 0.000f, 0.100f), from(-0.220f, 0.020f, 0.105f)}; break;
                case 1: q.guide = {from(0.005f, -0.040f, 0.075f), from(-0.050f, -0.060f, 0.125f), from(-0.130f, -0.030f, 0.140f)}; break;
                case 2: q.guide = {from(0.040f, -0.020f, 0.085f), from(0.090f, 0.050f, 0.130f), from(0.030f, 0.100f, 0.130f), from(-0.050f, 0.080f, 0.120f)}; break;
                default: q.guide = {from(0.030f, -0.050f, 0.080f), from(0.090f, -0.070f, 0.150f), from(0.120f, 0.000f, 0.190f), from(0.050f, 0.050f, 0.170f)}; break;
            }
        }
        RouterOptions o; o.points = 40; o.iterations = 2600; o.gap = 0.010f; o.straight = 0.022f; o.stiffEnds = true;
        o.push = [&](Vec3 p, float r) {                     // out of the engine: the bank that leans over the pipes, the pumps below, and the floor of the side pod
            Vec3 v;
            const float need = r + 0.0080f;
            const Xform b = d.bankMirror(0);
            const float h = dot(p, b.Y), z = dot(p, b.Z);
            if (std::fabs(p.x) < d.half + 0.05f && h > 0.02f && h < d.deck + 0.150f) { const float lim = (h > d.deck + 0.066f ? 0.0960f : 0.0700f) + need; if (z < lim) v += b.Z * (0.6f * (lim - z)); }
            const Vec2 o2{p.y + 0.022f, p.z - 0.138f}; const float l = length(o2), R = 0.0420f + need; if (l < R && l > 1e-4f) { v.y += o2.x / l * (R - l); v.z += o2.y / l * (R - l); }
            if (p.z > 0.440f - r) v.z -= p.z - (0.440f - r);
            if (p.y < -0.050f + r) v.y += -0.050f + r - p.y;
            return v;
        };
        route(T, o);
        // Between any two of them, each as thick as it is there: the router took them all to be as wide from the start as at their ends
        a.headerGap = a.headerBend = 1e9f;
        std::vector<std::vector<float>> thick;
        for (const RoutedTube& q : T) { float x = 0; auto& v = thick.emplace_back(); for (size_t k = 0; k < q.p.size(); ++k) { if (k) x += length(q.p[k] - q.p[k - 1]); v.push_back(radius(x)); } }
        for (size_t m = 0; m < T.size(); ++m) for (size_t n = m + 1; n < T.size(); ++n)
            for (size_t i = 0; i + 5 < T[m].p.size(); ++i) for (size_t j = 0; j + 5 < T[n].p.size(); ++j) a.headerGap = std::min(a.headerGap, length(T[m].p[i] - T[n].p[j]) - thick[m][i] - thick[n][j]);
        for (const RoutedTube& q : T) { a.headerBend = std::min(a.headerBend, minimumBend(q.p)); a.bendMargin = std::min(a.bendMargin, bendMargin(q)); a.selfGap = std::min(a.selfGap, selfGap(q)); }
    }
    // The last pipe, from the collector to the mouth
    RoutedTube tail;
    const float run = float(s.pipeLen) - lc + float(s.tipLen);
    tail.p0 = hub + ax * lc; tail.d0 = ax; tail.p1 = v3(L.tip[0]); tail.d1 = v3(L.out); tail.length = run; tail.radius = rx;
    { std::vector<RoutedTube> one{tail}; RouterOptions o; o.points = 30; o.iterations = 900; o.straight = 0.020f; o.stiffEnds = true; route(one, o); tail = one[0]; }
    a.pipeBend = minimumBend(tail.p);

    Mesh prim, beads, flanges, merges, studs, tails;
    for (int b = 0; b < 2; ++b) {
        const Xform m = b ? translate(-d.stag, 0, 0) * scale({1, 1, -1}) : Xform{};
        for (int t = 0; t < d.throws; ++t) {
            const int i = 2 * t + b;
            std::vector<Vec3> pts;
            for (const Vec3& p : T[size_t(t)].p) pts.push_back(m.point(p));
            const Path path = spline(pts, 0.004f);
            a.headers[size_t(i)] = path.p; a.headerLen[i] = path.len + inHead;
            const auto bind = c.cells(e.iPrimary[i], 0, path.len, inHead, s.primaryLen);
            Mesh q = sweep(path, radius, kWall, 32).paint(kStainless);
            q.bind(kFieldGas, bind); prim.append(q);
            for (float x : {0.012f, 0.5f * step1, step1 + 0.004f, step1 + 0.5f * (step2 - step1), step2 + 0.004f, step2 + 0.5f * (path.len - step2), path.len - 0.010f}) {      // short bends welded together
                Mesh w = ring(radius(x) + 0.0002f, 0.0010f, 40, 8).paint(kStainless);
                w.bind(kFieldGas, c.cells(e.iPrimary[i], 0, 1, inHead + x, inHead + x + 0.001f)); beads.append(w, path.frame(x));
            }
            const Xform cy = d.cyl(i);                      // flange with two studs
            const Vec3 z = cy.dir(d.exDir), x{1, 0, 0};
            const Xform w{x, cross(z, x), z, cy.point(d.exFlange)};
            std::vector<Vec2> rim, hole;
            for (int j = 0; j < 44; ++j) { const float g = 2 * kPiF * float(j) / 44, cg = std::cos(g), sg = std::sin(g); rim.push_back({cg * 0.0275f + (cg > 0 ? 0.0085f : -0.0085f) * cg * cg, sg * 0.0252f}); hole.push_back({(r1 - kWall) * cg, (r1 - kWall) * sg}); }
            Mesh f = extrude(rim, 0.0062f, 0.0008f, {hole}).paint(kStainless);
            f.bind(kFieldGas, c.cells(e.iPrimary[i], 0, 1, inHead, inHead + 0.001f));
            flanges.append(f, w * translate(0, 0, 0.0004f));
            for (int j = -1; j < 2; j += 2) { studs.append(nut(0.0058f).paint(kBrass), w * translate(float(j) * 0.0304f, 0, 0.0066f) * rotX(kPiF / 2)); studs.append(cylinder(0.0028f, 0.017f, 12).paint(kSteel), w * translate(float(j) * 0.0304f, 0, 0.002f) * rotX(kPiF / 2)); }
        }
        // Collector: four pipes melting into one
        const Vec3 h0 = m.point(hub), dir = m.dir(ax);
        Sdf f(kStainless, kStainless);
        const auto bundle = [&](Sdf::Mode mode, float in, float k) {
            f.begin();
            for (int t = 0; t < d.throws; ++t) { const Vec3 p = m.point(T[size_t(t)].p1); f.capsule(Sdf::Add, p - dir * (in > 0 ? 0.02f : 0.012f), h0 + dir * (lc * 0.86f) + (p - h0) * 0.18f, r3 + 0.0018f - in, rx * 0.88f - in, k); }
            if (in == 0) f.capsule(Sdf::Add, h0 - dir * 0.0060f, h0 + dir * 0.0300f, r3 * 0.62f, r3 * 0.30f, k);           // the spike between them
            f.capsule(Sdf::Add, h0 + dir * (lc * 0.64f), h0 + dir * (lc + 0.03f), rx + 0.0036f - in, rx + 0.0002f - in, 0.010f);
            f.end(mode);
        };
        bundle(Sdf::Add, 0, 0.010f); bundle(Sdf::Sub, 0.0026f, 0.003f);
        f.half(Sdf::And, dir, dot(dir, h0) + lc + 0.004f).half(Sdf::And, -dir, -dot(dir, h0) + 0.010f);
        Mesh q = meshSdf(f, {0.0015f, 0.00010f});
        for (auto& v : q.v) v.u = dot(v.p - h0, dir);
        q.bind(kFieldGas, c.cells(e.iExh[b], 0, lc, 0, lc)); merges.append(q);
        // And the short pipe behind it, over the edge of which the gas is out in the open
        std::vector<Vec3> pts; for (const Vec3& p : tail.p) pts.push_back(m.point(p));
        const Path p = spline(pts, 0.004f);
        const float in = float(s.pipeLen) - lc;
        q = sweep(p, [&](float x) { return rx + 0.0030f * smoothf(p.len - 0.018f, p.len, x); }, kWall + 0.0003f, 48).paint(kStainless);
        const auto f0 = c.cells(e.iExh[b], 0, in, lc, s.pipeLen), f1 = c.cells(e.iTip[b], in, p.len, 0, s.tipLen);
        q.bind(kFieldGas, [&](const Vertex& v) { return v.u < in ? f0(v) : f1(v); }); tails.append(q);
        for (float x : {0.003f, 0.45f * p.len}) { Mesh w = ring(rx + 0.0002f, 0.0014f, 48, 8).paint(kStainless); w.bind(kFieldGas, [&, x](const Vertex&) { Vertex v; v.u = x; return x < in ? f0(v) : f1(v); }); beads.append(w, p.frame(x)); }
        if (!b) { a.pipeLen = lc + in; a.openTail = p.len - in; }
        // Lambda sensor in the collector
        const Vec3 n = normalize(m.dir({0.10f, 0.80f, 0.55f})), n1 = normalize(n - dir * dot(n, dir)), o = h0 + dir * (lc * 0.92f);
        studs.append(lathe({{0, 0}, {0.0080f, 0}, {0.0080f, 0.006f}, {0.0058f, 0.007f}, {0.0058f, 0.030f}, {0.0040f, 0.034f}, {0.0040f, 0.043f}, {0, 0.043f}}, 20).paint(kSteel), alignY(o + n1 * (rx + 0.0005f), n1));
        const Vec3 up = o + n1 * (rx + 0.042f), loom = d.cyl(2 * (d.throws - 1) + b).point({0, d.valve(0).cam.y + 0.0280f, 0.0340f}) + Vec3{-0.0700f, -0.0040f, 0};
        studs.append(sweep(spline({up, up + n1 * 0.028f, lerp(up, loom, 0.6f) + Vec3{0, 0.034f, 0}, loom}), [](float) { return 0.0022f; }, 0, 8).paint(kRubber));      // its cable joins the loom of the coils
    }
    const auto part = [&](const char* n, Mesh m, int cap) { Part& p = a.part(n, std::move(m), gExhaust, kClip, cap); p.onEngine = true; };
    part("headers", std::move(prim), cThin); part("header welds", std::move(beads), -1); part("port flanges", std::move(flanges), cThin); part("collectors", std::move(merges), cThin); part("tailpipes", std::move(tails), cThin); part("header studs and sensors", std::move(studs), -1);
}

}  // namespace geo
