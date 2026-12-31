// The BMW's castings: upper crankcase in one piece with the cylinders, which lean 32 degrees ahead, the lower one with the
// gearbox, oil pan, cylinder head and cover with the shaft for the timing chain at their right end, clutch and alternator covers.
#include "fittings.h"
#include "s1000rr.h"
#include <thread>
#include "../render/renderer.h"

namespace geo {

using gfx::kCasing;
using gfx::kClip;
using gfx::kClipCross;

namespace {

constexpr float kBay = 0.0610f;                 // radius that cranks, rods and counterweights need
constexpr float kBarrel = 0.0560f;              // the cylinders rise out of the crankcase from here on, along the bore
constexpr float kStud = 0.0085f;                // head bolts stand this far outside the bores

std::function<float(const Vertex&)> alongEngine(const Datums& d, int base) {
    return [&d, base](const Vertex& v) { return float(base) + clampf(d.mid - v.p.x / d.pitch, 0.0f, float(d.throws) - 1.001f); };
}

float boltX(const Datums& d, int j) { return clampf(d.mainX(j), -d.half + 0.0095f, d.half - 0.0095f); }

// Half width of the chain's shaft at a height along the bore: narrow at the crank, wide enough for two sprockets at the top
float shaftHalf(const Datums& d, float y) { return mixf(0.0330f, 0.0960f, clampf(y / d.valve(0).cam.y, 0, 1)); }
constexpr float kLip = 0.0030f;                 // the head's flanges stand proud of the shaft at both joints
constexpr float kShaftMid = 0.0035f;            // the two camshafts are not quite even about the bore, in cylinder coordinates

// Polygon of that shaft between two heights, in (z, y) of the cylinder, shrunk by in
std::vector<Vec2> shaft(const Datums& d, float y0, float y1, float in) {
    const float a = shaftHalf(d, y0) - in, b = shaftHalf(d, y1) - in, m0 = kShaftMid * y0 / d.deck, m1 = kShaftMid;
    return {{m0 - a, y0}, {m0 + a, y0}, {m1 + b, y1}, {m1 - b, y1}};
}
const Xform kAcross{{0, 0, 1}, {0, 1, 0}, {-1, 0, 0}, {}};       // cross-sections drawn as (z, y), run along the crank

// The hull around the gearbox shafts, and at its right end the housing of the clutch
void gearcase(Sdf& f, Sdf::Mode m, const S1000rrLines& l, float x0, float x1, float in, float k) {
    const auto rod = [&](Vec3 p, float r) { f.cyl(m, {x0, p.y, p.z}, {x1, p.y, p.z}, r - in, 0.004f, k); };
    const auto web = [&](Vec3 p, Vec3 q, float r) {
        const Vec3 t = normalize(q - p), c = (p + q) * 0.5f;
        f.box(m, Xform{{1, 0, 0}, t, cross(Vec3{1, 0, 0}, t), {0.5f * (x0 + x1), c.y, c.z}}, {0.5f * (x1 - x0), 0.5f * length(q - p), r - in}, 0.004f, k);
    };
    rod(l.clutch, 0.0500f); rod(l.out, 0.0530f);
    web({0, 0, 0}, l.clutch, 0.0480f); web(l.clutch, l.out, 0.0490f);
}
void clutchHouse(Sdf& f, const S1000rrLines& l) { const Vec3 p = l.clutch; f.cyl(Sdf::Add, {l.xPinion - 0.0190f, p.y, p.z}, {l.xR, p.y, p.z}, 0.0835f, 0.003f, 0.008f); }
void hollow(Sdf& f, const Datums& d, const S1000rrLines& l) {      // what is cut out of both halves
    const float H = d.half;
    for (int t = 0; t < d.throws; ++t) { const float x = d.throwX(t); f.cyl(Sdf::Sub, {x - 0.5f * d.pitch + 0.0105f, 0, 0}, {x + 0.5f * d.pitch - 0.0105f, 0, 0}, kBay, 0.003f).finish(kCastAlu); }
    f.cyl(Sdf::Sub, {l.xPinion - 0.0110f, l.clutch.y, l.clutch.z}, {l.xR + 0.05f, l.clutch.y, l.clutch.z}, 0.0775f).finish(kCastAlu);
    f.cyl(Sdf::Sub, {-H - 0.05f, 0, 0}, {H + 0.05f, 0, 0}, 0.0195f);                                       // main bearings
    f.cyl(Sdf::Sub, {l.xL - 0.05f, 0, 0}, {l.xL + 0.0005f, 0, 0}, 0.0480f);
    for (const Vec3& p : {l.clutch, l.out}) f.cyl(Sdf::Sub, {-H - 0.05f, p.y, p.z}, {H + 0.05f, p.y, p.z}, 0.0165f);
}

Mesh upperMesh(const Datums& d, const S1000rrLines& l) {
    Sdf f(kCastAlu, kMachined);
    const Xform q = d.bank(0);                                                                           // cylinder coordinates; the chain is at -X there
    const float H = d.half, D = d.deck, rb = 0.5f * d.B, w = rb + 0.0125f, zs = rb + kStud;
    f.cyl(Sdf::Add, {-H, 0, 0}, {H, 0, 0}, 0.0680f, 0.004f);
    f.box(Sdf::Add, q * translate(0, 0.5f * (kBarrel - 0.020f + D), 0), {H, 0.5f * (D - kBarrel + 0.020f), w}, 0.006f, 0.016f);
    for (int j = 0; j <= d.throws; ++j) for (int e = -1; e < 2; e += 2) f.capsule(Sdf::Add, q.point({boltX(d, j), kBarrel, float(e) * zs}), q.point({boltX(d, j), D, float(e) * zs}), 0.0082f, 0.0090f, 0.006f);
    f.box(Sdf::Add, q * translate(0, D - 0.005f, 0), {H, 0.0050f, w + 0.0042f}, 0.002f, 0.005f);
    for (int e = -1; e < 2; e += 2) f.capsule(Sdf::Add, q.point({-H + 0.01f, 0.098f, float(e) * w}), q.point({H - 0.01f, 0.098f, float(e) * w}), 0.0036f, 0.0036f, 0.005f);
    const Xform at = q * translate(-0.5f * (l.xR - 0.0060f + l.xTunnel), 0, 0) * kAcross;
    const float half = 0.5f * (l.xTunnel - l.xR + 0.0060f);
    f.prism(Sdf::Add, at, shaft(d, -0.020f, D + 0.01f, 0), half, 0.004f, 0.005f);
    f.cyl(Sdf::Add, {l.xR - 0.006f, 0, 0}, {l.xTunnel, 0, 0}, 0.0440f, 0.003f, 0.006f);
    f.half(Sdf::And, q.Y, D);                                                                            // before the gearbox, which is not to be cut by the deck
    gearcase(f, Sdf::Add, l, -H + 0.004f, l.xPinion - 0.010f, 0, 0.008f);
    clutchHouse(f, l);
    f.box(Sdf::Add, translate(0, 0.0040f, 0.0650f), {H - 0.003f, 0.0060f, 0.1330f}, 0.002f, 0.006f);      // rail to the lower half
    f.cyl(Sdf::Add, {-H + 0.012f, 0.0700f, 0.1780f}, {l.xPinion - 0.024f, 0.0700f, 0.1780f}, 0.0140f, 0.002f, 0.010f);      // lug that the frame holds
    for (int k = -3; k <= 3; ++k) f.capsule(Sdf::Add, {float(k) * 0.040f, 0.0850f, 0.0480f}, {float(k) * 0.040f, 0.0940f, 0.1180f}, 0.0030f, 0.0030f, 0.006f);
    // --- Cut and cored ---
    f.half(Sdf::And, {0, -1, 0}, -0.0003f).half(Sdf::And, {1, 0, 0}, l.xTunnel).half(Sdf::And, {-1, 0, 0}, -l.xL);
    hollow(f, d, l);
    gearcase(f, Sdf::Sub, l, -H + 0.012f, l.xPinion - 0.022f, 0.0060f, 0.004f);
    f.box(Sdf::Add, translate(-0.010f, 0.030f, 0.0640f), {H - 0.040f, 0.034f, 0.0035f}, 0.001f, 0.003f);  // wall between crank and gears
    hollow(f, d, l);
    for (int t = 0; t < d.throws; ++t) f.cyl(Sdf::Sub, q.point({d.throwX(t), 0.020f, 0}), q.point({d.throwX(t), D + 0.02f, 0}), rb + 0.0011f);
    f.begin();                                                                                           // water jacket
    for (int t = 0; t < d.throws; ++t) f.cyl(Sdf::Add, q.point({d.throwX(t), 0.0960f, 0}), q.point({d.throwX(t), D - 0.0070f, 0}), rb + 0.0088f, 0.002f, 0.002f).finish(kCastAlu);
    for (int t = 0; t < d.throws; ++t) f.cyl(Sdf::Sub, q.point({d.throwX(t), 0.05f, 0}), q.point({d.throwX(t), D + 0.02f, 0}), rb + 0.0050f).finish(kCastAlu);
    f.end(Sdf::Sub).finish(kCastAlu);
    for (int j = 0; j <= d.throws; ++j) for (int e = -1; e < 2; e += 2) f.cyl(Sdf::Sub, q.point({boltX(d, j), D - 0.045f, float(e) * zs}), q.point({boltX(d, j), D + 0.01f, float(e) * zs}), 0.0042f);
    f.prism(Sdf::Sub, q * translate(-0.5f * (l.xR + l.xTunnel) + 0.0008f, 0, 0) * kAcross, shaft(d, -0.040f, D + 0.03f, 0.0052f), 0.5f * (l.xTunnel - l.xR) - 0.0036f, 0.002f).finish(kCastAlu);
    f.cyl(Sdf::Sub, {l.xR + 0.0010f, 0, 0}, {l.xTunnel + 0.02f, 0, 0}, 0.0330f);                            // through which the sprocket goes on
    f.half(Sdf::And, {0, -1, 0}, -0.0003f);
    return meshSdf(f, {0.0022f, 0.00015f, 28, 0.0008f});
}

Mesh lowerMesh(const Datums& d, const S1000rrLines& l) {
    Sdf f(kCastAlu, kMachined);
    const float H = d.half;
    f.cyl(Sdf::Add, {-H, 0, 0}, {H, 0, 0}, 0.0680f, 0.004f);
    gearcase(f, Sdf::Add, l, -H + 0.004f, l.xPinion - 0.010f, 0, 0.012f);
    clutchHouse(f, l);
    f.box(Sdf::Add, translate(0, -0.0040f, 0.0650f), {H - 0.003f, 0.0060f, 0.1330f}, 0.002f, 0.006f);
    f.box(Sdf::Add, translate(0, -0.0300f, 0.0300f), {H - 0.006f, 0.0290f, 0.0900f}, 0.008f, 0.012f);
    f.cyl(Sdf::Add, {l.xR - 0.006f, 0, 0}, {l.xTunnel, 0, 0}, 0.0440f, 0.003f, 0.006f);
    for (int j = 0; j <= d.throws; ++j) f.box(Sdf::Add, translate(clampf(d.mainX(j), -H + 0.007f, H - 0.007f), -0.030f, -0.0080f), {0.0045f, 0.0260f, 0.0640f}, 0.002f, 0.005f);
    f.half(Sdf::And, {0, 1, 0}, -0.0003f).half(Sdf::And, {0, -1, 0}, -l.sumpTop).half(Sdf::And, {1, 0, 0}, l.xTunnel).half(Sdf::And, {-1, 0, 0}, -l.xL);
    hollow(f, d, l);
    gearcase(f, Sdf::Sub, l, -H + 0.012f, l.xPinion - 0.022f, 0.0060f, 0.004f);
    f.box(Sdf::Add, translate(-0.010f, -0.030f, 0.0640f), {H - 0.040f, 0.026f, 0.0035f}, 0.001f, 0.003f);
    hollow(f, d, l);
    f.cyl(Sdf::Sub, {l.xR + 0.0036f, 0, 0}, {l.xTunnel - 0.0028f, 0, 0}, 0.0390f).finish(kCastAlu);
    f.cyl(Sdf::Sub, {l.xR + 0.0010f, 0, 0}, {l.xTunnel + 0.02f, 0, 0}, 0.0330f);
    f.half(Sdf::And, {0, 1, 0}, -0.0003f);
    return meshSdf(f, {0.0022f, 0.00013f});
}

Mesh panMesh(const Datums& d, const S1000rrLines& l) {      // wet sump: deep on the left and ahead, to leave the exhaust its way
    Sdf f(kMagnesium, kMachined);
    const float H = d.half - 0.004f, y0 = l.sumpTop - 0.0008f, y1 = l.sumpBottom;
    f.box(Sdf::Add, translate(0, y0 - 0.004f, 0.0300f), {H, 0.0040f, 0.0900f}, 0.002f);
    f.prism(Sdf::Add, kAcross, {{-0.0440f, y0 - 0.002f}, {-0.0440f, y1 + 0.036f}, {-0.0180f, y1}, {0.0700f, y1}, {0.0980f, y1 + 0.040f}, {0.1080f, y0 - 0.002f}}, H - 0.012f, 0.006f, 0.004f);
    for (int k = -6; k <= 6; ++k) f.box(Sdf::Add, translate(float(k) * 0.0235f, y1 + 0.004f, 0.0260f), {0.0020f, 0.0080f, 0.0380f}, 0.0015f, 0.003f);
    f.cyl(Sdf::Add, {-0.075f, y1 + 0.052f, -0.0360f}, {-0.075f, y1 + 0.052f, -0.0560f}, 0.0330f, 0.002f, 0.006f);            // oil filter's seat, facing ahead
    f.cyl(Sdf::Add, {-0.080f, y1 + 0.004f, 0.0350f}, {-0.080f, y1 - 0.004f, 0.0350f}, 0.0130f, 0.001f, 0.004f);
    f.half(Sdf::And, {0, 1, 0}, y0);
    f.prism(Sdf::Sub, kAcross, {{-0.0395f, y0 + 0.02f}, {-0.0395f, y1 + 0.038f}, {-0.0155f, y1 + 0.0045f}, {0.0675f, y1 + 0.0045f}, {0.0940f, y1 + 0.042f}, {0.1035f, y0 - 0.006f}, {0.1035f, y0 + 0.02f}}, H - 0.0165f, 0.005f).finish(kMagnesium);
    Mesh m = meshSdf(f, {0.0022f, 0.00012f, 28, 0.0009f, false});
    m.append(hexBolt(0.0100f).paint(kSteel), alignY({-0.080f, y1 - 0.0040f, 0.0350f}, {0, -1, 0}));
    return m;
}

Mesh headMesh(const Datums& d, const EngineSpec& s, const S1000rrLines& l) {      // in cylinder coordinates: the chain at -X, the exhaust at +Z
    Sdf f(kCastAlu, kMachined);
    const float H = d.half, D = d.deck, top = D + d.railU, rb = 0.5f * d.B, wi = d.inFlange.z, we = d.exFlange.z, x0 = -l.xTunnel;
    const Datums::Valve I = d.valve(0), E = d.valve(2);
    const float gz0 = I.pivot.z - 0.0080f, gz1 = E.pivot.z + 0.0080f, zc = 0.5f * (gz0 + gz1), hz = 0.5f * (gz1 - gz0);
    const float ri = 0.5f * float(s.portDia) * 1.05f, re = 0.5f * float(s.primaryDia) * 0.97f, over = H + 0.006f;
    f.box(Sdf::Add, translate(0, D + 0.030f, 0.5f * (wi + we)), {over, 0.030f, 0.5f * (we - wi) - 0.0090f}, 0.004f);
    f.box(Sdf::Add, translate(0, 0.5f * (D + 0.046f + top), zc), {over, 0.5f * (top - D - 0.046f), hz + 0.0055f}, 0.004f, 0.014f);
    f.box(Sdf::Add, translate(0.5f * (x0 + H), top - 0.0040f, zc), {0.5f * (H - x0), 0.0050f, hz + 0.0095f}, 0.002f, 0.003f);
    const Xform at = translate(-0.5f * (l.xR - 0.0100f + l.xTunnel), 0, 0) * kAcross;                     // room for the chain at one end
    f.prism(Sdf::Add, at, shaft(d, D - 0.01f, top + 0.01f, 0), 0.5f * (l.xTunnel - l.xR + 0.0100f), 0.004f, 0.004f);
    const Xform lip = translate(-0.5f * (l.xR - 0.0100f + l.xTunnel + kLip), 0, 0) * kAcross;
    f.prism(Sdf::Add, lip, shaft(d, D - 0.01f, D + 0.0100f, -0.0030f), 0.5f * (l.xTunnel - l.xR + 0.0100f + kLip), 0.0015f, 0.002f);
    f.prism(Sdf::Add, lip, shaft(d, top - 0.0080f, top + 0.01f, -0.0020f), 0.5f * (l.xTunnel - l.xR + 0.0100f + kLip), 0.0015f, 0.002f);
    for (int t = 0; t < d.throws; ++t) {
        const float x = d.throwX(t);
        const Vec3 fi = d.inFlange + Vec3{x, 0, 0}, fe = d.exFlange + Vec3{x, 0, 0};
        f.capsule(Sdf::Add, {x, D + 0.022f, -0.022f}, fi - d.inDir * 0.010f, 0.0235f, 0.0255f, 0.008f);
        f.cyl(Sdf::Add, fi - d.inDir * 0.0080f, fi, 0.0285f, 0.001f, 0.003f);
        f.capsule(Sdf::Add, {x, D + 0.018f, 0.022f}, fe - d.exDir * 0.010f, 0.0215f, 0.0230f, 0.008f);
        f.box(Sdf::Add, Xform{{1, 0, 0}, normalize(cross(d.exDir, {1, 0, 0})), d.exDir, fe - d.exDir * 0.0050f}, {0.0335f, 0.0205f, 0.0050f}, 0.004f, 0.004f);
    }
    f.half(Sdf::And, {0, -1, 0}, -D).half(Sdf::And, {0, 1, 0}, top).half(Sdf::And, {1, 0, 0}, H).half(Sdf::And, {-1, 0, 0}, -x0 + kLip);
    f.box(Sdf::Sub, translate(0, D + 0.0580f + 0.030f, zc), {H - 0.0060f, 0.030f, hz}, 0.004f).finish(kCastAlu);      // open box for the valve gear
    f.prism(Sdf::Sub, translate(-0.5f * (l.xR + l.xTunnel) + 0.0008f, 0, 0) * kAcross, shaft(d, D - 0.03f, top + 0.03f, 0.0052f), 0.5f * (l.xTunnel - l.xR) - 0.0036f, 0.002f).finish(kCastAlu);
    for (int t = 0; t < d.throws; ++t) {
        const float x = d.throwX(t);
        const Vec3 o{x, 0, 0};
        f.cyl(Sdf::Add, {x, D + 0.040f, 0.002f}, {x, top, 0.002f}, 0.0115f, 0.001f, 0.003f);                 // plug tower
        for (int k = 0; k < 4; ++k) { const Datums::Valve v = d.valve(k); f.cyl(Sdf::Sub, o + v.seat + v.axis * (d.springAt - 0.0005f), o + v.seat + v.axis * 0.0920f, 0.0121f); }      // spring pocket
        f.begin();                                                                                       // shallow pent roof
        f.cyl(Sdf::Add, {x, D - 0.02f, 0}, {x, D + 0.03f, 0}, rb - 0.0008f);
        f.half(Sdf::And, I.axis, dot(I.axis, I.seat)).finish(kMachined);
        f.half(Sdf::And, E.axis, dot(E.axis, E.seat)).finish(kMachined);
        f.end(Sdf::Sub, 0.0012f);
        const Vec3 mi{x, D + 0.0310f, -0.0390f}, me{x, D + 0.0260f, 0.0430f};
        for (int k = 0; k < 4; ++k) {
            const Datums::Valve v = d.valve(k);
            const bool in = k < 2;
            const float rp = 0.5f * float(in ? s.intake.dia : s.exhaust.dia) * 0.89f;
            const Vec3 s0 = o + v.seat;
            f.duct(Sdf::Sub, {s0 - v.axis * 0.004f, s0 + v.axis * 0.004f, s0 + v.axis * 0.013f + Vec3{0, 0, in ? -0.003f : 0.004f}, lerp(s0 + v.axis * 0.019f, in ? mi : me, 0.55f), in ? mi : me}, {rp * 1.05f, rp, rp, rp * 0.98f, in ? ri - 0.002f : re - 0.001f}, 0.003f);
        }
        f.duct(Sdf::Sub, {mi, o + d.inFlange - d.inDir * 0.010f, o + d.inFlange + d.inDir * 0.01f}, {ri - 0.0020f, ri, ri}, 0.004f);
        f.duct(Sdf::Sub, {me, o + d.exFlange - d.exDir * 0.010f, o + d.exFlange + d.exDir * 0.01f}, {re - 0.0010f, re, re}, 0.004f);
        for (int k = 0; k < 4; ++k) { const Datums::Valve v = d.valve(k); f.cyl(Sdf::Sub, o + v.seat + v.axis * 0.017f, o + v.seat + v.axis * 0.06f, 0.0044f); }
        f.cyl(Sdf::Sub, {x, D + 0.004f, 0.002f}, {x, D + 0.030f, 0.002f}, 0.0050f);
        f.cyl(Sdf::Sub, {x, D + 0.0260f, 0.002f}, {x, top + 0.01f, 0.002f}, 0.0092f);
        for (int q = -1; q < 2; q += 2) f.capsule(Sdf::Sub, {x + float(q) * 0.0315f, D + 0.0150f, -0.006f}, {x + float(q) * 0.0315f, D + 0.0150f, 0.018f}, 0.0050f, 0.0050f).finish(kCastAlu);      // coolant
    }
    for (int j = 0; j <= d.throws; ++j) {                                                                 // five bearings for each camshaft
        const float x = clampf(d.mainX(j), -H + d.camEnd, H - d.camEnd);
        for (const Vec3& cam : {I.cam, E.cam}) f.box(Sdf::Add, translate(x, 0.5f * (D + 0.052f + top), cam.z), {0.0070f, 0.5f * (top - D - 0.052f), 0.0190f}, 0.002f, 0.003f);
    }
    for (int j = 0; j <= d.throws; ++j) for (int q = -1; q < 2; q += 2) f.cyl(Sdf::Sub, {boltX(d, j), D - 0.01f, float(q) * (rb + kStud)}, {boltX(d, j), D + 0.060f, float(q) * (rb + kStud)}, 0.0044f);
    return meshSdf(f, {0.0020f, 0.00011f});
}

Mesh capsMesh(const Datums& d) {                            // bearing caps, two rows of five, in cylinder coordinates
    Sdf f(kCastAlu, kMachined);
    const float top = d.deck + d.railU;
    Mesh bolts;
    for (int j = 0; j <= d.throws; ++j) for (int e = 0; e < 2; ++e) {
        const Vec3 cam = d.valve(e ? 2 : 0).cam;
        const float x = clampf(d.mainX(j), -d.half + d.camEnd, d.half - d.camEnd);
        f.box(Sdf::Add, translate(x, top + 0.0040f, cam.z), {0.0068f, 0.0040f, 0.0215f}, 0.0015f);
        f.cyl(Sdf::Add, {x - 0.0068f, cam.y, cam.z}, {x + 0.0068f, cam.y, cam.z}, 0.0165f, 0.001f, 0.003f);
        for (int q = -1; q < 2; q += 2) bolts.append(capScrew(0.0052f).paint(kSteel), translate(x, top + 0.0080f, cam.z + float(q) * 0.0175f));
    }
    f.half(Sdf::And, {0, -1, 0}, -(top + 0.0004f));
    for (int e = 0; e < 2; ++e) { const Vec3 cam = d.valve(e ? 2 : 0).cam; f.cyl(Sdf::Sub, {-d.half - 0.02f, cam.y, cam.z}, {d.half + 0.02f, cam.y, cam.z}, 0.0114f); }
    Mesh m = meshSdf(f, {0.0015f, 0.00008f});
    m.append(bolts);
    return m;
}

struct Cover { float y0, x0, z0, z1, R; Vec3 I, E; };      // joint, right end, sides, radius over the shafts
Cover coverLines(const Datums& d, const S1000rrLines& l) {
    return {d.deck + d.railU + 0.0008f, -l.xTunnel, d.valve(0).pivot.z - 0.0135f, d.valve(2).pivot.z + 0.0135f, 0.0315f, d.valve(0).cam, d.valve(2).cam};
}

Mesh coverMesh(const Datums& d, const S1000rrLines& l) {   // magnesium, over both camshafts, in cylinder coordinates
    Sdf f(kMagnesium, kMachined);
    const Cover q = coverLines(d, l);
    const float H = d.half, zc = 0.5f * (q.z0 + q.z1), hz = 0.5f * (q.z1 - q.z0), Rs = 0.0480f;
    f.box(Sdf::Add, translate(0.5f * (q.x0 + H), q.y0 + 0.0035f, zc), {0.5f * (H - q.x0), 0.0035f, hz + 0.0035f}, 0.0015f);
    const auto shape = [&](Sdf::Mode m, float in, Mat mat) {
        f.begin();
        for (const Vec3& cam : {q.I, q.E}) {
            f.capsule(Sdf::Add, {-H + 0.030f, cam.y, cam.z}, {H - 0.0325f, cam.y, cam.z}, q.R - in, q.R - in, 0.006f).finish(mat);
            f.cyl(Sdf::Add, {q.x0 + in, cam.y, cam.z}, {-H + 0.0060f - in, cam.y, cam.z}, Rs - in, 0.005f, 0.008f).finish(mat);      // higher over the sprockets
        }
        f.box(Sdf::Add, translate(0, 0.5f * (q.y0 - 0.01f + q.I.y + 0.0125f - in), zc), {H - 0.0080f - in, 0.5f * (q.I.y + 0.0125f - in - q.y0 + 0.01f), 0.5f * (q.E.z - q.I.z)}, 0.004f, 0.008f).finish(mat);
        f.box(Sdf::Add, translate(0.5f * (q.x0 - H + 0.006f), 0.5f * (q.y0 - 0.01f + q.I.y + Rs - 0.012f - in), zc), {0.5f * (-H + 0.006f - q.x0) - in, 0.5f * (q.I.y + Rs - 0.012f - in - q.y0 + 0.01f), 0.5f * (q.E.z - q.I.z)}, 0.004f, 0.004f).finish(mat);
        f.end(m, m == Sdf::Add ? 0.003f : 0.0f).finish(mat);
    };
    shape(Sdf::Add, 0, kMagnesium);
    for (int g = 0; g < 2; ++g) f.box(Sdf::Add, translate(-d.throwX(1 + g) - 0.5f * d.slide, q.I.y + q.R - 0.0020f, q.I.z), {0.0190f, 0.0070f, 0.0165f}, 0.003f, 0.003f);      // seats of the two actuators
    f.half(Sdf::And, {0, -1, 0}, -q.y0);
    shape(Sdf::Sub, 0.0034f, kMagnesium);
    for (int t = 0; t < d.throws; ++t) {
        const float x = d.throwX(t);
        f.cyl(Sdf::Add, {x, q.y0, 0.002f}, {x, q.I.y + 0.0190f, 0.002f}, 0.0140f, 0.001f, 0.003f);
        f.cyl(Sdf::Sub, {x, q.y0 - 0.01f, 0.002f}, {x, q.I.y + 0.04f, 0.002f}, 0.0100f);
    }
    for (int g = 0; g < 2; ++g) for (int e = -1; e < 2; e += 2) { const float x = -d.throwX(1 + g) - 0.5f * d.slide + float(e) * 0.0040f; f.cyl(Sdf::Sub, {x, q.I.y + 0.01f, q.I.z}, {x, q.I.y + q.R + 0.02f, q.I.z}, 0.0026f); }
    f.half(Sdf::And, {0, -1, 0}, -q.y0).half(Sdf::And, {0, 0, 1}, q.z1 + 0.0035f).half(Sdf::And, {0, 0, -1}, -(q.z0 - 0.0035f));
    return meshSdf(f, {0.0018f, 0.00010f});
}

Mesh clutchCoverMesh(const S1000rrLines& l) {
    Sdf f(kMagnesium, kMachined);
    const Vec3 p = l.clutch;
    const float x0 = l.xR, x1 = l.xBasket1 + 0.0110f;
    f.cyl(Sdf::Add, {x0, p.y, p.z}, {x0 + 0.0060f, p.y, p.z}, 0.0835f, 0.0015f);
    f.cyl(Sdf::Add, {x0, p.y, p.z}, {x1, p.y, p.z}, 0.0790f, 0.009f, 0.003f);
    f.cyl(Sdf::Add, {x1 - 0.004f, p.y, p.z}, {x1 + 0.0032f, p.y, p.z}, 0.0520f, 0.002f, 0.004f);
    f.cyl(Sdf::Sub, {x1 + 0.0014f, p.y, p.z}, {x1 + 0.01f, p.y, p.z}, 0.0440f, 0.001f).finish(kMagnesium);
    f.cyl(Sdf::Add, {x0, p.y + 0.0200f, p.z - 0.0900f}, {x0 + 0.0070f, p.y + 0.0200f, p.z - 0.0900f}, 0.0100f, 0.001f, 0.008f);
    for (int k = 0; k < 9; ++k) { const float g = 2 * kPiF * float(k) / 9 + 0.2f; f.cyl(Sdf::Add, {x0, p.y + 0.0815f * std::cos(g), p.z + 0.0815f * std::sin(g)}, {x0 + 0.0100f, p.y + 0.0815f * std::cos(g), p.z + 0.0815f * std::sin(g)}, 0.0066f, 0.001f, 0.003f); }
    f.cyl(Sdf::Sub, {x0 - 0.02f, p.y, p.z}, {x1 - 0.0036f, p.y, p.z}, 0.0754f, 0.006f).finish(kCastAlu);
    f.half(Sdf::And, {-1, 0, 0}, -x0);
    return meshSdf(f, {0.0020f, 0.00011f});
}

Mesh alternatorCoverMesh(const S1000rrLines& l) {
    Sdf f(kMagnesium, kMachined);
    const float x0 = l.xL, x1 = l.xRotor1 - 0.0110f;
    f.cyl(Sdf::Add, {x0 - 0.0060f, 0, 0}, {x0, 0, 0}, 0.0650f, 0.0015f);
    f.cyl(Sdf::Add, {x1, 0, 0}, {x0, 0, 0}, 0.0600f, 0.008f, 0.003f);
    f.cyl(Sdf::Add, {x1 - 0.0030f, 0, 0}, {x1 + 0.004f, 0, 0}, 0.0380f, 0.002f, 0.004f);
    for (int k = 0; k < 7; ++k) { const float g = 2 * kPiF * float(k) / 7 + 0.3f; f.cyl(Sdf::Add, {x0 - 0.0100f, 0.0635f * std::cos(g), 0.0635f * std::sin(g)}, {x0, 0.0635f * std::cos(g), 0.0635f * std::sin(g)}, 0.0066f, 0.001f, 0.003f); }
    f.cyl(Sdf::Sub, {x1 + 0.0038f, 0, 0}, {x0 + 0.02f, 0, 0}, 0.0562f, 0.005f).finish(kCastAlu);
    f.half(Sdf::And, {1, 0, 0}, x0);
    return meshSdf(f, {0.0020f, 0.00011f});
}

}  // namespace

void buildS1000rrBlock(BuildContext& c) {
    const Datums& d = c.d;
    const EngineSpec& s = c.s;
    const S1000rrLines l(d);
    Assembly& a = c.a;
    const float H = d.half, D = d.deck, rb = 0.5f * d.B, bottom = 0.0600f;
    const Xform q = d.bank(0);
    const Vec3 up = q.Y;
    Mesh upper, lower, pan, head, cover, clutch, alternator, caps;
    {
        std::thread t[] = {std::thread([&] { upper = upperMesh(d, l); }), std::thread([&] { lower = lowerMesh(d, l); pan = panMesh(d, l); }), std::thread([&] { head = headMesh(d, s, l); }),
                           std::thread([&] { cover = coverMesh(d, l); caps = capsMesh(d); }), std::thread([&] { clutch = clutchCoverMesh(l); alternator = alternatorCoverMesh(l); })};
        for (auto& w : t) w.join();
    }
    for (Mesh* m : {&upper, &lower, &pan, &head, &cover, &clutch, &alternator}) flatten(*m);
    for (Mesh* m : {&head, &cover, &caps}) *m = m->transformed(q);
    upper.bind(kFieldLump, alongEngine(d, lump::kBlock)); head.bind(kFieldLump, alongEngine(d, lump::kHead));
    lower.bind(kFieldLump, channel(lump::kOilReturn)); pan.bind(kFieldLump, channel(lump::kOilTank));
    for (Mesh* m : {&cover, &clutch, &alternator}) m->bind(kFieldLump, channel(lump::kOilGallery));
    a.part("upper crankcase", std::move(upper), gBlock, kClip | kCasing, cAlu);
    a.part("lower crankcase", std::move(lower), gBlock, kClip | kCasing, cAlu).explode = {0, -0.17f, 0};
    a.part("oil pan", std::move(pan), gBlock, kClip | kCasing, cAlu).explode = {0, -0.29f, 0};
    a.part("cylinder head", std::move(head), gHeads, kClip | kCasing, cHead).explode = up * 0.16f;
    a.part("cam cover", std::move(cover), gCovers, kClip | kCasing, cCover).explode = up * 0.36f;
    a.part("camshaft caps", std::move(caps), gValvetrain, kClipCross, cAlu).explode = up * 0.30f;
    a.part("clutch housing cover", std::move(clutch), gFront, kClip | kCasing, cCover).explode = {0.30f, 0, 0};
    a.part("alternator cover", std::move(alternator), gFront, kClip | kCasing, cCover).explode = {-0.24f, 0, 0};
    {   // Cap over the end of the crank, with a hexagon to turn it by
        Mesh m = lathe({{0, 0}, {0.0330f, 0}, {0.0380f, 0.0002f}, {0.0385f, 0.0010f}, {0.0385f, 0.0045f}, {0.0370f, 0.0060f}, {0.0200f, 0.0085f}, {0, 0.0085f}}, 56).paint(kMagnesium);
        m.bind(kFieldLump, channel(lump::kOilGallery));
        for (int k = 0; k < 4; ++k) { const float g = 2 * kPiF * float(k) / 4 + 0.6f; m.append(capScrew(0.0046f).paint(kSteel), translate(0.0335f * std::cos(g), 0.0058f, 0.0335f * std::sin(g))); }
        a.part("crank end cap", m.transformed(alignY({l.xTunnel + 0.0002f, 0, 0}, {1, 0, 0})), gFront, kClip | kCasing, cCover).explode = {0.20f, 0, 0};
    }

    // The cylinders are coated, not lined: these thin walls stand for the coating, as each has a temperature of its own
    Mesh bores, guides, plugs, coils, core;
    for (int i = 0; i < d.cylinders; ++i) {
        const Xform w = d.cyl(i);
        Mesh ln = tube(rb + 0.0011f, rb, D - bottom - 0.0005f, 72, 0.0004f).paint(kMachined);
        ln.bind(kFieldLump, channel(lump::kLiner + i * 2));
        bores.append(ln, w * translate(0, bottom, 0));
        for (int v = 0; v < 4; ++v) {
            const Datums::Valve z = d.valve(v);
            guides.append(lathe({{0.0026f, 0}, {0.0044f, 0}, {0.0044f, 0.0280f}, {0.0026f, 0.0280f}}, 18).paint(kBrass), w * alignY(z.seat + z.axis * 0.0195f, z.axis));
            const float rv = 0.5f * float(v < 2 ? s.intake.dia : s.exhaust.dia);
            guides.append(lathe({{rv * 0.86f, 0.0005f}, {rv * 0.985f, 0.0005f}, {rv * 1.045f, 0.0020f}, {rv * 1.045f, 0.0060f}, {rv * 0.86f, 0.0060f}}, 36).paint(kSteel), w * alignY(z.seat, z.axis));
        }
        plugs.append(lathe({{0, 0}, {0.0018f, 0}, {0.0018f, 0.002f}, {0.0047f, 0.002f}, {0.0047f, 0.022f}, {0.0074f, 0.023f}, {0.0074f, 0.029f}, {0.0043f, 0.031f}, {0.0040f, 0.052f}, {0, 0.052f}}, 20).paint(kSteel), w * translate(0, D + 0.0050f, 0.002f));
        const float y = D + 0.0400f, tall = d.valve(0).cam.y + 0.0195f - y;
        Mesh cl = lathe({{0, 0}, {0.0078f, 0}, {0.0080f, tall}, {0.0135f, tall + 0.0010f}, {0.0135f, tall + 0.0060f}, {0, tall + 0.0060f}}, 24).paint(kRubber);
        cl.append(box({0.0150f, 0.0075f, 0.0115f}, 0.003f).paint(kPlastic), translate(0.0020f, tall + 0.0125f, 0));
        cl.append(box({0.0070f, 0.0050f, 0.0065f}, 0.0015f).paint(kPlastic), translate(0.0220f, tall + 0.0130f, 0));
        coils.append(cl, w * translate(0, y, 0.002f));
        core.append(lathe({{0, 0}, {0.0130f, 0}, {0.0130f, 0.0028f}, {0.0116f, 0.0028f}, {0.0108f, 0.0010f}, {0, 0.0010f}}, 32).paint(kSteel), w * alignY({0, 0.122f, rb + 0.0123f}, {0, 0, 1}));
    }
    a.part("cylinder liners", std::move(bores), gBlock, kClip | kCasing, cSteel);
    a.part("valve guides and seats", std::move(guides), gHeads, kClip, cSteel).explode = up * 0.16f;
    a.part("spark plugs", std::move(plugs), gHeads, kClipCross, cSteel).explode = up * 0.16f;
    a.part("ignition coils", std::move(coils), gCovers, kClipCross, cResin).explode = up * 0.48f;
    a.part("core plugs", std::move(core), gBlock, kClip | kCasing, cSteel);
    {
        const float w = rb + 0.0165f, h = shaftHalf(d, D), xc = -l.xR + 0.0010f, xt = -l.xTunnel;      // round the chain's shaft too
        std::vector<Vec2> o = {{xt, -h - kShaftMid}, {xc, -h - kShaftMid}, {xc, -w}, {H, -w}, {H, w}, {xc, w}, {xc, h - kShaftMid}, {xt, h - kShaftMid}};
        std::vector<std::vector<Vec2>> holes = {{{xt + 0.0050f, -h - kShaftMid + 0.0055f}, {-l.xR - 0.0050f, -h - kShaftMid + 0.0055f}, {-l.xR - 0.0050f, h - kShaftMid - 0.0055f}, {xt + 0.0050f, h - kShaftMid - 0.0055f}}};
        for (int t = 0; t < d.throws; ++t) { std::vector<Vec2> r; for (int j = 0; j < 48; ++j) { const float g = 2 * kPiF * float(j) / 48; r.push_back({d.throwX(t) + (rb + 0.0008f) * std::cos(g), (rb + 0.0008f) * std::sin(g)}); } holes.push_back(r); }
        a.part("head gasket", extrude(o, 0.0007f, 0, holes).paint(kCopper).transformed(q * Xform{{1, 0, 0}, {0, 0, -1}, {0, 1, 0}, {0, D - 0.0003f, 0}}), gHeads, kClip | kCasing, cSteel).explode = up * 0.080f;
    }

    // --- Actuators of ShiftCam on the cover: two coils to each sleeve, one pin to push it there and one back ---
    const Cover v = coverLines(d, l);
    Mesh act;
    for (int g = 0; g < 2; ++g) {
        const float x = -d.throwX(1 + g) - 0.5f * d.slide, y = v.I.y + v.R + 0.0050f;
        act.append(box({0.0180f, 0.0025f, 0.0155f}, 0.0015f).paint(kMachined), translate(x, y + 0.0025f, v.I.z));
        for (int e = -1; e < 2; e += 2) {
            act.append(lathe({{0, 0}, {0.0074f, 0}, {0.0078f, 0.0010f}, {0.0078f, 0.0210f}, {0.0062f, 0.0235f}, {0, 0.0235f}}, 26).paint(kPlastic), translate(x + float(e) * 0.0084f, y + 0.0050f, v.I.z));
            act.append(cylinder(0.0017f, 0.0180f, 12, 0.0004f).paint(kSteel), translate(x + float(e) * 0.0040f, y - 0.0175f, v.I.z));
            act.append(capScrew(0.0040f).paint(kSteel), translate(x + float(e) * 0.0135f, y + 0.0050f, v.I.z + float(e) * 0.0115f));
        }
        act.append(box({0.0085f, 0.0050f, 0.0060f}, 0.0015f).paint(kPlastic), translate(x, y + 0.0190f, v.I.z - 0.0120f));
    }
    a.part("cam shift actuators", act.transformed(q), gCovers, kClip | kCasing, cSteel).explode = up * 0.44f;

    // --- Fasteners ---
    Mesh bolts, bb, sb;
    for (int j = 0; j < 6; ++j) for (int e = 0; e < 2; ++e) bolts.append(hexBolt(0.0050f).paint(kSteel), q * translate(mixf(v.x0 + 0.012f, H - 0.012f, float(j) / 5.0f), v.y0 + 0.0070f, e ? v.z1 - 0.0015f : v.z0 + 0.0015f));
    a.part("cover bolts", std::move(bolts), gCovers, kClip | kCasing, cSteel).explode = up * 0.40f;
    for (int j = 0; j < 8; ++j) for (float z : {-0.0540f, 0.1140f}) bb.append(hexBolt(0.0058f).paint(kSteel), alignY({mixf(-H + 0.014f, H - 0.014f, float(j) / 7.0f), l.sumpTop - 0.0088f, z}, {0, -1, 0}));
    a.part("oil pan bolts", std::move(bb), gBlock, kClip | kCasing, cSteel).explode = {0, -0.34f, 0};
    for (int k = 0; k < 9; ++k) { const float g = 2 * kPiF * float(k) / 9 + 0.2f; sb.append(capScrew(0.0050f).paint(kSteel), alignY({l.xR + 0.0100f, l.clutch.y + 0.0815f * std::cos(g), l.clutch.z + 0.0815f * std::sin(g)}, {1, 0, 0})); }
    a.part("clutch cover bolts", std::move(sb), gFront, kClip | kCasing, cSteel).explode = {0.33f, 0, 0};
    Mesh ab;
    for (int k = 0; k < 7; ++k) { const float g = 2 * kPiF * float(k) / 7 + 0.3f; ab.append(capScrew(0.0050f).paint(kSteel), alignY({l.xL - 0.0100f, 0.0635f * std::cos(g), 0.0635f * std::sin(g)}, {-1, 0, 0})); }
    a.part("alternator cover bolts", std::move(ab), gFront, kClip | kCasing, cSteel).explode = {-0.27f, 0, 0};
}

}  // namespace geo
