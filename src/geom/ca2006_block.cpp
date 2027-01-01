// The Cosworth's castings: crankcase and cylinder banks in one piece of aluminium, its bores coated and without liners, a sump that is no more than a
// flat floor 58 mm under the crank, heads with a chamber hardly deeper than the valves, billet covers, and the case of the timing gears in front.
#include "ca2006.h"
#include "fittings.h"
#include "rotating.h"
#include <thread>
#include "../render/renderer.h"

namespace geo {

using gfx::kCasing;
using gfx::kClip;
using gfx::kClipCross;

namespace {

using L = Ca2006Lines;

constexpr float kStud = 0.0098f;                // head studs stand so far outside the bore
constexpr float kWall = 0.0125f;                // from the bore to the outside of a bank

std::function<float(const Vertex&)> alongBank(const Datums& d, int base) {
    return [&d, base](const Vertex& v) { const int b = v.p.z < 0 ? 1 : 0; return float(base + b * 8) + clampf(d.mid - (v.p.x - (b ? -0.5f : 0.5f) * d.stag) / d.pitch, 0.0f, float(d.throws) - 1.001f); };
}

float studX(const Datums& d, int b, int j) { return clampf(d.mainX(j) + (b ? -0.5f : 0.5f) * d.stag, -d.half + 0.0100f, d.half - 0.0100f); }

// Outline of the crankcase in (y, z), from the joint at the crank's axis down to the flat floor
void bays(Sdf& f, const Datums& d, float in) {
    for (int t = 0; t < d.throws; ++t) { const float x = d.throwX(t); f.cyl(Sdf::Sub, {x - 0.5f * d.pitch + in, 0, 0}, {x + 0.5f * d.pitch - in, 0, 0}, L::kBay, 0.003f).finish(kCastAlu); }
}

Mesh blockMesh(const Datums& d, const EngineSpec& s) {
    Sdf f(kCastAlu, kMachined);
    const float H = d.half, D = d.deck, rb = 0.5f * d.B, w = rb + kWall;
    f.cyl(Sdf::Add, {-H, 0, 0}, {H, 0, 0}, 0.0680f, 0.004f);
    f.box(Sdf::Add, translate(0, 0.0260f, 0), {H, 0.0260f, 0.0740f}, 0.006f, 0.014f);
    for (int b = 0; b < 2; ++b) {
        const Xform k = d.bankMirror(b), up{{1, 0, 0}, k.Y, cross(Vec3{1, 0, 0}, k.Y), {}};
        f.box(Sdf::Add, up * translate(0, 0.5f * (0.040f + D), 0), {H, 0.5f * (D - 0.040f), w}, 0.005f, 0.014f);
        f.box(Sdf::Add, up * translate(0, D - 0.0050f, 0), {H, 0.0050f, w + 0.0050f}, 0.0015f, 0.004f);
        for (int j = 0; j <= d.throws; ++j) for (int q = -1; q < 2; q += 2) f.capsule(Sdf::Add, k.point({studX(d, b, j), 0.0500f, float(q) * (rb + kStud)}), k.point({studX(d, b, j), D, float(q) * (rb + kStud)}), 0.0082f, 0.0096f, 0.006f);
        // Outside: a water rail that feeds every cylinder, and thin ribs
        f.capsule(Sdf::Add, k.point({-H + 0.006f, 0.0850f, w + 0.0030f}), k.point({H - 0.006f, 0.0850f, w + 0.0030f}), 0.0110f, 0.0125f, 0.010f);
        for (int t = 0; t < 2 * d.throws; ++t) { const float x = mixf(-H + 0.024f, H - 0.024f, (float(t) + 0.5f) / float(2 * d.throws)); f.capsule(Sdf::Add, k.point({x, 0.0980f, w - 0.0005f}), k.point({x, D - 0.0080f, w - 0.0005f}), 0.0024f, 0.0024f, 0.004f); }
    }
    f.box(Sdf::Add, translate(0, 0.0040f, 0), {H, 0.0040f, 0.0930f}, 0.0015f, 0.008f);                                           // joint with the sump
    for (int j = 0; j <= d.throws; ++j) for (int q = -1; q < 2; q += 2) f.capsule(Sdf::Add, {clampf(d.mainX(j), -H + 0.009f, H - 0.009f), 0.0040f, float(q) * 0.0830f}, {clampf(d.mainX(j), -H + 0.009f, H - 0.009f), 0.0500f, float(q) * 0.0720f}, 0.0088f, 0.0060f, 0.007f);
    f.box(Sdf::Add, translate(0, 0.1130f, 0), {H - 0.004f, 0.0080f, 0.0400f}, 0.003f, 0.014f);                                   // floor of the vee
    // Where it is bolted: flanges at both ends, the lower chassis studs in front, the gearbox behind
    f.box(Sdf::Add, translate(-H + 0.0055f, 0.0480f, 0), {0.0055f, 0.0480f, 0.1080f}, 0.002f, 0.008f);
    f.box(Sdf::Add, translate(H - 0.0055f, 0.0420f, 0), {0.0055f, 0.0420f, 0.0980f}, 0.002f, 0.008f);
    for (int e = -1; e < 2; e += 2) for (int q = -1; q < 2; q += 2) f.cyl(Sdf::Add, {float(e) * H, 0.0160f, float(q) * 0.1120f}, {float(e) * (H - 0.034f), 0.0160f, float(q) * 0.1120f}, 0.0135f, 0.002f, 0.009f);
    // --- Cut and cored ---
    f.half(Sdf::And, {0, -1, 0}, -0.0003f).half(Sdf::And, {1, 0, 0}, H).half(Sdf::And, {-1, 0, 0}, H);
    for (int b = 0; b < 2; ++b) { const Xform k = d.bankMirror(b); f.half(Sdf::And, k.Y, D); }
    bays(f, d, 0.0130f);
    f.cyl(Sdf::Sub, {-H - 0.05f, 0, 0}, {H + 0.05f, 0, 0}, 0.5f * float(s.mainDia) + 0.0022f);
    f.cyl(Sdf::Sub, {-H - 0.05f, 0, 0}, {-H + 0.0080f, 0, 0}, 0.0310f).cyl(Sdf::Sub, {H - 0.0060f, 0, 0}, {H + 0.05f, 0, 0}, 0.0260f);
    f.cyl(Sdf::Sub, {-H - 0.03f, 0.0920f, 0}, {H - 0.012f, 0.0920f, 0}, 0.0060f);                                                  // oil gallery, drilled from behind
    for (int e = -1; e < 2; e += 2) for (int q = -1; q < 2; q += 2) f.cyl(Sdf::Sub, {float(e) * (H + 0.01f), 0.0160f, float(q) * 0.1120f}, {float(e) * (H - 0.024f), 0.0160f, float(q) * 0.1120f}, 0.0052f);
    for (int i = 0; i < d.cylinders; ++i) { const Xform k = d.cyl(i); f.cyl(Sdf::Sub, k.point({0, 0.020f, 0}), k.point({0, D + 0.02f, 0}), rb); }
    for (int b = 0; b < 2; ++b) {
        const Xform k = d.bankMirror(b);
        f.begin();                                                                                                                // water around the upper half of the bores only
        for (int t = 0; t < d.throws; ++t) f.cyl(Sdf::Add, k.point({d.cylX(2 * t + b), D - 0.0560f, 0}), k.point({d.cylX(2 * t + b), D - 0.0080f, 0}), rb + 0.0086f, 0.002f, 0.002f).finish(kCastAlu);
        for (int t = 0; t < d.throws; ++t) f.cyl(Sdf::Sub, k.point({d.cylX(2 * t + b), 0.03f, 0}), k.point({d.cylX(2 * t + b), D + 0.02f, 0}), rb + 0.0042f).finish(kCastAlu);
        for (int j = 0; j <= d.throws; ++j) for (int q = -1; q < 2; q += 2) f.cyl(Sdf::Sub, k.point({studX(d, b, j), 0.05f, float(q) * (rb + kStud)}), k.point({studX(d, b, j), D + 0.02f, float(q) * (rb + kStud)}), 0.0078f).finish(kCastAlu);
        f.end(Sdf::Sub).finish(kCastAlu);
        f.capsule(Sdf::Sub, k.point({-H + 0.014f, 0.0850f, w + 0.0030f}), k.point({H + 0.02f, 0.0850f, w + 0.0030f}), 0.0075f, 0.0090f).finish(kCastAlu);
        for (int t = 0; t < d.throws; ++t) f.capsule(Sdf::Sub, k.point({d.cylX(2 * t + b), 0.0850f, w + 0.0030f}), k.point({d.cylX(2 * t + b), D - 0.0480f, rb + 0.0064f}), 0.0050f, 0.0040f).finish(kCastAlu);
        for (int j = 0; j <= d.throws; ++j) for (int q = -1; q < 2; q += 2) f.cyl(Sdf::Sub, k.point({studX(d, b, j), D - 0.0500f, float(q) * (rb + kStud)}), k.point({studX(d, b, j), D + 0.01f, float(q) * (rb + kStud)}), 0.0046f);
    }
    return meshSdf(f, {0.0022f, 0.00015f, 28, 0.0008f});
}

Mesh sumpMesh(const Datums& d, const EngineSpec& s) {       // carries the lower halves of the main bearings; one scavenge slot for every pair of cylinders
    Sdf f(kCastAlu, kMachined);
    const float H = d.half, y1 = -L::kFloor;
    f.prism(Sdf::Add, Xform{{0, 0, 1}, {0, 1, 0}, {-1, 0, 0}, {}}, {{-0.0600f, y1}, {0.0600f, y1}, {0.0760f, y1 + 0.0140f}, {0.0800f, -0.0080f}, {0.0800f, 0.0f}, {-0.0800f, 0.0f}, {-0.0800f, -0.0080f}, {-0.0760f, y1 + 0.0140f}}, H, 0.003f);
    f.box(Sdf::Add, translate(0, -0.0045f, 0), {H, 0.0045f, 0.0930f}, 0.0015f, 0.005f);
    for (int j = 0; j <= d.throws; ++j) for (int q = -1; q < 2; q += 2) f.capsule(Sdf::Add, {clampf(d.mainX(j), -H + 0.009f, H - 0.009f), -0.0060f, float(q) * 0.0830f}, {clampf(d.mainX(j), -H + 0.009f, H - 0.009f), y1 + 0.0160f, float(q) * 0.0730f}, 0.0088f, 0.0060f, 0.006f);
    for (int q = -1; q < 2; q += 2) for (int j = 0; j < 3; ++j) f.cyl(Sdf::Add, {mixf(-0.12f, 0.15f, float(j) / 2), -0.0220f, float(q) * 0.0760f}, {mixf(-0.12f, 0.15f, float(j) / 2), -0.0220f, float(q) * 0.0960f}, 0.0150f, 0.001f, 0.005f);      // seats of the pumps
    f.half(Sdf::And, {0, 1, 0}, -0.0003f).half(Sdf::And, {0, -1, 0}, -y1).half(Sdf::And, {1, 0, 0}, H).half(Sdf::And, {-1, 0, 0}, H);
    bays(f, d, 0.0140f);
    f.cyl(Sdf::Sub, {-H - 0.05f, 0, 0}, {H + 0.05f, 0, 0}, 0.5f * float(s.mainDia) + 0.0022f);
    f.cyl(Sdf::Sub, {-H - 0.05f, 0, 0}, {-H + 0.0080f, 0, 0}, 0.0310f).cyl(Sdf::Sub, {H - 0.0060f, 0, 0}, {H + 0.05f, 0, 0}, 0.0260f);
    for (int t = 0; t < d.throws; ++t) for (int q = -1; q < 2; q += 2) f.capsule(Sdf::Sub, {d.throwX(t), -0.0340f, float(q) * 0.0360f}, {d.throwX(t), -0.0240f, float(q) * 0.0990f}, 0.0085f, 0.0070f).finish(kMachined);
    f.half(Sdf::And, {0, 1, 0}, -0.0003f);
    return meshSdf(f, {0.0021f, 0.00013f});
}

Mesh headMesh(const Datums& d, const EngineSpec& s) {       // in bank coordinates, as on the right
    Sdf f(kCastAlu, kMachined);
    const float H = d.half, D = d.deck, top = D + d.railU, rb = 0.5f * d.B, sg = 0.5f * d.stag, wi = d.inFlange.z, we = d.exFlange.z;
    const Datums::Valve I = d.valve(0), E = d.valve(2);
    const float gz0 = I.pivot.z - 0.0082f, gz1 = E.pivot.z + 0.0082f, zc = 0.5f * (gz0 + gz1), hz = 0.5f * (gz1 - gz0);
    const float ri = 0.5f * float(s.portDia) * 1.04f, re = 0.5f * float(s.primaryDia);
    f.box(Sdf::Add, translate(0, D + 0.0220f, 0.5f * (wi + we) + 0.004f), {H + 0.006f, 0.0220f, 0.5f * (we - wi) - 0.0060f}, 0.004f);
    f.box(Sdf::Add, translate(0, 0.5f * (D + 0.034f + top), zc), {H + 0.006f, 0.5f * (top - D - 0.034f), hz + 0.0052f}, 0.004f, 0.012f);
    f.box(Sdf::Add, translate(0, top - 0.0040f, zc), {H + 0.006f, 0.0050f, hz + 0.0092f}, 0.002f, 0.003f);
    for (int t = 0; t < d.throws; ++t) {
        const float x = d.throwX(t) + sg;
        const Vec3 fi = d.inFlange + Vec3{x, 0, 0}, fe = d.exFlange + Vec3{x, 0, 0};
        f.capsule(Sdf::Add, {x, D + 0.024f, -0.030f}, fi - d.inDir * 0.010f, 0.0290f, 0.0300f, 0.009f);
        f.cyl(Sdf::Add, fi - d.inDir * 0.0070f, fi, 0.0350f, 0.001f, 0.004f);
        f.capsule(Sdf::Add, {x, D + 0.020f, 0.026f}, fe - d.exDir * 0.010f, 0.0245f, 0.0255f, 0.008f);
        f.box(Sdf::Add, Xform{{1, 0, 0}, normalize(cross(d.exDir, {1, 0, 0})), d.exDir, fe - d.exDir * 0.0045f}, {0.0370f, 0.0255f, 0.0045f}, 0.004f, 0.004f);
    }
    // Ears for the studs that hang the engine on the chassis in front and the gearbox behind it
    for (int e = -1; e < 2; e += 2) f.cyl(Sdf::Add, {float(e) * H, D + 0.0540f, gz1 + 0.0140f}, {float(e) * (H - 0.030f), D + 0.0540f, gz1 + 0.0140f}, 0.0125f, 0.002f, 0.010f);
    f.half(Sdf::And, {0, -1, 0}, -D).half(Sdf::And, {0, 1, 0}, top).half(Sdf::And, {1, 0, 0}, H).half(Sdf::And, {-1, 0, 0}, H);
    f.box(Sdf::Sub, translate(0, D + 0.0560f + 0.040f, zc), {H - 0.0060f, 0.040f, hz}, 0.004f).finish(kCastAlu);                    // open box for the valve gear
    for (int t = 0; t < d.throws; ++t) {
        const float x = d.throwX(t) + sg;
        const Vec3 o{x, 0, 0};
        f.cyl(Sdf::Add, {x, D + 0.030f, 0.002f}, {x, top, 0.002f}, 0.0110f, 0.001f, 0.003f);                                       // plug tower
        for (int k = 0; k < 4; ++k) { const Datums::Valve v = d.valve(k); f.cyl(Sdf::Add, o + v.seat + v.axis * 0.0420f, o + v.seat + v.axis * 0.0640f, 0.0196f, 0.001f, 0.003f); }
        f.cyl(Sdf::Add, {x, D + 0.0420f, 0.002f}, {x, D + 0.0700f, 0.002f}, 0.0110f, 0.001f, 0.002f);
        for (int k = 0; k < 4; ++k) { const Datums::Valve v = d.valve(k); f.cyl(Sdf::Sub, o + v.seat + v.axis * 0.0495f, o + v.seat + v.axis * 0.0900f, 0.0171f); }      // seats of the gas springs
        // Every valve lies in a facet of its own: four planes, tangents to a sphere
        f.begin();
        f.cyl(Sdf::Add, {x, D - 0.02f, 0}, {x, D + 0.03f, 0}, rb - 0.0006f);
        for (int k = 0; k < 4; ++k) { const Datums::Valve v = d.valve(k); f.half(Sdf::And, v.axis, dot(v.axis, o + v.seat)).finish(kMachined); }
        f.end(Sdf::Sub, 0.0010f);
        const Vec3 mi{x, D + 0.0330f, -0.0500f}, me{x, D + 0.0270f, 0.0460f};
        for (int k = 0; k < 4; ++k) {
            const Datums::Valve v = d.valve(k);
            const bool in = k < 2;
            const float rp = 0.5f * float(in ? s.intake.dia : s.exhaust.dia) * 0.88f;
            const Vec3 s0 = o + v.seat;
            f.duct(Sdf::Sub, {s0 - v.axis * 0.004f, s0 + v.axis * 0.004f, s0 + v.axis * 0.0135f + Vec3{0, 0, in ? -0.0040f : 0.0045f}, lerp(s0 + v.axis * 0.0200f, in ? mi : me, 0.55f), in ? mi : me}, {rp * 1.06f, rp, rp, rp * 0.98f, in ? ri - 0.0015f : re - 0.0008f}, 0.003f);
        }
        f.duct(Sdf::Sub, {mi, o + d.inFlange - d.inDir * 0.012f, o + d.inFlange + d.inDir * 0.01f}, {ri - 0.0015f, ri, ri}, 0.004f);
        f.duct(Sdf::Sub, {me, o + d.exFlange - d.exDir * 0.012f, o + d.exFlange + d.exDir * 0.01f}, {re - 0.0008f, re, re}, 0.004f);
        for (int k = 0; k < 4; ++k) { const Datums::Valve v = d.valve(k); f.cyl(Sdf::Sub, o + v.seat + v.axis * 0.017f, o + v.seat + v.axis * 0.06f, 0.0048f); }
        f.cyl(Sdf::Sub, {x, D + 0.002f, 0.002f}, {x, D + 0.028f, 0.002f}, 0.0050f);
        f.cyl(Sdf::Sub, {x, D + 0.0250f, 0.002f}, {x, top + 0.01f, 0.002f}, 0.0088f);
        for (int q = -1; q < 2; q += 2) f.capsule(Sdf::Sub, {x + float(q) * 0.0420f, D + 0.0130f, -0.010f}, {x + float(q) * 0.0420f, D + 0.0130f, 0.022f}, 0.0052f, 0.0052f).finish(kCastAlu);      // water
        f.capsule(Sdf::Sub, {x - 0.036f, D + 0.0240f, 0.0060f}, {x + 0.036f, D + 0.0240f, 0.0060f}, 0.0036f, 0.0036f).finish(kCastAlu);
    }
    for (int j = 0; j <= d.throws; ++j) {                                                                                          // five bearings for each camshaft, and between them its shaft for the levers
        const float x = clampf(d.mainX(j) + sg, -H + d.camEnd, H - d.camEnd);
        for (const Datums::Valve* v : {&I, &E}) {
            f.box(Sdf::Add, translate(x, 0.5f * (D + 0.048f + top), v->cam.z), {0.0074f, 0.5f * (top - D - 0.048f), 0.0205f}, 0.002f, 0.003f);
            const float side = v->cam.z < 0 ? -1.0f : 1.0f;
            f.box(Sdf::Add, translate(x, 0.5f * (D + 0.048f + v->pivot.y + 0.0080f), v->pivot.z - side * 0.0040f), {0.0074f, 0.5f * (v->pivot.y + 0.0080f - D - 0.048f), 0.0110f}, 0.002f, 0.003f);
        }
    }
    for (const Datums::Valve* v : {&I, &E}) f.cyl(Sdf::Sub, {-H - 0.02f, v->pivot.y, v->pivot.z}, {H + 0.02f, v->pivot.y, v->pivot.z}, 0.0043f);
    for (int j = 0; j <= d.throws; ++j) for (int q = -1; q < 2; q += 2) f.cyl(Sdf::Sub, {studX(d, 0, j), D - 0.01f, float(q) * (rb + kStud)}, {studX(d, 0, j), D + 0.052f, float(q) * (rb + kStud)}, 0.0050f);
    for (int e = -1; e < 2; e += 2) f.cyl(Sdf::Sub, {float(e) * (H + 0.01f), D + 0.0540f, gz1 + 0.0140f}, {float(e) * (H - 0.022f), D + 0.0540f, gz1 + 0.0140f}, 0.0050f);
    f.half(Sdf::And, {0, 1, 0}, top);
    return meshSdf(f, {0.0020f, 0.00011f});
}

Mesh coverMesh(const Datums& d) {                           // cut from the solid: a ladder that holds both camshafts down and stiffens the head, closed on top
    Sdf f(kMachined, kMachined);
    const float H = d.half, y0 = d.deck + d.railU + 0.0006f, sg = 0.5f * d.stag;
    const Datums::Valve I = d.valve(0), E = d.valve(2);
    const float z0 = I.pivot.z - 0.0134f, z1 = E.pivot.z + 0.0134f, zc = 0.5f * (z0 + z1), hz = 0.5f * (z1 - z0), R = 0.0305f;
    f.box(Sdf::Add, translate(0, y0 + 0.0040f, zc), {H, 0.0040f, hz + 0.0040f}, 0.0015f);
    const auto shape = [&](Sdf::Mode m, float in) {
        f.begin();
        for (const Vec3& cam : {I.cam, E.cam}) f.capsule(Sdf::Add, {-H + 0.0290f, cam.y, cam.z}, {H - 0.0290f, cam.y, cam.z}, R - in, R - in, 0.004f);
        for (const Vec3& cam : {I.cam, E.cam}) f.cyl(Sdf::Add, {-H + (in > 0 ? 0.0060f : 0.0f), cam.y, cam.z}, {H - (in > 0 ? 0.0060f : 0.0f), cam.y, cam.z}, R - 0.0045f - in, 0.003f, 0.004f);
        f.box(Sdf::Add, translate(0, 0.5f * (y0 - 0.01f + I.cam.y + 0.0110f - in), zc), {H - 0.0060f - in, 0.5f * (I.cam.y + 0.0110f - in - y0 + 0.01f), 0.5f * (E.cam.z - I.cam.z)}, 0.003f, 0.006f);
        f.end(m, m == Sdf::Add ? 0.003f : 0.0f);
    };
    shape(Sdf::Add, 0);
    // Ribs across, where the camshafts' bearings are, and one along each barrel
    for (int j = 0; j <= d.throws; ++j) {
        const float x = clampf(d.mainX(j) + sg, -H + d.camEnd, H - d.camEnd);
        for (const Vec3& cam : {I.cam, E.cam}) f.torus(Sdf::Add, alignY({x, cam.y, cam.z}, {1, 0, 0}), R - 0.0020f, 0.0034f, 0.003f);
        f.box(Sdf::Add, translate(x, I.cam.y + 0.0120f, zc), {0.0030f, 0.0085f, 0.5f * (E.cam.z - I.cam.z) - 0.0100f}, 0.001f, 0.004f);
    }
    f.box(Sdf::Add, translate(0, y0 + 0.0200f, z1 - 0.0010f), {H - 0.0300f, 0.0140f, 0.0016f}, 0.0008f, 0.003f);
    f.half(Sdf::And, {0, -1, 0}, -y0);
    shape(Sdf::Sub, 0.0032f);
    for (int j = 0; j <= d.throws; ++j) {                                                                                          // the caps of the bearings are part of it
        const float x = clampf(d.mainX(j) + sg, -H + d.camEnd, H - d.camEnd);
        for (const Vec3& cam : {I.cam, E.cam}) f.box(Sdf::Add, translate(x, 0.5f * (y0 + cam.y + R - 0.004f), cam.z), {0.0070f, 0.5f * (cam.y + R - 0.004f - y0), 0.0200f}, 0.0015f, 0.002f);
    }
    for (int t = 0; t < d.throws; ++t) {
        const float x = d.throwX(t) + sg;
        f.cyl(Sdf::Add, {x, y0, 0.002f}, {x, I.cam.y + 0.0190f, 0.002f}, 0.0155f, 0.001f, 0.003f);
        f.cyl(Sdf::Sub, {x, y0 - 0.01f, 0.002f}, {x, I.cam.y + 0.04f, 0.002f}, 0.0110f);
    }
    for (const Vec3& cam : {I.cam, E.cam}) f.cyl(Sdf::Sub, {-H + 0.0050f, cam.y, cam.z}, {H + 0.02f, cam.y, cam.z}, 0.0126f);
    f.half(Sdf::And, {0, -1, 0}, -y0).half(Sdf::And, {1, 0, 0}, H).half(Sdf::And, {-1, 0, 0}, H);
    return meshSdf(f, {0.0018f, 0.00010f});
}

// The timing gears' case: a skin drawn tight around the whole train
Mesh gearCaseMesh(const Datums& d, const L& l) {
    Sdf f(kCastAlu, kMachined);
    const float x0 = d.half + 0.0002f, x1 = l.xCover, m = l.module, y1 = -L::kFloor;
    const auto r = [&](int teeth) { return 0.5f * m * float(teeth); };
    const auto body = [&](Sdf::Mode mode, float in, float a, float b, float k) {
        const auto disc = [&](Vec3 p, float R) { f.cyl(mode, {a, p.y, p.z}, {b, p.y, p.z}, R - in, 0.004f, k); };
        const auto web = [&](Vec3 p, Vec3 q, float R) { const Vec3 P{0, p.y, p.z}, Q{0, q.y, q.z}, t = normalize(Q - P), c = (P + Q) * 0.5f; f.box(mode, Xform{{1, 0, 0}, t, cross(Vec3{1, 0, 0}, t), {0.5f * (a + b), c.y, c.z}}, {0.5f * (b - a), 0.5f * length(Q - P), R - in}, 0.004f, k); };
        disc({}, r(L::kCrank) + 0.0150f);
        for (int q = 0; q < 2; ++q) {
            disc(l.pair[q], r(L::kBig) + 0.0080f); disc(l.idler[q], r(L::kIdler) + 0.0080f);
            for (int e = 0; e < 2; ++e) { disc(l.cam[q][e], r(L::kCam) + 0.0085f); web(l.idler[q], l.cam[q][e], r(L::kCam) - 0.0020f); }
            web(l.cam[q][0], l.cam[q][1], r(L::kCam) - 0.0040f); web(l.pair[q], l.idler[q], r(L::kSmall) + 0.0100f); web({}, l.pair[q], r(L::kCrank) + 0.0100f);
            disc(l.pumpIdler[q], r(L::kPumpIdler) + 0.0070f); disc(l.pump[q], r(L::kPump) + 0.0075f);
            web({}, l.pump[q], r(L::kPump) + 0.0060f);
        }
    };
    body(Sdf::Add, 0, x0, x1 + 0.012f, 0.008f);
    const Xform across{{0, 0, 1}, {0, 1, 0}, {-1, 0, 0}, {0.5f * (x0 + x1), 0, 0}};      // polygon x -> z; ties the pumps' ends to the middle
    const float zp = std::fabs(l.pump[0].z);
    const auto apron = [&](Sdf::Mode mode, float in, float half, float shift, float k) { Xform q = across; q.T.x += shift; f.prism(mode, q, {{-zp - 0.0300f + in, -0.0570f + in}, {zp + 0.0300f - in, -0.0570f + in}, {zp + 0.0340f - in, -0.0200f}, {0.1250f - in, 0.0600f - in}, {-0.1250f + in, 0.0600f - in}, {-zp - 0.0340f + in, -0.0200f}}, half, 0.004f, k); };
    apron(Sdf::Add, 0, 0.5f * (x1 - x0) + 0.006f, 0.006f, 0.008f);
    f.half(Sdf::And, {1, 0, 0}, x1);                        // one flat face, whatever swelled where the discs run together
    // Ribs over the front; the bosses between them are turned, see below
    for (int q = 0; q < 2; ++q) {
        const auto rib = [&](Vec3 a, Vec3 b, float R) { f.capsule(Sdf::Add, {x1 - 0.001f, a.y, a.z}, {x1 - 0.001f, b.y, b.z}, R, R, 0.005f); };
        rib({}, l.pair[q], 0.0036f); rib(l.pair[q], l.idler[q], 0.0036f); rib(l.idler[q], l.cam[q][0], 0.0034f); rib(l.idler[q], l.cam[q][1], 0.0034f); rib({}, l.pump[q], 0.0034f);
    }
    f.half(Sdf::And, {-1, 0, 0}, -x0).half(Sdf::And, {0, -1, 0}, -y1 + 0.0010f);
    body(Sdf::Sub, 0.0045f, x0 - 0.02f, x1 - 0.0042f, 0.0f); f.finish(kCastAlu);
    apron(Sdf::Sub, 0.0045f, 0.5f * (x1 - x0), -0.0042f, 0.0f); f.finish(kCastAlu);
    f.half(Sdf::And, {0, -1, 0}, -y1 + 0.0010f);
    Mesh c = meshSdf(f, {0.0021f, 0.00012f});
    // The front is one plane. Next to the ribs its corners lean with their fillets, and the long triangles between them would show it: they get corners of their own
    for (size_t t = 0; t + 2 < c.i.size(); t += 3) {
        bool flat = true;
        for (size_t j = 0; j < 3; ++j) flat &= std::fabs(c.v[c.i[t + j]].p.x - x1) < 1e-4f;
        for (size_t j = 0; flat && j < 3; ++j) if (uint32_t& k = c.i[t + j]; c.v[k].n.x < 0.9999f) { Vertex w = c.v[k]; w.n = {1, 0, 0}; k = uint32_t(c.v.size()); c.v.push_back(w); }
    }
    return c;
}

// A boss for every shaft that ends in the gear case's front: those of the compliant pair, the idler and the camshafts closed with a plug
Mesh bossMesh(const L& l) {
    Mesh m;
    const Mesh closed = lathe({{0, 0}, {0.0158f, 0}, {0.0142f, 0.0016f}, {0.0142f, 0.0046f}, {0.0134f, 0.0054f}, {0, 0.0054f}}, 48).paint(kCastAlu);
    Mesh open = lathe({{0, 0}, {0.0158f, 0}, {0.0142f, 0.0016f}, {0.0142f, 0.0046f}, {0.0134f, 0.0054f}, {0.0104f, 0.0054f}, {0.0098f, 0.0048f}, {0.0098f, 0.0032f}, {0, 0.0032f}}, 48).paint(kCastAlu);
    open.append(lathe({{0, 0.0026f}, {0.0092f, 0.0026f}, {0.0092f, 0.0040f}, {0.0086f, 0.0046f}, {0, 0.0046f}}, 36).paint(kMachined));
    open.append(capScrew(0.0042f).paint(kSteel), translate(0, 0.0044f, 0));
    const auto at = [&](Vec3 p) { return alignY({l.xCover - 0.0010f, p.y, p.z}, {1, 0, 0}); };
    for (int q = 0; q < 2; ++q) { for (const Vec3& p : {l.pair[q], l.idler[q], l.cam[q][0], l.cam[q][1]}) m.append(open, at(p)); for (const Vec3& p : {l.pump[q], l.pumpIdler[q]}) m.append(closed, at(p)); }
    m.append(lathe({{0, 0}, {0.0312f, 0}, {0.0292f, 0.0020f}, {0.0292f, 0.0050f}, {0.0280f, 0.0062f}, {0, 0.0062f}}, 72).paint(kCastAlu), at({}));       // over the crank's nose
    for (int j = 0; j < 6; ++j) { const float g = 2 * kPiF * (float(j) + 0.5f) / 6; m.append(capScrew(0.0030f).paint(kSteel), alignY({l.xCover + 0.0050f, 0.0215f * std::cos(g), 0.0215f * std::sin(g)}, {1, 0, 0})); }
    return m;
}

}  // namespace

void buildCa2006Block(BuildContext& c) {
    const Datums& d = c.d;
    const EngineSpec& s = c.s;
    const L l(d);
    Assembly& a = c.a;
    const float H = d.half, D = d.deck, rb = 0.5f * d.B;
    Mesh block, sump, head, cover, front;
    {
        std::thread t[] = {std::thread([&] { block = blockMesh(d, s); }), std::thread([&] { sump = sumpMesh(d, s); }), std::thread([&] { head = headMesh(d, s); }), std::thread([&] { cover = coverMesh(d); }), std::thread([&] { front = gearCaseMesh(d, l); })};
        for (auto& q : t) q.join();
    }
    for (Mesh* m : {&block, &sump, &head, &cover, &front}) flatten(*m);
    block.bind(kFieldLump, alongBank(d, lump::kBlock)); sump.bind(kFieldLump, channel(lump::kOilReturn)); front.bind(kFieldLump, channel(lump::kOilGallery));
    a.part("cylinder block", std::move(block), gBlock, kClip | kCasing, cAlu);
    a.part("sump", std::move(sump), gBlock, kClip | kCasing, cAlu).explode = {0, -0.27f, 0};
    a.part("timing gear case", std::move(front), gFront, kClip | kCasing, cAlu).explode = {0.36f, 0, 0};
    { Mesh bosses = bossMesh(l); bosses.bind(kFieldLump, channel(lump::kOilGallery)); a.part("gear case bosses", std::move(bosses), gFront, kClip | kCasing, cAlu).explode = {0.36f, 0, 0}; }
    Mesh studs;
    for (int b = 0; b < 2; ++b) {
        const Xform k = d.bankMirror(b), km = b ? k * translate(-d.stag, 0, 0) : k;      // the left head is the right one's mirror image, a rod's width further back
        const Vec3 up = k.Y;
        Mesh h = head.transformed(km);
        h.bind(kFieldLump, alongBank(d, lump::kHead));
        a.part(b ? "left cylinder head" : "right cylinder head", std::move(h), gHeads, kClip | kCasing, cHead).explode = up * 0.16f;
        Mesh cv = cover.transformed(km);
        cv.bind(kFieldLump, channel(lump::kOilGallery));
        a.part(b ? "left cam cover" : "right cam cover", std::move(cv), gCovers, kClip | kCasing, cCover).explode = up * 0.37f;

        Mesh guides, plugs, coils, bolts;
        const float y0 = D + 0.0360f, y1 = d.valve(0).cam.y + 0.0200f;
        for (int t = 0; t < d.throws; ++t) {
            const Xform q = d.cyl(2 * t + b);
            for (int v = 0; v < 4; ++v) {
                const Datums::Valve w = d.valve(v);
                guides.append(lathe({{0.0029f, 0}, {0.0048f, 0}, {0.0048f, 0.0290f}, {0.0029f, 0.0290f}}, 18).paint(kBrass), q * alignY(w.seat + w.axis * 0.0200f, w.axis));
                const float rv = 0.5f * float(v < 2 ? s.intake.dia : s.exhaust.dia);
                guides.append(lathe({{rv * 0.87f, 0.0005f}, {rv * 0.985f, 0.0005f}, {rv * 1.030f, 0.0018f}, {rv * 1.030f, 0.0052f}, {rv * 0.87f, 0.0052f}}, 36).paint(kCopper), q * alignY(w.seat, w.axis));
            }
            plugs.append(lathe({{0, 0}, {0.0016f, 0}, {0.0016f, 0.0018f}, {0.0047f, 0.0018f}, {0.0047f, 0.0200f}, {0.0070f, 0.0210f}, {0.0070f, 0.0270f}, {0.0042f, 0.0290f}, {0.0039f, 0.0460f}, {0, 0.0460f}}, 20).paint(kSteel), q * translate(0, D + 0.0046f, 0.002f));
            Mesh cl = lathe({{0, 0}, {0.0080f, 0}, {0.0084f, y1 - y0 - 0.0060f}, {0.0128f, y1 - y0}, {0.0128f, y1 - y0 + 0.0150f}, {0.0112f, y1 - y0 + 0.0170f}, {0, y1 - y0 + 0.0170f}}, 28).paint(kPlastic);
            cl.append(cylinder(0.0052f, 0.0120f, 18, 0.001f).paint(kMachined), alignY({0, y1 - y0 + 0.0105f, 0.0110f}, {0, 0.15f, 1}));      // connector
            coils.append(cl, q * translate(0, y0, 0.002f));
        }
        a.part("valve guides and seats", std::move(guides), gHeads, kClip, cSteel).explode = up * 0.16f;
        a.part("spark plugs", std::move(plugs), gHeads, kClipCross, cSteel).explode = up * 0.16f;
        a.part("ignition coils", std::move(coils), gCovers, kClipCross, cResin).explode = up * 0.52f;
        const float w = rb + 0.0165f;
        std::vector<std::vector<Vec2>> holes;
        for (int t = 0; t < d.throws; ++t) holes.push_back(circle(rb + 0.0006f, 60, {d.cylX(2 * t + b), 0}));
        a.part("head gasket", extrude({{-H, -w}, {H, -w}, {H, w}, {-H, w}}, 0.0006f, 0, holes).paint(kCopper).transformed(Xform{{1, 0, 0}, -cross(Vec3{1, 0, 0}, k.Y), k.Y, k.Y * (D - 0.0003f)}), gHeads, kClip | kCasing, cSteel).explode = up * 0.080f;
        const float z0 = d.valve(0).pivot.z - 0.0134f, z1 = d.valve(2).pivot.z + 0.0134f;
        for (int j = 0; j < 7; ++j) for (int q = 0; q < 2; ++q) bolts.append(hexBolt(0.0048f).paint(kSteel), k * translate(mixf(-H + 0.012f, H - 0.012f, float(j) / 6.0f), D + d.railU + 0.0086f, q ? z1 - 0.0004f : z0 + 0.0004f));
        a.part("cover bolts", std::move(bolts), gCovers, kClip | kCasing, cSteel).explode = up * 0.41f;
        for (int e = -1; e < 2; e += 2) studs.append(cylinder(0.0048f, 0.0480f, 18, 0.001f).paint(kSteel), alignY(k.point({float(e) * (H - 0.0200f), D + 0.0540f, d.valve(2).pivot.z + 0.0082f + 0.0140f}), {float(e), 0, 0}));
    }
    for (int e = -1; e < 2; e += 2) for (int q = -1; q < 2; q += 2) studs.append(cylinder(0.0050f, 0.0480f, 18, 0.001f).paint(kSteel), alignY({float(e) * (H - 0.0200f), 0.0160f, float(q) * 0.1120f}, {float(e), 0, 0}));
    a.part("mounting studs", std::move(studs), gBlock, kClipCross, cSteel);
    Mesh sb, fb;
    for (int j = 0; j < 9; ++j) for (int q = -1; q < 2; q += 2) sb.append(hexBolt(0.0056f).paint(kSteel), alignY({mixf(-H + 0.011f, H - 0.011f, float(j) / 8.0f), -0.0088f, float(q) * 0.0875f}, {0, -1, 0}));
    a.part("sump bolts", std::move(sb), gBlock, kClip | kCasing, cSteel).explode = {0, -0.32f, 0};
    for (int b = 0; b < 2; ++b) for (int e = 0; e < 2; ++e) for (int j = 0; j < 4; ++j) {
        const Vec3 p = l.cam[b][e], n = normalize(d.bankMirror(b).dir({0, 1, e ? 0.7f : -0.7f}));
        const float g = std::atan2(n.z, n.y) + (float(j) - 1.5f) * 0.62f, R = 0.5f * l.module * L::kCam + 0.0052f;
        fb.append(capScrew(0.0046f).paint(kSteel), alignY({l.xCover - 0.0008f, p.y + R * std::cos(g), p.z + R * std::sin(g)}, {1, 0, 0}));
    }
    a.part("gear case bolts", std::move(fb), gFront, kClip | kCasing, cSteel).explode = {0.41f, 0, 0};
}

}  // namespace geo
