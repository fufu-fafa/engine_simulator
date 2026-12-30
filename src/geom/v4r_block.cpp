// Panigale castings: crankcase halves with the gearbox behind the crank, two cylinder banks at 90 degrees, heads, covers,
// chain and side covers, magnesium sump, with liners, gaskets and fasteners.
#include "fittings.h"
#include "v4r.h"
#include <thread>
#include "../render/renderer.h"

namespace geo {

using gfx::kCasing;
using gfx::kClip;
using gfx::kClipCross;

namespace {

constexpr float kBay = 0.0600f;                 // radius that cranks, rods and counterweights need
constexpr float kBarrel = 0.0540f;              // the barrels rise out of the crankcase from here on, along the bore

std::function<float(const Vertex&)> alongBank(const Datums& d, int base) {      // bank by the side of the engine it is on
    return [&d, base](const Vertex& v) { const int b = v.p.z < 0 ? 1 : 0; return float(base + b * 8) + clampf(d.mid - (v.p.x - (b ? -0.5f : 0.5f) * d.stag) / d.pitch, 0.0f, float(d.throws) - 1.001f); };
}

float boltX(const Datums& d, int b, int j) { return clampf(d.mainX(j) + (b ? -0.5f : 0.5f) * d.stag, -d.half + 0.0095f, d.half - 0.0095f); }

// The hull around the crank and the two gearbox shafts, in (z, y)
void gearcase(Sdf& f, Sdf::Mode m, const V4rLines& l, float x0, float x1, float in, float k) {
    const auto rod = [&](Vec3 p, float r) { f.cyl(m, {x0, p.y, p.z}, {x1, p.y, p.z}, r - in, 0.004f, k); };
    const auto web = [&](Vec3 p, Vec3 q, float r) {
        const Vec3 t = normalize(q - p), c = (p + q) * 0.5f;
        f.box(m, Xform{{1, 0, 0}, t, cross(Vec3{1, 0, 0}, t), {0.5f * (x0 + x1), c.y, c.z}}, {0.5f * (x1 - x0), 0.5f * length(q - p), r - in}, 0.004f, k);
    };
    rod(l.clutch, 0.0500f); rod(l.out, 0.0470f);
    web({0, 0, 0}, l.clutch, 0.0500f); web(l.clutch, l.out, 0.0470f);
}

Mesh upperMesh(const Datums& d, const V4rLines& l) {
    Sdf f(kCastAlu, kMachined);
    const float H = d.half, D = d.deck, rb = 0.5f * d.B, w = rb + 0.0130f;
    f.cyl(Sdf::Add, {-H, 0, 0}, {H, 0, 0}, 0.0700f, 0.004f);
    for (int b = 0; b < 2; ++b) {
        const Xform k = d.bankMirror(b), up{{1, 0, 0}, k.Y, cross(Vec3{1, 0, 0}, k.Y), {}};
        f.box(Sdf::Add, up * translate(0, 0.5f * (kBarrel - 0.020f + D), 0), {H, 0.5f * (D - kBarrel + 0.020f), w}, 0.006f, 0.016f);
        for (int j = 0; j <= d.throws; ++j) for (int q = -1; q < 2; q += 2) {
            const float x = boltX(d, b, j), z = float(q) * (rb + 0.0078f);
            f.capsule(Sdf::Add, k.point({x, kBarrel, z}), k.point({x, D, z}), 0.0085f, 0.0092f, 0.006f);
        }
        f.box(Sdf::Add, up * translate(0, D - 0.005f, 0), {H, 0.0050f, w + 0.0040f}, 0.002f, 0.005f);
        f.capsule(Sdf::Add, k.point({-H + 0.01f, 0.098f, w}), k.point({H - 0.01f, 0.098f, w}), 0.0036f, 0.0036f, 0.005f);
        const float xc = l.end(b) + l.away(b) * 0.0105f;                          // shaft for the chain, open towards its cover
        const Vec3 cam = k.point(d.valve(V4rLines::chainDrives(b, 1) ? 2 : 0).cam);
        const Vec3 t = normalize(Vec3{0, cam.y, cam.z});
        f.box(Sdf::Add, Xform{{1, 0, 0}, t, cross(Vec3{1, 0, 0}, t), Vec3{xc, 0, 0} + t * 0.080f}, {0.0135f, 0.0800f, 0.0440f}, 0.004f, 0.006f);
    }
    for (int b = 0; b < 2; ++b) { const Xform k = d.bankMirror(b); f.half(Sdf::And, k.Y, D); }                      // before the gearbox, which reaches beyond the rear deck
    gearcase(f, Sdf::Add, l, -H + 0.004f, H - 0.004f, 0, 0.008f);
    f.box(Sdf::Add, translate(0, 0.1040f, 0), {H - 0.006f, 0.0100f, 0.0400f}, 0.004f, 0.012f);                      // floor of the vee, over the water pump's channel
    for (int q = -1; q < 2; q += 2) f.cyl(Sdf::Add, {float(q) * (H - 0.022f), 0.0900f, -0.0480f}, {float(q) * (H - 0.022f), 0.1080f, -0.0480f}, 0.0100f, 0.001f, 0.004f);
    f.cyl(Sdf::Add, {-H + 0.012f, 0.0560f, -0.2600f}, {H - 0.012f, 0.0560f, -0.2600f}, 0.0150f, 0.002f, 0.010f);      // lug for the swingarm's pivot plates
    // --- Cut and cored ---
    f.half(Sdf::And, {0, -1, 0}, -0.0003f);
    f.half(Sdf::And, {1, 0, 0}, l.xL + 0.0240f).half(Sdf::And, {-1, 0, 0}, -(l.xR - 0.0240f));
    for (int t = 0; t < d.throws; ++t) { const float x = d.throwX(t); f.cyl(Sdf::Sub, {x - 0.5f * d.pitch + 0.0125f, 0, 0}, {x + 0.5f * d.pitch - 0.0125f, 0, 0}, kBay, 0.004f).finish(kCastAlu); }
    gearcase(f, Sdf::Sub, l, -H + 0.012f, H - 0.012f, 0.0065f, 0.004f);
    f.box(Sdf::Add, translate(0, 0.030f, -0.0840f), {H - 0.010f, 0.034f, 0.0045f}, 0.002f, 0.004f);                  // wall between crank and gears
    for (int t = 0; t < d.throws; ++t) { const float x = d.throwX(t); f.cyl(Sdf::Sub, {x - 0.5f * d.pitch + 0.0125f, 0, 0}, {x + 0.5f * d.pitch - 0.0125f, 0, 0}, kBay, 0.004f).finish(kCastAlu); }
    f.cyl(Sdf::Sub, {-H - 0.05f, 0, 0}, {H + 0.05f, 0, 0}, 0.0208f);                                               // main bearings
    f.cyl(Sdf::Sub, {l.xR - 0.05f, 0, 0}, {l.xR - 0.0005f, 0, 0}, 0.0480f).cyl(Sdf::Sub, {l.xL + 0.0005f, 0, 0}, {l.xL + 0.05f, 0, 0}, 0.0480f);      // room for the sprockets
    for (const Vec3& p : {l.clutch, l.out}) f.cyl(Sdf::Sub, {-H - 0.05f, p.y, p.z}, {H + 0.05f, p.y, p.z}, 0.0165f);
    for (int i = 0; i < d.cylinders; ++i) { const Xform k = d.cyl(i); f.cyl(Sdf::Sub, k.point({0, 0.020f, 0}), k.point({0, D + 0.02f, 0}), rb + 0.0020f); }
    for (int b = 0; b < 2; ++b) {
        const Xform k = d.bankMirror(b);
        f.begin();                                                                                               // water jacket
        for (int t = 0; t < d.throws; ++t) f.cyl(Sdf::Add, k.point({d.cylX(2 * t + b), 0.0980f, 0}), k.point({d.cylX(2 * t + b), D - 0.0070f, 0}), rb + 0.0092f, 0.002f, 0.002f).finish(kCastAlu);
        for (int t = 0; t < d.throws; ++t) f.cyl(Sdf::Sub, k.point({d.cylX(2 * t + b), 0.05f, 0}), k.point({d.cylX(2 * t + b), D + 0.02f, 0}), rb + 0.0052f).finish(kCastAlu);
        f.end(Sdf::Sub).finish(kCastAlu);
        for (int j = 0; j <= d.throws; ++j) for (int q = -1; q < 2; q += 2) { const float x = boltX(d, b, j), z = float(q) * (rb + 0.0078f); f.cyl(Sdf::Sub, k.point({x, D - 0.045f, z}), k.point({x, D + 0.01f, z}), 0.0044f); }
        const float xc = l.end(b) + l.away(b) * 0.0150f;
        const Vec3 cam = k.point(d.valve(V4rLines::chainDrives(b, 1) ? 2 : 0).cam), t = normalize(Vec3{0, cam.y, cam.z});
        f.box(Sdf::Sub, Xform{{1, 0, 0}, t, cross(Vec3{1, 0, 0}, t), Vec3{xc, 0, 0} + t * 0.110f}, {0.0125f, 0.1200f, 0.0385f}, 0.003f).finish(kCastAlu);
    }
    return meshSdf(f, {0.0022f, 0.00015f, 28, 0.0008f});
}

Mesh lowerMesh(const Datums& d, const V4rLines& l) {
    Sdf f(kCastAlu, kMachined);
    const float H = d.half;
    f.cyl(Sdf::Add, {-H, 0, 0}, {H, 0, 0}, 0.0700f, 0.004f);
    gearcase(f, Sdf::Add, l, -H + 0.004f, H - 0.004f, 0, 0.012f);
    f.box(Sdf::Add, translate(0, -0.0300f, -0.0400f), {H - 0.006f, 0.0290f, 0.1000f}, 0.008f, 0.012f);
    for (int j = 0; j <= d.throws; ++j) f.box(Sdf::Add, translate(clampf(d.mainX(j), -H + 0.007f, H - 0.007f), -0.032f, 0.010f), {0.0045f, 0.0270f, 0.0640f}, 0.002f, 0.005f);
    f.half(Sdf::And, {0, 1, 0}, -0.0003f).half(Sdf::And, {0, -1, 0}, -l.sumpTop).half(Sdf::And, {1, 0, 0}, l.xL).half(Sdf::And, {-1, 0, 0}, -l.xR);
    for (int t = 0; t < d.throws; ++t) { const float x = d.throwX(t); f.cyl(Sdf::Sub, {x - 0.5f * d.pitch + 0.0140f, 0, 0}, {x + 0.5f * d.pitch - 0.0140f, 0, 0}, kBay, 0.004f).finish(kCastAlu); }
    gearcase(f, Sdf::Sub, l, -H + 0.012f, H - 0.012f, 0.0065f, 0.004f);
    f.box(Sdf::Add, translate(0, -0.030f, -0.0840f), {H - 0.010f, 0.026f, 0.0045f}, 0.002f, 0.004f);
    for (int t = 0; t < d.throws; ++t) { const float x = d.throwX(t); f.cyl(Sdf::Sub, {x - 0.5f * d.pitch + 0.0140f, 0, 0}, {x + 0.5f * d.pitch - 0.0140f, 0, 0}, kBay, 0.004f).finish(kCastAlu); }
    f.cyl(Sdf::Sub, {-H - 0.05f, 0, 0}, {H + 0.05f, 0, 0}, 0.0208f);
    for (const Vec3& p : {l.clutch, l.out}) f.cyl(Sdf::Sub, {-H - 0.05f, p.y, p.z}, {H + 0.05f, p.y, p.z}, 0.0165f);
    f.half(Sdf::And, {0, 1, 0}, -0.0003f);
    return meshSdf(f, {0.0022f, 0.00013f});
}

Mesh sumpMesh(const Datums& d, const V4rLines& l) {      // magnesium: oil tank and filter housing under the crankcase
    Sdf f(kMagnesium, kMachined);
    const float H = d.half - 0.004f, y0 = l.sumpTop - 0.0008f, y1 = l.sumpBottom;
    f.box(Sdf::Add, translate(0, y0 - 0.004f, -0.0400f), {H, 0.0040f, 0.1000f}, 0.002f);
    f.prism(Sdf::Add, Xform{{0, 0, 1}, {0, 1, 0}, {-1, 0, 0}, {}}, {{-0.1000f, y1 + 0.020f}, {-0.0800f, y1}, {0.0180f, y1}, {0.0480f, y1 + 0.034f}, {0.0480f, y0 - 0.002f}, {-0.1000f, y0 - 0.002f}}, H - 0.010f, 0.006f, 0.004f);
    for (int k = -4; k <= 4; ++k) f.box(Sdf::Add, translate(float(k) * 0.0215f, y1 + 0.004f, -0.0320f), {0.0020f, 0.0090f, 0.0440f}, 0.0015f, 0.003f);      // cooling fins
    f.cyl(Sdf::Add, {-0.040f, y1 + 0.046f, 0.030f}, {-0.040f, y1 + 0.046f, 0.0560f}, 0.0310f, 0.002f, 0.006f);            // oil filter's seat, facing ahead
    f.cyl(Sdf::Add, {0.060f, y1 + 0.004f, -0.0200f}, {0.060f, y1 - 0.004f, -0.0200f}, 0.0130f, 0.001f, 0.004f);
    f.half(Sdf::And, {0, 1, 0}, y0);
    f.box(Sdf::Sub, translate(0, 0.5f * (y0 + y1) + 0.008f, -0.0260f), {H - 0.0150f, 0.5f * (y0 - y1) + 0.003f, 0.0680f}, 0.010f).finish(kMagnesium);
    Mesh m = meshSdf(f, {0.0022f, 0.00012f, 28, 0.0009f, false});
    m.append(hexBolt(0.0100f).paint(kSteel), alignY({0.060f, y1 - 0.0040f, -0.0200f}, {0, -1, 0}));
    return m;
}

Mesh headMesh(const Datums& d, const EngineSpec& s) {      // in bank coordinates, as on the front bank; its chain and gears are at -X
    Sdf f(kCastAlu, kMachined);
    const float H = d.half, D = d.deck, top = D + d.railU, rb = 0.5f * d.B, sg = 0.5f * d.stag, wi = d.inFlange.z, we = d.exFlange.z, x0 = d.rearX - 0.0120f;
    const Datums::Valve I = d.valve(0), E = d.valve(2);
    const float gz0 = I.pivot.z - 0.0085f, gz1 = E.pivot.z + 0.0085f, zc = 0.5f * (gz0 + gz1), hz = 0.5f * (gz1 - gz0);
    const float ri = 0.5f * float(s.portDia) * 1.06f, re = 0.5f * float(s.primaryDia) * 0.97f;
    const float over = H + 0.006f;                                                                                // cut to length further down, so that both ends come out machined
    f.box(Sdf::Add, translate(0, D + 0.030f, 0.5f * (wi + we)), {over, 0.030f, 0.5f * (we - wi) - 0.0080f}, 0.004f);
    f.box(Sdf::Add, translate(0, 0.5f * (D + 0.046f + top), zc), {over, 0.5f * (top - D - 0.046f), hz + 0.0060f}, 0.004f, 0.014f);
    f.box(Sdf::Add, translate(0, top - 0.0040f, zc), {over, 0.0050f, hz + 0.0100f}, 0.002f, 0.003f);
    const float gx = 0.5f * (x0 - 0.0120f - H);                                                                 // room for gears and chain at one end
    f.box(Sdf::Add, translate(gx, 0.5f * (D + top), zc), {0.5f * (-H - x0 + 0.0120f) + 0.008f, 0.5f * (top - D), hz + 0.0100f}, 0.004f, 0.004f);
    for (int t = 0; t < d.throws; ++t) {
        const float x = d.throwX(t) + sg;
        const Vec3 fi = d.inFlange + Vec3{x, 0, 0}, fe = d.exFlange + Vec3{x, 0, 0};
        f.capsule(Sdf::Add, {x, D + 0.022f, -0.022f}, fi - d.inDir * 0.010f, 0.0240f, 0.0262f, 0.008f);
        f.cyl(Sdf::Add, fi - d.inDir * 0.0080f, fi, 0.0300f, 0.001f, 0.003f);
        f.capsule(Sdf::Add, {x, D + 0.018f, 0.022f}, fe - d.exDir * 0.010f, 0.0215f, 0.0235f, 0.008f);
        f.box(Sdf::Add, Xform{{1, 0, 0}, normalize(cross(d.exDir, {1, 0, 0})), d.exDir, fe - d.exDir * 0.0050f}, {0.0345f, 0.0215f, 0.0050f}, 0.004f, 0.004f);
    }
    f.half(Sdf::And, {0, -1, 0}, -D).half(Sdf::And, {0, 1, 0}, top).half(Sdf::And, {1, 0, 0}, H).half(Sdf::And, {-1, 0, 0}, -(x0 - 0.0120f));
    // Open box for the valve gear; the gear and chain chamber runs right through
    f.box(Sdf::Sub, translate(0, D + 0.0540f + 0.030f, zc), {H - 0.0060f, 0.030f, hz}, 0.004f).finish(kCastAlu);
    f.box(Sdf::Sub, translate(0.5f * (-H + 0.0010f + x0 - 0.0060f), D + 0.060f, zc), {0.5f * (-H - x0 + 0.0060f) - 0.0005f, 0.080f, hz + 0.0040f}, 0.003f).finish(kCastAlu);
    for (int t = 0; t < d.throws; ++t) {
        const float x = d.throwX(t) + sg;
        const Vec3 o{x, 0, 0};
        f.cyl(Sdf::Add, {x, D + 0.040f, 0.002f}, {x, top + 0.0f, 0.002f}, 0.0115f, 0.001f, 0.003f);                 // plug tower
        for (int k = 0; k < 4; ++k) { const Datums::Valve v = d.valve(k); f.cyl(Sdf::Sub, o + v.seat + v.axis * 0.0500f, o + v.seat + v.axis * 0.0900f, 0.0110f); }
        f.begin();                                                                                               // shallow pent roof
        f.cyl(Sdf::Add, {x, D - 0.02f, 0}, {x, D + 0.03f, 0}, rb - 0.0008f);
        f.half(Sdf::And, I.axis, dot(I.axis, I.seat)).finish(kMachined);
        f.half(Sdf::And, E.axis, dot(E.axis, E.seat)).finish(kMachined);
        f.end(Sdf::Sub, 0.0012f);
        const Vec3 mi{x, D + 0.0300f, -0.0390f}, me{x, D + 0.0265f, 0.0430f};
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
        for (int q = -1; q < 2; q += 2) f.capsule(Sdf::Sub, {x + float(q) * 0.0320f, D + 0.0150f, -0.006f}, {x + float(q) * 0.0320f, D + 0.0150f, 0.018f}, 0.0052f, 0.0052f).finish(kCastAlu);      // coolant
    }
    for (int j = 0; j <= d.throws; ++j) {                                                                         // three bearings for each camshaft
        const float x = clampf(d.mainX(j) + sg, -H + d.camEnd, H - d.camEnd);
        for (const Vec3& cam : {I.cam, E.cam}) f.box(Sdf::Add, translate(x, 0.5f * (D + 0.050f + top), cam.z), {0.0072f, 0.5f * (top - D - 0.050f), 0.0190f}, 0.002f, 0.003f);
    }
    for (int j = 0; j <= d.throws; ++j) for (int q = -1; q < 2; q += 2) f.cyl(Sdf::Sub, {boltX(d, 0, j), D - 0.01f, float(q) * (rb + 0.0078f)}, {boltX(d, 0, j), D + 0.060f, float(q) * (rb + 0.0078f)}, 0.0046f);
    return meshSdf(f, {0.0019f, 0.00010f});
}

Mesh capsMesh(const Datums& d, int b) {                     // three aluminium bearing caps on every camshaft
    Sdf f(kCastAlu, kMachined);
    const Xform k = d.bankMirror(b);
    const float top = d.deck + d.railU;
    Mesh bolts;
    for (int j = 0; j <= d.throws; ++j) for (int e = 0; e < 2; ++e) {
        const Vec3 cam = d.valve(e ? 2 : 0).cam;
        const float x = clampf(d.mainX(j) + (b ? -0.5f : 0.5f) * d.stag, -d.half + d.camEnd, d.half - d.camEnd);
        f.box(Sdf::Add, translate(x, top + 0.0040f, cam.z), {0.0070f, 0.0040f, 0.0215f}, 0.0015f);
        f.cyl(Sdf::Add, {x - 0.0070f, cam.y, cam.z}, {x + 0.0070f, cam.y, cam.z}, 0.0165f, 0.001f, 0.003f);
        for (int q = -1; q < 2; q += 2) bolts.append(capScrew(0.0052f).paint(kSteel), k * translate(x, top + 0.0080f, cam.z + float(q) * 0.0175f));
    }
    f.half(Sdf::And, {0, -1, 0}, -(top + 0.0004f));
    for (int e = 0; e < 2; ++e) { const Vec3 cam = d.valve(e ? 2 : 0).cam; f.cyl(Sdf::Sub, {-d.half - 0.02f, cam.y, cam.z}, {d.half + 0.02f, cam.y, cam.z}, 0.0114f); }
    Mesh m = meshSdf(f, {0.0015f, 0.00008f}).transformed(k);
    if (k.det() < 0) for (size_t t = 0; t + 2 < m.i.size(); t += 3) std::swap(m.i[t + 1], m.i[t + 2]);
    m.append(bolts);
    return m;
}

Mesh coverMesh(const Datums& d) {                           // magnesium, over both camshafts, wider and higher where the gears are
    Sdf f(kMagnesium, kMachined);
    const float H = d.half, y0 = d.deck + d.railU + 0.0008f, sg = 0.5f * d.stag, xg = d.rearX - 0.0240f;
    const Vec3 I = d.valve(0).cam, E = d.valve(2).cam;
    const float z0 = d.valve(0).pivot.z - 0.0145f, z1 = d.valve(2).pivot.z + 0.0145f, zc = 0.5f * (z0 + z1), hz = 0.5f * (z1 - z0), R = 0.0345f, Rg = 0.0580f;
    f.box(Sdf::Add, translate(0.5f * (xg + H), y0 + 0.0035f, zc), {0.5f * (H - xg), 0.0035f, hz + 0.0040f}, 0.0015f);
    const auto shape = [&](Sdf::Mode m, float in, Mat mat) {
        f.begin();
        for (const Vec3& cam : {I, E}) {
            f.capsule(Sdf::Add, {-H + 0.020f, cam.y, cam.z}, {H - 0.034f, cam.y, cam.z}, R - in, R - in, 0.006f).finish(mat);
            f.cyl(Sdf::Add, {xg + in, cam.y, cam.z}, {-H + 0.0020f - 0.5f * in, cam.y, cam.z}, Rg - in, 0.004f, 0.006f).finish(mat);
        }
        f.box(Sdf::Add, translate(0.5f * (-H + H - 0.010f), 0.5f * (y0 - 0.01f + I.y + 0.0140f - in), zc), {H - 0.0100f - in, 0.5f * (I.y + 0.0140f - in - y0 + 0.01f), 0.5f * (E.z - I.z)}, 0.004f, 0.008f).finish(mat);
        f.box(Sdf::Add, translate(0.5f * (xg - H), I.y + 0.5f * (Rg - 0.010f) - 0.5f * in, zc), {0.5f * (-H - xg) - in, 0.5f * (Rg - 0.010f) - 0.5f * in, 0.5f * (E.z - I.z)}, 0.004f, 0.004f).finish(mat);
        f.end(m, m == Sdf::Add ? 0.003f : 0.0f).finish(mat);
    };
    shape(Sdf::Add, 0, kMagnesium);
    for (const Vec3& cam : {I, E}) f.capsule(Sdf::Add, {-H + 0.026f, cam.y + R - 0.0010f, cam.z}, {H - 0.044f, cam.y + R - 0.0010f, cam.z}, 0.0030f, 0.0030f, 0.005f);
    f.half(Sdf::And, {0, -1, 0}, -y0);
    shape(Sdf::Sub, 0.0034f, kCastAlu);
    for (int t = 0; t < d.throws; ++t) {
        const float x = d.throwX(t) + sg;
        f.cyl(Sdf::Add, {x, y0, 0.002f}, {x, I.y + 0.0200f, 0.002f}, 0.0145f, 0.001f, 0.003f);
        f.cyl(Sdf::Sub, {x, y0 - 0.01f, 0.002f}, {x, I.y + 0.04f, 0.002f}, 0.0100f);
    }
    f.half(Sdf::And, {0, -1, 0}, -y0).half(Sdf::And, {0, 0, 1}, z1 + 0.0040f).half(Sdf::And, {0, 0, -1}, -(z0 - 0.0040f));
    return meshSdf(f, {0.0017f, 0.00009f});
}

// Side covers: a shell over chain shaft and shaft ends. b = 1: left, with the alternator; 0: right, with the primary gears
Mesh sideMesh(const Datums& d, const V4rLines& l, int b) {
    Sdf f(kMagnesium, kMachined);
    const float s = l.away(b), x0 = l.end(b) + s * 0.0245f;
    const Vec3 cam = d.bankMirror(b).point(d.valve(V4rLines::chainDrives(b, 1) ? 2 : 0).cam), t = normalize(Vec3{0, cam.y, cam.z});
    const auto X = [&](float a, float c) { return std::pair<float, float>{std::min(x0 + s * a, x0 + s * c), std::max(x0 + s * a, x0 + s * c)}; };
    const auto disc = [&](Sdf::Mode m, Vec3 p, float r, float a, float c, float rn, float k) -> Sdf& { const auto x = X(a, c); return f.cyl(m, {x.first, p.y, p.z}, {x.second, p.y, p.z}, r, rn, k); };
    const auto plate = [&](Sdf::Mode m, float u0, float u1, float w, float a, float c, float k) -> Sdf& { const auto x = X(a, c); return f.box(m, Xform{{1, 0, 0}, t, cross(Vec3{1, 0, 0}, t), Vec3{0.5f * (x.first + x.second), 0, 0} + t * (0.5f * (u0 + u1))}, {0.5f * (x.second - x.first), 0.5f * (u1 - u0), w}, 0.002f, k); };
    plate(Sdf::Add, 0, 0.1600f, 0.0440f, 0, 0.0070f, 0);
    if (b) {                                                // alternator cover
        disc(Sdf::Add, {}, 0.0640f, 0, 0.0520f, 0.008f, 0.008f);
        disc(Sdf::Add, {}, 0.0420f, 0.0480f, 0.0550f, 0.003f, 0.004f);
        for (int k = 0; k < 6; ++k) { const float g = 2 * kPiF * float(k) / 6 + 0.4f; const auto x = X(0.004f, 0.050f); f.capsule(Sdf::Add, {x.first, 0.0640f * std::cos(g), 0.0640f * std::sin(g)}, {x.second - 0.004f, 0.0640f * std::cos(g), 0.0640f * std::sin(g)}, 0.0050f, 0.0050f, 0.005f); }
        disc(Sdf::Sub, {}, 0.0600f, -0.02f, 0.0478f, 0.004f, 0).finish(kCastAlu);
    } else {                                                // cover of the primary gears; the dry clutch sits outside it
        const auto x = X(0, 0.0225f);
        const float r1 = 0.0440f, r2 = 0.0480f, r3 = 0.0700f, xm = 0.5f * (x.first + x.second), hx = 0.5f * (x.second - x.first);
        const auto body = [&](Sdf::Mode m, float in, float dx, float k) {
            const auto web = [&](Vec3 p, Vec3 q, float r) { const Vec3 u = normalize(q - p), c = (p + q) * 0.5f; f.box(m, Xform{{1, 0, 0}, u, cross(Vec3{1, 0, 0}, u), {xm + dx, c.y, c.z}}, {hx, 0.5f * length(q - p), r - in}, 0.004f, k); };
            for (const auto& q : {std::pair<Vec3, float>{{}, r1}, {l.idler, r2}, {l.clutch, r3}}) f.cyl(m, {x.first + dx, q.first.y, q.first.z}, {x.second + dx, q.first.y, q.first.z}, q.second - in, 0.004f, k);
            web({}, l.idler, r1); web(l.idler, l.clutch, r2);
        };
        body(Sdf::Add, 0, 0, 0.006f);
        disc(Sdf::Add, l.clutch, 0.0330f, 0.0200f, 0.0280f, 0.003f, 0.005f);
        disc(Sdf::Add, {}, 0.0250f, 0.0200f, 0.0262f, 0.003f, 0.004f);
        body(Sdf::Sub, 0.0040f, 0.0040f, 0.0f); f.finish(kCastAlu);
        disc(Sdf::Sub, l.clutch, 0.0175f, -0.02f, 0.05f, 0, 0);
    }
    plate(Sdf::Sub, 0.0400f, 0.1700f, 0.0385f, -0.01f, 0.0036f, 0).finish(kCastAlu);
    f.half(Sdf::And, {-s, 0, 0}, -s * x0);
    return meshSdf(f, {0.0020f, 0.00011f});
}

}  // namespace

void buildV4rBlock(BuildContext& c) {
    const Datums& d = c.d;
    const EngineSpec& s = c.s;
    const V4rLines l(d);
    Assembly& a = c.a;
    const float H = d.half, D = d.deck, rb = 0.5f * d.B, liner = 0.0640f;
    Mesh upper, lower, sump, head, cover, side[2];
    {
        std::thread t[] = {std::thread([&] { upper = upperMesh(d, l); }), std::thread([&] { lower = lowerMesh(d, l); sump = sumpMesh(d, l); }), std::thread([&] { head = headMesh(d, s); }), std::thread([&] { cover = coverMesh(d); }), std::thread([&] { side[0] = sideMesh(d, l, 0); side[1] = sideMesh(d, l, 1); })};
        for (auto& q : t) q.join();
    }
    for (Mesh* m : {&upper, &lower, &sump, &head, &cover, &side[0], &side[1]}) flatten(*m);
    upper.bind(kFieldLump, alongBank(d, lump::kBlock));
    lower.bind(kFieldLump, channel(lump::kOilReturn)); sump.bind(kFieldLump, channel(lump::kOilTank));
    a.part("upper crankcase", std::move(upper), gBlock, kClip | kCasing, cAlu);
    a.part("lower crankcase", std::move(lower), gBlock, kClip | kCasing, cAlu).explode = {0, -0.17f, 0};
    a.part("sump", std::move(sump), gBlock, kClip | kCasing, cAlu).explode = {0, -0.29f, 0};
    for (int b = 0; b < 2; ++b) { side[b].bind(kFieldLump, channel(lump::kOilGallery)); a.part(b ? "alternator cover" : "primary cover", std::move(side[b]), gFront, kClip | kCasing, cCover).explode = {l.away(b) * 0.24f, 0, 0}; }

    Mesh core;
    for (int b = 0; b < 2; ++b) {
        const Xform k = d.bankMirror(b);
        // The rear head is the front one turned round: its chain is on the other side
        const Xform kh = b ? k * rotY(kPiF) * scale({1, 1, -1}) : k;
        const Vec3 up = k.Y;
        const auto place = [&](const Mesh& m) { Mesh q = m.transformed(kh); return q; };
        Mesh h = place(head);
        h.bind(kFieldLump, alongBank(d, lump::kHead));
        a.part(b ? "rear cylinder head" : "front cylinder head", std::move(h), gHeads, kClip | kCasing, cHead).explode = up * 0.16f;
        Mesh cv = place(cover);
        cv.bind(kFieldLump, channel(lump::kOilGallery));
        a.part(b ? "rear cam cover" : "front cam cover", std::move(cv), gCovers, kClip | kCasing, cCover).explode = up * 0.36f;
        a.part("camshaft caps", capsMesh(d, b), gValvetrain, kClipCross, cAlu).explode = up * 0.30f;

        Mesh liners, guides, plugs, coils;
        for (int t = 0; t < d.throws; ++t) {
            const int i = 2 * t + b;
            const Xform q = d.cyl(i);
            Mesh ln = tube(rb + 0.0020f, rb, D - liner - 0.0005f, 72, 0.0005f).paint(kSteel);
            ln.bind(kFieldLump, channel(lump::kLiner + i * 2));
            liners.append(ln, q * translate(0, liner, 0));
            for (int v = 0; v < 4; ++v) {
                const Datums::Valve w = d.valve(v);
                guides.append(lathe({{0.0026f, 0}, {0.0044f, 0}, {0.0044f, 0.0300f}, {0.0026f, 0.0300f}}, 18).paint(kBrass), q * alignY(w.seat + w.axis * 0.0195f, w.axis));
                const float rv = 0.5f * float(v < 2 ? s.intake.dia : s.exhaust.dia);
                guides.append(lathe({{rv * 0.86f, 0.0005f}, {rv * 0.985f, 0.0005f}, {rv * 1.045f, 0.0020f}, {rv * 1.045f, 0.0060f}, {rv * 0.86f, 0.0060f}}, 36).paint(kSteel), q * alignY(w.seat, w.axis));
            }
            plugs.append(lathe({{0, 0}, {0.0018f, 0}, {0.0018f, 0.002f}, {0.0047f, 0.002f}, {0.0047f, 0.022f}, {0.0074f, 0.023f}, {0.0074f, 0.029f}, {0.0043f, 0.031f}, {0.0040f, 0.052f}, {0, 0.052f}}, 20).paint(kSteel), q * translate(0, D + 0.0050f, 0.002f));
            const float y = D + 0.0400f, tall = d.valve(0).cam.y + 0.0205f - y;
            Mesh cl = lathe({{0, 0}, {0.0078f, 0}, {0.0080f, tall}, {0.0140f, tall + 0.0010f}, {0.0140f, tall + 0.0060f}, {0, tall + 0.0060f}}, 24).paint(kRubber);
            cl.append(box({0.0150f, 0.0075f, 0.0120f}, 0.003f).paint(kPlastic), translate(0.0020f, tall + 0.0125f, 0));
            cl.append(box({0.0070f, 0.0050f, 0.0065f}, 0.0015f).paint(kPlastic), translate(0.0220f, tall + 0.0130f, 0));
            coils.append(cl, q * translate(0, y, 0.002f));
            core.append(lathe({{0, 0}, {0.0130f, 0}, {0.0130f, 0.0028f}, {0.0116f, 0.0028f}, {0.0108f, 0.0010f}, {0, 0.0010f}}, 32).paint(kSteel), q * alignY({0, 0.122f, rb + 0.0128f}, {0, 0, 1}));
        }
        a.part("cylinder liners", std::move(liners), gBlock, kClip | kCasing, cSteel);
        a.part("valve guides and seats", std::move(guides), gHeads, kClip, cSteel).explode = up * 0.16f;
        a.part("spark plugs", std::move(plugs), gHeads, kClipCross, cSteel).explode = up * 0.16f;
        a.part("ignition coils", std::move(coils), gCovers, kClipCross, cResin).explode = up * 0.48f;
        const float w = rb + 0.0170f;
        std::vector<Vec2> o = {{-H, -w}, {H, -w}, {H, w}, {-H, w}};
        std::vector<std::vector<Vec2>> holes;
        for (int t = 0; t < d.throws; ++t) holes.push_back([&] { std::vector<Vec2> r; for (int j = 0; j < 48; ++j) { const float g = 2 * kPiF * float(j) / 48; r.push_back({d.cylX(2 * t + b) + (rb + 0.0008f) * std::cos(g), (rb + 0.0008f) * std::sin(g)}); } return r; }());
        const Vec3 zz = cross(Vec3{1, 0, 0}, k.Y);
        a.part("head gasket", extrude(o, 0.0007f, 0, holes).paint(kCopper).transformed(Xform{{1, 0, 0}, -zz, k.Y, k.Y * (D - 0.0003f)}), gHeads, kClip | kCasing, cSteel).explode = up * 0.080f;
        Mesh bolts;
        const float z0 = d.valve(0).pivot.z - 0.0145f, z1 = d.valve(2).pivot.z + 0.0145f;
        for (int j = 0; j < 4; ++j) for (int q = 0; q < 2; ++q) bolts.append(hexBolt(0.0050f).paint(kSteel), k * translate(mixf(-H + 0.012f, H - 0.012f, float(j) / 3.0f), D + d.railU + 0.0078f, q ? z1 - 0.0010f : z0 + 0.0010f));
        a.part("cover bolts", std::move(bolts), gCovers, kClip | kCasing, cSteel).explode = up * 0.40f;
    }
    a.part("core plugs", std::move(core), gBlock, kClip | kCasing, cSteel);
    Mesh bb, sb;
    for (int j = 0; j < 6; ++j) for (float z : {0.0540f, -0.1330f}) bb.append(hexBolt(0.0058f).paint(kSteel), alignY({mixf(-H + 0.014f, H - 0.014f, float(j) / 5.0f), l.sumpTop - 0.0088f, z}, {0, -1, 0}));
    a.part("sump bolts", std::move(bb), gBlock, kClip | kCasing, cSteel).explode = {0, -0.34f, 0};
    for (int b = 0; b < 2; ++b) {
        const Vec3 cam = d.bankMirror(b).point(d.valve(V4rLines::chainDrives(b, 1) ? 2 : 0).cam), t = normalize(Vec3{0, cam.y, cam.z}), n = cross(Vec3{1, 0, 0}, t);
        for (float u : {0.075f, 0.112f, 0.149f}) for (int q = -1; q < 2; q += 2) sb.append(capScrew(0.0050f).paint(kSteel), alignY(Vec3{l.end(b) + l.away(b) * 0.0316f, 0, 0} + t * u + n * (float(q) * 0.0400f), {l.away(b), 0, 0}));
    }
    a.part("side cover bolts", std::move(sb), gFront, kClip | kCasing, cSteel).explode = {0, 0, 0};
}

}  // namespace geo
