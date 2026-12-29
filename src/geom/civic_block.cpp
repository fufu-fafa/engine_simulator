// K24 castings: cylinder block, bedplate, oil pan, cylinder head, cover and chain case, with liners, gasket and fasteners.
// The crank runs along X with the timing chain at +X; the intake side is -Z, the front of the car, the exhaust side +Z.
#include "assembly.h"
#include <thread>
#include "../render/renderer.h"

namespace geo {

using gfx::kCasing;
using gfx::kClip;
using gfx::kClipCross;

namespace {

constexpr float kSplit = 0.0620f;        // the bedplate ends and the oil pan begins this far below the crank
constexpr float kCaseDepth = 0.0460f;    // of the chain case
constexpr float kBay = 0.0900f;          // radius the cranks, rods and counterweights need

// Cross-sections are drawn as (z, y) and run along the crank
const Xform kAlongCrank{{0, 0, 1}, {0, 1, 0}, {-1, 0, 0}, {}};

std::function<float(const Vertex&)> alongEngine(const Datums& d, int base) {
    return [&d, base](const Vertex& v) { return float(base) + clampf(d.mid - v.p.x / d.pitch, 0.0f, float(d.throws) - 1.001f); };
}

float boltX(const Datums& d, int j) { return clampf(d.mainX(j), -d.half + 0.010f, d.half - 0.010f); }

// Everything the head and its cover share
struct HeadLines {
    float D, rail, coverTop, channel, H, x1;      // deck, cover joint, top of the cover, floor of the plug channel, ends
    Datums::Valve I, E;
    explicit HeadLines(const Datums& d) : D(d.deck), rail(d.deck + d.railU), coverTop(0), channel(0), H(d.half), x1(d.frontX + kCaseDepth), I(d.valve(0)), E(d.valve(2)) {
        coverTop = I.cam.y + 0.0405f; channel = coverTop - 0.0120f;
    }
};

Mesh blockMesh(const Datums& d) {
    Sdf f(kCastAlu, kMachined);
    const float H = d.half, D = d.deck, rb = 0.5f * d.B, w = rb + 0.0175f, zb = rb + 0.0115f;
    f.box(Sdf::Add, translate(0, 0.5f * (0.050f + D), 0), {H, 0.5f * (D - 0.050f), w}, 0.006f);
    f.prism(Sdf::Add, kAlongCrank, {{-0.104f, -0.01f}, {0.104f, -0.01f}, {0.104f, 0.036f}, {w - 0.002f, 0.104f}, {-w + 0.002f, 0.104f}, {-0.104f, 0.036f}}, H, 0.004f, 0.012f);
    f.box(Sdf::Add, translate(0, 0.005f, 0), {H, 0.0060f, 0.1115f}, 0.002f, 0.008f);                                  // rail to the bedplate
    f.box(Sdf::Add, translate(0, D - 0.006f, 0), {H, 0.006f, w + 0.0045f}, 0.002f, 0.006f);                           // rail to the head
    for (int q = -1; q < 2; q += 2) {
        const float s = float(q);
        for (int j = 0; j <= d.throws; ++j) {                                                                         // head-bolt columns, running out into the crankcase ribs
            const float x = boltX(d, j);
            f.capsule(Sdf::Add, {x, 0.070f, s * zb}, {x, D, s * zb}, 0.0095f, 0.0105f, 0.007f);
            f.capsule(Sdf::Add, {x, 0.108f, s * (w + 0.001f)}, {x, 0.012f, s * 0.1055f}, 0.0050f, 0.0060f, 0.006f);
        }
        f.capsule(Sdf::Add, {-H + 0.012f, 0.112f, s * (w + 0.0005f)}, {H - 0.012f, 0.112f, s * (w + 0.0005f)}, 0.0045f, 0.0045f, 0.006f);
        for (int t = 0; t < d.throws; ++t) {                                                                          // core plugs
            f.cyl(Sdf::Add, {d.throwX(t), 0.158f, s * (w - 0.010f)}, {d.throwX(t), 0.158f, s * (w + 0.0045f)}, 0.0200f, 0.0015f, 0.004f);
            f.capsule(Sdf::Add, {d.throwX(t) - 0.036f, 0.030f, s * 0.1040f}, {d.throwX(t) + 0.036f, 0.088f, s * 0.0705f}, 0.0036f, 0.0036f, 0.006f);      // diagonal ribs on the crankcase
        }
    }
    // Oil filter pad on the exhaust side, water pump housing on the intake side, both next to the chain; mount bosses
    f.cyl(Sdf::Add, {0.132f, 0.030f, 0.080f}, {0.132f, 0.030f, 0.1230f}, 0.0370f, 0.002f, 0.016f);
    f.box(Sdf::Add, translate(0.150f, 0.098f, -0.082f), {0.040f, 0.036f, 0.024f}, 0.010f, 0.016f);
    f.box(Sdf::Add, translate(0.145f, 0.176f, w + 0.008f), {0.034f, 0.022f, 0.011f}, 0.004f, 0.010f);
    for (int i = -1; i < 2; i += 2) f.cyl(Sdf::Sub, {0.145f + float(i) * 0.020f, 0.176f, w - 0.004f}, {0.145f + float(i) * 0.020f, 0.176f, w + 0.03f}, 0.0052f);
    f.capsule(Sdf::Add, {-H + 0.004f, 0.070f, w + 0.006f}, {H - 0.004f, 0.070f, w + 0.006f}, 0.0115f, 0.0115f, 0.012f);      // main oil gallery
    f.begin();                                                                                                       // flange to the gearbox
    f.cyl(Sdf::Add, {-H - 0.012f, 0.004f, 0}, {-H + 0.006f, 0.004f, 0}, 0.158f, 0.002f);
    f.cyl(Sdf::Sub, {-H - 0.05f, 0, 0}, {-H + 0.05f, 0, 0}, 0.060f);
    f.half(Sdf::And, {0, -1, 0}, 0.0f);
    f.end(Sdf::Add, 0.010f);
    // --- Cut and cored ---
    f.half(Sdf::And, {0, -1, 0}, -0.0004f).half(Sdf::And, {0, 1, 0}, D).half(Sdf::And, {1, 0, 0}, H).half(Sdf::And, {-1, 0, 0}, H + 0.012f);
    for (int t = 0; t < d.throws; ++t) {
        const float x = d.throwX(t);
        f.cyl(Sdf::Sub, {x - 0.5f * d.pitch + 0.0105f, 0, 0}, {x + 0.5f * d.pitch - 0.0105f, 0, 0}, kBay, 0.004f).finish(kCastAlu);
    }
    f.cyl(Sdf::Sub, {-H - 0.03f, 0, 0}, {H + 0.02f, 0, 0}, 0.0298f);                                                  // main bearing line bore
    f.cyl(Sdf::Sub, {-H - 0.03f, 0.070f, w + 0.006f}, {H + 0.02f, 0.070f, w + 0.006f}, 0.0062f);
    for (int t = 0; t < d.throws; ++t) f.cyl(Sdf::Sub, {d.throwX(t), 0.020f, 0}, {d.throwX(t), D + 0.02f, 0}, rb + 0.0025f);
    f.begin();                                                                                                       // water jacket: open at the deck, as on every K engine
    for (int t = 0; t < d.throws; ++t) f.cyl(Sdf::Add, {d.throwX(t), 0.116f, 0}, {d.throwX(t), D + 0.02f, 0}, rb + 0.0120f, 0.003f, 0.002f).finish(kCastAlu);
    for (int t = 0; t < d.throws; ++t) f.cyl(Sdf::Sub, {d.throwX(t), 0.05f, 0}, {d.throwX(t), D + 0.04f, 0}, rb + 0.0066f).finish(kCastAlu);
    f.end(Sdf::Sub).finish(kCastAlu);
    for (int q = -1; q < 2; q += 2) {
        for (int j = 0; j <= d.throws; ++j) f.cyl(Sdf::Sub, {boltX(d, j), D - 0.055f, float(q) * zb}, {boltX(d, j), D + 0.01f, float(q) * zb}, 0.0054f);
        for (int t = 0; t < d.throws; ++t) f.cyl(Sdf::Sub, {d.throwX(t), 0.158f, float(q) * (w + 0.0015f)}, {d.throwX(t), 0.158f, float(q) * (w + 0.02f)}, 0.0160f, 0.001f);
    }
    return meshSdf(f, {0.0024f, 0.00012f, 28, 0.0010f});
}

Mesh bedplateMesh(const Datums& d) {   // carries the lower halves of all main bearings in one piece
    Sdf f(kCastAlu, kMachined);
    const float H = d.half;
    f.box(Sdf::Add, translate(0, -0.5f * kSplit, 0), {H, 0.5f * kSplit, 0.1035f}, 0.003f);
    f.box(Sdf::Add, translate(0, -0.006f, 0), {H, 0.0060f, 0.1115f}, 0.002f, 0.008f);
    f.box(Sdf::Add, translate(0, -kSplit + 0.005f, 0), {H, 0.0050f, 0.1115f}, 0.002f, 0.008f);
    for (int q = -1; q < 2; q += 2) for (int j = 0; j <= d.throws; ++j) f.capsule(Sdf::Add, {boltX(d, j), -0.006f, float(q) * 0.1050f}, {boltX(d, j), -kSplit + 0.004f, float(q) * 0.1050f}, 0.0065f, 0.0065f, 0.005f);
    f.begin();
    f.cyl(Sdf::Add, {-H - 0.012f, 0.004f, 0}, {-H + 0.006f, 0.004f, 0}, 0.158f, 0.002f);
    f.cyl(Sdf::Sub, {-H - 0.05f, 0, 0}, {-H + 0.05f, 0, 0}, 0.060f);
    f.half(Sdf::And, {0, 1, 0}, 0.0f);
    f.end(Sdf::Add, 0.010f);
    f.half(Sdf::And, {0, 1, 0}, -0.0004f).half(Sdf::And, {0, -1, 0}, kSplit).half(Sdf::And, {1, 0, 0}, H).half(Sdf::And, {-1, 0, 0}, H + 0.012f);
    for (int t = 0; t < d.throws; ++t) {
        const float x = d.throwX(t);
        f.cyl(Sdf::Sub, {x - 0.5f * d.pitch + 0.0125f, 0, 0}, {x + 0.5f * d.pitch - 0.0125f, 0, 0}, kBay + 0.003f, 0.004f).finish(kCastAlu);
    }
    f.cyl(Sdf::Sub, {-H - 0.03f, 0, 0}, {H + 0.02f, 0, 0}, 0.0298f);
    return meshSdf(f, {0.0026f, 0.00015f});
}

Mesh panMesh(const Datums& d) {   // wet sump: a tray under the crank with a deep, finned pocket that holds the oil
    Sdf f(kCastAlu, kMachined);
    const float H = d.half, y0 = -kSplit - 0.0008f, xs = -0.055f, tray = 0.036f, deep = 0.112f;
    f.box(Sdf::Add, translate(0, y0 - 0.005f, 0), {H, 0.0050f, 0.1115f}, 0.002f);
    f.box(Sdf::Add, translate(0, y0 - 0.5f * tray, 0), {H - 0.004f, 0.5f * tray, 0.098f}, 0.010f, 0.006f);
    f.box(Sdf::Add, translate(xs, y0 - 0.5f * deep, 0), {0.112f, 0.5f * deep, 0.092f}, 0.016f, 0.020f);
    for (int k = -5; k <= 5; ++k) f.box(Sdf::Add, translate(xs + float(k) * 0.0185f, y0 - deep + 0.002f, 0), {0.0024f, 0.0075f, 0.070f}, 0.0015f, 0.003f);
    f.cyl(Sdf::Add, {xs + 0.070f, y0 - deep + 0.022f, 0.086f}, {xs + 0.070f, y0 - deep + 0.022f, 0.099f}, 0.0150f, 0.001f, 0.005f);      // drain plug boss
    f.half(Sdf::And, {0, 1, 0}, y0);
    f.box(Sdf::Sub, translate(0, y0 - 0.5f * tray + 0.010f, 0), {H - 0.0085f, 0.5f * tray + 0.0055f, 0.0935f}, 0.008f).finish(kCastAlu);
    f.box(Sdf::Sub, translate(xs, y0 - 0.5f * deep + 0.010f, 0), {0.1075f, 0.5f * deep + 0.0055f, 0.0875f}, 0.013f).finish(kCastAlu);
    Mesh m = meshSdf(f, {0.0025f, 0.00014f, 28, 0.0009f, false});
    m.append(hexBolt(0.0105f).paint(kSteel), alignY({xs + 0.070f, y0 - deep + 0.022f, 0.099f}, {0, 0, 1}));
    return m;
}

Mesh headMesh(const Datums& d, const EngineSpec& s) {
    Sdf f(kCastAlu, kMachined);
    const HeadLines h(d);
    const float H = d.half, D = d.deck, top = h.rail, rb = 0.5f * d.B, ri = 0.5f * float(s.runnerDia), re = 0.5f * float(s.primaryDia) * 0.95f;
    const float wi = d.inFlange.z, we = d.exFlange.z;
    f.prism(Sdf::Add, kAlongCrank, {{-0.0705f, D}, {0.0705f, D}, {we - 0.012f, D + 0.012f}, {we - 0.012f, D + 0.066f}, {0.0905f, D + 0.080f}, {0.0905f, top}, {-0.0905f, top}, {-0.0905f, D + 0.082f}, {wi + 0.012f, D + 0.068f}, {wi + 0.012f, D + 0.012f}}, H, 0.003f);
    f.box(Sdf::Add, translate(0, top - 0.005f, 0), {H, 0.0060f, 0.0935f}, 0.002f, 0.004f);
    // Machined faces for the manifolds run along all four ports, with bosses growing out of the casting behind them
    f.box(Sdf::Add, Xform{{1, 0, 0}, normalize(cross(d.inDir, {1, 0, 0})), d.inDir, d.inFlange - d.inDir * 0.007f}, {H - 0.022f, 0.0275f, 0.007f}, 0.004f, 0.006f);
    f.box(Sdf::Add, Xform{{1, 0, 0}, normalize(cross(d.exDir, {1, 0, 0})), d.exDir, d.exFlange - d.exDir * 0.007f}, {H - 0.022f, 0.0260f, 0.007f}, 0.004f, 0.006f);
    for (int t = 0; t < d.throws; ++t) {
        const float x = d.throwX(t);
        f.capsule(Sdf::Add, {x, D + 0.030f, -0.036f}, d.inFlange + Vec3{x, 0, 0} - d.inDir * 0.012f, 0.027f, 0.029f, 0.010f);
        f.capsule(Sdf::Add, {x, D + 0.027f, 0.036f}, d.exFlange + Vec3{x, 0, 0} - d.exDir * 0.012f, 0.026f, 0.028f, 0.010f);
    }
    for (int j = 1; j < d.throws; ++j) for (int q = -1; q < 2; q += 2) f.capsule(Sdf::Add, {d.mainX(j), D + 0.008f, float(q) * 0.0685f}, {d.mainX(j), D + 0.090f, float(q) * 0.0860f}, 0.0042f, 0.0042f, 0.006f);
    f.half(Sdf::And, {0, -1, 0}, -D).half(Sdf::And, {0, 1, 0}, top).half(Sdf::And, {1, 0, 0}, H).half(Sdf::And, {-1, 0, 0}, H);
    // Open box for the valve gear, with pads for the cam holders
    f.box(Sdf::Sub, translate(0, D + 0.0665f + 0.030f, 0), {H - 0.0075f, 0.030f, 0.0610f}, 0.005f).finish(kCastAlu);
    f.box(Sdf::Sub, translate(0, D + 0.0850f + 0.030f, 0), {H - 0.0075f, 0.030f, 0.0850f}, 0.004f).finish(kCastAlu);
    for (int j = 0; j <= d.throws; ++j) f.box(Sdf::Add, translate(clampf(d.mainX(j), -H + d.camEnd, H - d.camEnd), D + 0.060f, 0), {0.0085f, 0.0080f, 0.070f}, 0.002f, 0.004f);
    for (int t = 0; t < d.throws; ++t) {
        const float x = d.throwX(t);
        const Vec3 o{x, 0, 0};
        f.cyl(Sdf::Add, {x, D + 0.055f, 0.002f}, {x, top - 0.002f, 0.002f}, 0.0158f, 0.001f, 0.004f);                       // plug tower
        for (int k = 0; k < 4; ++k) { const Datums::Valve v = d.valve(k); f.cyl(Sdf::Sub, o + v.seat + v.axis * 0.0575f, o + v.seat + v.axis * 0.112f, 0.0152f); }      // spring pocket
        f.begin();                                                                                                    // pent-roof chamber
        f.cyl(Sdf::Add, {x, D - 0.02f, 0}, {x, D + 0.04f, 0}, rb - 0.0010f);
        f.half(Sdf::And, h.I.axis, dot(h.I.axis, h.I.seat)).finish(kMachined);
        f.half(Sdf::And, h.E.axis, dot(h.E.axis, h.E.seat)).finish(kMachined);
        f.end(Sdf::Sub, 0.0015f);
        const Vec3 mi{x, D + 0.0350f, -0.0515f}, me{x, D + 0.0325f, 0.0520f};
        for (int k = 0; k < 4; ++k) {
            const Datums::Valve v = d.valve(k);
            const bool in = k < 2;
            const float rp = 0.5f * float(in ? s.intake.dia : s.exhaust.dia) * 0.88f;
            const Vec3 s0 = o + v.seat;
            f.duct(Sdf::Sub, {s0 - v.axis * 0.004f, s0 + v.axis * 0.004f, s0 + v.axis * 0.016f + Vec3{0, 0, in ? -0.002f : 0.002f}, lerp(s0 + v.axis * 0.022f, in ? mi : me, 0.55f), in ? mi : me},
                   {rp * 1.06f, rp, rp, rp * 0.98f, in ? 0.0200f : 0.0180f}, 0.003f);
        }
        f.duct(Sdf::Sub, {mi, o + d.inFlange - d.inDir * 0.012f, o + d.inFlange + d.inDir * 0.01f}, {0.0200f, ri - 0.0006f, ri}, 0.004f);
        f.duct(Sdf::Sub, {me, o + d.exFlange - d.exDir * 0.012f, o + d.exFlange + d.exDir * 0.01f}, {0.0180f, re - 0.0006f, re}, 0.004f);
        for (int k = 0; k < 4; ++k) { const Datums::Valve v = d.valve(k); f.cyl(Sdf::Sub, o + v.seat + v.axis * 0.02f, o + v.seat + v.axis * 0.07f, 0.0049f); }
        f.cyl(Sdf::Sub, {x, D + 0.008f, 0.002f}, {x, D + 0.044f, 0.002f}, 0.0060f);
        f.cyl(Sdf::Sub, {x, D + 0.0375f, 0.002f}, {x, top + 0.01f, 0.002f}, 0.0122f);
        for (int q = -1; q < 2; q += 2) f.capsule(Sdf::Sub, {x + float(q) * 0.0345f, D + 0.0200f, -0.008f}, {x + float(q) * 0.0345f, D + 0.0200f, 0.020f}, 0.0062f, 0.0062f).finish(kCastAlu);      // coolant
    }
    for (int j = 0; j <= d.throws; ++j) for (int q = -1; q < 2; q += 2) f.cyl(Sdf::Sub, {boltX(d, j), D - 0.01f, float(q) * (rb + 0.0115f)}, {boltX(d, j), D + 0.075f, float(q) * (rb + 0.0115f)}, 0.0056f);
    return meshSdf(f, {0.0022f, 0.00012f});
}

Mesh coverMesh(const Datums& d) {   // plain aluminium cover: a channel for the ignition coils between two flat roofs, higher over the sprockets
    Sdf f(kCastAlu, kMachined);
    const HeadLines h(d);
    const float y0 = h.rail + 0.0008f, H = h.H, ye = h.I.cam.y + 0.0600f, x0 = -H, xs = H - 0.006f, yb = y0 - 0.030f;      // yb: below the joint, so that only the top edges come out round
    f.box(Sdf::Add, translate(0.5f * (x0 + h.x1), y0 + 0.004f, 0), {0.5f * (h.x1 - x0), 0.0040f, 0.0935f}, 0.0015f);
    f.box(Sdf::Add, translate(0.5f * (x0 + h.x1), 0.5f * (yb + h.coverTop), 0.001f), {0.5f * (h.x1 - x0) - 0.003f, 0.5f * (h.coverTop - yb), 0.0885f}, 0.0100f, 0.003f);
    f.box(Sdf::Add, translate(0.5f * (xs + h.x1), 0.5f * (yb + ye), 0.0015f), {0.5f * (h.x1 - xs), 0.5f * (ye - yb), 0.1125f}, 0.0190f, 0.018f);                 // over the sprockets
    f.box(Sdf::Add, translate(-0.030f, h.coverTop, 0.0575f), {0.120f, 0.0050f, 0.0215f}, 0.0035f, 0.003f);                                      // raised panel over the exhaust cam
    f.box(Sdf::Sub, translate(-0.004f, h.channel + 0.020f, 0.002f), {H - 0.022f, 0.020f, 0.0250f}, 0.004f).finish(kCastAlu);
    f.cyl(Sdf::Add, {-0.030f, h.coverTop - 0.010f, -0.0530f}, {-0.030f, h.coverTop + 0.0070f, -0.0530f}, 0.0235f, 0.0015f, 0.004f);              // oil filler neck
    f.half(Sdf::And, {0, -1, 0}, -y0);
    // Inside
    f.begin();
    f.box(Sdf::Add, translate(0.5f * (x0 + h.x1), 0.5f * (yb + h.coverTop) - 0.002f, 0.001f), {0.5f * (h.x1 - x0) - 0.0070f, 0.5f * (h.coverTop - yb) - 0.0020f, 0.0845f}, 0.0065f);
    f.box(Sdf::Sub, translate(-0.004f, h.channel + 0.016f, 0.002f), {H - 0.018f, 0.020f, 0.0290f}, 0.004f);
    f.box(Sdf::Add, translate(0.5f * (xs + h.x1) + 0.0005f, 0.5f * (yb + ye) - 0.002f, 0.0015f), {0.5f * (h.x1 - xs) - 0.0045f, 0.5f * (ye - yb) - 0.0020f, 0.1080f}, 0.0150f);
    f.end(Sdf::Sub).finish(kCastAlu);
    for (int t = 0; t < d.throws; ++t) {
        const float x = d.throwX(t);
        f.cyl(Sdf::Add, {x, y0, 0.002f}, {x, h.channel + 0.0025f, 0.002f}, 0.0195f, 0.0015f, 0.003f);
        f.cyl(Sdf::Sub, {x, y0 - 0.01f, 0.002f}, {x, h.channel + 0.03f, 0.002f}, 0.0130f);
    }
    return meshSdf(f, {0.0019f, 0.00007f, 24, 0.0022f});
}

std::vector<Vec2> caseOutline(const Datums& d, float in) {      // chain case seen from the front, (z, y), counter-clockwise
    const float D = d.deck, top = d.deck + d.railU;
    return {{-0.1000f + in, -kSplit + in}, {0.1000f - in, -kSplit + in}, {0.1040f - in, 0.030f}, {0.0950f - in, 0.110f}, {0.1140f - in, D + 0.045f}, {0.1140f - in, top}, {-0.1110f + in, top}, {-0.1110f + in, D + 0.045f}, {-0.0920f + in, 0.110f}, {-0.1040f + in, 0.030f}};
}

Mesh caseMesh(const Datums& d) {
    Sdf f(kCastAlu, kMachined);
    const float x0 = d.frontX, x1 = x0 + kCaseDepth, D = d.deck, top = D + d.railU;
    Xform at = kAlongCrank; at.T.x = 0.5f * (x0 + x1);
    f.prism(Sdf::Add, at, caseOutline(d, 0), 0.5f * kCaseDepth, 0.0050f);
    // Ribs fanning out from the crank seal, boss of the seal, cover of the chain tensioner, valve of the cam phaser
    for (float z : {-0.082f, -0.045f, 0.0f, 0.045f, 0.082f}) f.capsule(Sdf::Add, {x1, 0.050f, z * 0.45f}, {x1, top - 0.030f, z}, 0.0034f, 0.0034f, 0.006f);
    for (float y : {0.115f, D + 0.020f}) f.capsule(Sdf::Add, {x1, y, -0.082f}, {x1, y, 0.084f}, 0.0030f, 0.0030f, 0.006f);
    f.cyl(Sdf::Add, {x1 - 0.004f, 0, 0}, {x1 + 0.0060f, 0, 0}, 0.0460f, 0.003f, 0.006f);
    f.box(Sdf::Add, translate(x1 + 0.001f, 0.158f, 0.0600f), {0.0050f, 0.0300f, 0.0210f}, 0.003f, 0.004f);
    f.cyl(Sdf::Add, {x1 - 0.004f, D + 0.062f, -0.062f}, {x1 + 0.0140f, D + 0.062f, -0.062f}, 0.0180f, 0.002f, 0.005f);
    f.half(Sdf::And, {-1, 0, 0}, -x0).half(Sdf::And, {0, 1, 0}, top);
    f.begin();
    Xform in = at; in.T.x -= 0.0110f;
    std::vector<Vec2> o = caseOutline(d, 0.0055f);
    for (Vec2& q : o) if (q.y > top - 0.001f) q.y = top + 0.02f;           // open towards the cover
    f.prism(Sdf::Add, in, o, 0.5f * kCaseDepth + 0.0060f, 0.004f);
    f.end(Sdf::Sub).finish(kCastAlu);
    f.cyl(Sdf::Sub, {x0 - 0.02f, 0, 0}, {x1 + 0.05f, 0, 0}, 0.0240f);
    return meshSdf(f, {0.0026f, 0.00014f});
}

}  // namespace

void buildCivicBlock(BuildContext& c) {
    const Datums& d = c.d;
    const EngineSpec& s = c.s;
    Assembly& a = c.a;
    const HeadLines h(d);
    const float H = d.half, D = d.deck, rb = 0.5f * d.B, liner = 0.0880f;
    Mesh block, bed, pan, head, cover, front;
    {
        std::thread t[] = {std::thread([&] { block = blockMesh(d); }), std::thread([&] { bed = bedplateMesh(d); pan = panMesh(d); }), std::thread([&] { head = headMesh(d, s); }),
                           std::thread([&] { cover = coverMesh(d); }), std::thread([&] { front = caseMesh(d); })};
        for (auto& q : t) q.join();
    }
    for (Mesh* m : {&block, &bed, &pan, &head, &cover, &front}) flatten(*m);
    const auto oil = [](int channel) { return [channel](const Vertex&) { return float(channel); }; };
    block.bind(kFieldLump, alongEngine(d, lump::kBlock));
    bed.bind(kFieldLump, oil(lump::kOilReturn)); pan.bind(kFieldLump, oil(lump::kOilTank));
    head.bind(kFieldLump, alongEngine(d, lump::kHead));
    cover.bind(kFieldLump, oil(lump::kOilGallery)); front.bind(kFieldLump, oil(lump::kOilGallery));
    a.part("cylinder block", std::move(block), gBlock, kClip | kCasing, cAlu);
    a.part("bedplate", std::move(bed), gBlock, kClip | kCasing, cAlu).explode = {0, -0.20f, 0};
    a.part("oil pan", std::move(pan), gBlock, kClip | kCasing, cAlu).explode = {0, -0.34f, 0};
    a.part("chain case", std::move(front), gFront, kClip | kCasing, cAlu).explode = {0.30f, 0, 0};
    a.part("cylinder head", std::move(head), gHeads, kClip | kCasing, cHead).explode = {0, 0.17f, 0};
    a.part("cam cover", std::move(cover), gCovers, kClip | kCasing, cCover).explode = {0, 0.40f, 0};

    Mesh liners, guides, plugs, coils;
    for (int i = 0; i < d.cylinders; ++i) {
        const Xform q = d.cyl(i);
        Mesh l = tube(rb + 0.0025f, rb, D - liner - 0.0005f, 72, 0.0006f).paint(kSteel);
        l.bind(kFieldLump, [i](const Vertex&) { return float(lump::kLiner + i * 2); });
        liners.append(l, q * translate(0, liner, 0));
        for (int v = 0; v < 4; ++v) {
            const Datums::Valve w = d.valve(v);
            guides.append(lathe({{0.0029f, 0}, {0.0049f, 0}, {0.0049f, 0.036f}, {0.0062f, 0.0365f}, {0.0062f, 0.043f}, {0.0029f, 0.043f}}, 18).paint(kBrass), q * alignY(w.seat + w.axis * 0.0225f, w.axis));
            const float rv = float(v < 2 ? s.intake.dia : s.exhaust.dia) * 0.5f;
            guides.append(lathe({{rv * 0.86f, 0.0005f}, {rv * 0.985f, 0.0005f}, {rv * 1.045f, 0.0020f}, {rv * 1.045f, 0.0070f}, {rv * 0.86f, 0.0070f}}, 36).paint(kSteel), q * alignY(w.seat, w.axis));
        }
        Mesh pl = lathe({{0, 0}, {0.0022f, 0}, {0.0022f, 0.002f}, {0.0056f, 0.002f}, {0.0056f, 0.026f}, {0.0088f, 0.027f}, {0.0088f, 0.034f}, {0.0052f, 0.036f}, {0.0048f, 0.058f}, {0, 0.058f}}, 20).paint(kSteel);
        plugs.append(pl, q * translate(0, D + d.roof - 0.0050f, 0.002f));
        // Coil on plug, its head bolted down in the channel
        const float y = D + d.roof + 0.0500f, tall = h.channel + 0.0040f - y;
        Mesh cl = lathe({{0, 0}, {0.0098f, 0}, {0.0102f, tall - 0.0120f}, {0.0165f, tall - 0.0050f}, {0.0165f, tall}, {0, tall}}, 24).paint(kRubber);
        cl.append(box({0.0225f, 0.0080f, 0.0170f}, 0.003f).paint(kPlastic), translate(0.0050f, tall + 0.0075f, 0));
        cl.append(box({0.0100f, 0.0060f, 0.0080f}, 0.0015f).paint(kPlastic), translate(0.0060f, tall + 0.0080f, -0.0240f));
        cl.append(capScrew(0.0055f).paint(kSteel), translate(0.0230f, tall + 0.0155f, 0));
        coils.append(cl, q * translate(0, y, 0.002f));
    }
    a.part("cylinder liners", std::move(liners), gBlock, kClip | kCasing, cSteel);
    a.part("valve guides and seats", std::move(guides), gHeads, kClip, cSteel).explode = {0, 0.17f, 0};
    a.part("spark plugs", std::move(plugs), gHeads, kClipCross, cSteel).explode = {0, 0.17f, 0};
    a.part("ignition coils", std::move(coils), gCovers, kClipCross, cResin).explode = {0, 0.55f, 0};
    {
        const float w = rb + 0.0210f;
        std::vector<Vec2> o = {{-H, -w}, {H, -w}, {H, w}, {-H, w}};
        std::vector<std::vector<Vec2>> holes;
        for (int t = 0; t < d.throws; ++t) { std::vector<Vec2> r; for (int j = 0; j < 48; ++j) { const float g = 2 * kPiF * float(j) / 48; r.push_back({d.throwX(t) + (rb + 0.0008f) * std::cos(g), (rb + 0.0008f) * std::sin(g)}); } holes.push_back(r); }
        a.part("head gasket", extrude(o, 0.0008f, 0, holes).paint(kCopper).transformed(Xform{{1, 0, 0}, {0, 0, -1}, {0, 1, 0}, {0, D - 0.0004f, 0}}), gHeads, kClip | kCasing, cSteel).explode = {0, 0.085f, 0};
    }

    Mesh core;                                                   // pressed-steel cups close the holes that the sand came out of
    for (int t = 0; t < d.throws; ++t) for (int q = -1; q < 2; q += 2) {
        const float w = rb + 0.0175f;
        core.append(lathe({{0, 0}, {0.0158f, 0}, {0.0158f, 0.0032f}, {0.0142f, 0.0032f}, {0.0132f, 0.0012f}, {0, 0.0010f}}, 36).paint(kSteel), alignY({d.throwX(t), 0.158f, float(q) * (w + 0.0008f)}, {0, 0, float(q)}));
    }
    a.part("core plugs", std::move(core), gBlock, kClip | kCasing, cSteel);

    // --- Fasteners and small fittings ---
    Mesh cb, bb, fb;
    for (float x : {-H + 0.016f, -0.020f, H - 0.030f}) for (float z : {-0.0640f, 0.0700f}) {        // cover bolts on rubber washers
        cb.append(cylinder(0.0105f, 0.0035f, 24, 0.0008f).paint(kRubber), translate(x, h.coverTop - 0.0010f, z));
        cb.append(hexBolt(0.0062f).paint(kSteel), translate(x, h.coverTop + 0.0024f, z));
    }
    a.part("cover bolts", std::move(cb), gCovers, kClip | kCasing, cSteel).explode = {0, 0.45f, 0};
    Mesh cap = lathe({{0, 0}, {0.0255f, 0}, {0.0262f, 0.0015f}, {0.0262f, 0.0105f}, {0.0235f, 0.0130f}, {0, 0.0130f}}, 40).paint(kPlastic);
    cap.append(box({0.0200f, 0.0045f, 0.0042f}, 0.0015f).paint(kPlastic), translate(0, 0.0160f, 0));
    a.part("oil filler cap", cap.transformed(translate(-0.030f, h.coverTop + 0.0072f, -0.0530f)), gCovers, kClip | kCasing, cResin).explode = {0, 0.50f, 0};
    for (int j = 0; j < 7; ++j) for (int q = -1; q < 2; q += 2) {
        const float x = mixf(-H + 0.016f, H - 0.014f, float(j) / 6.0f);
        bb.append(hexBolt(0.0070f).paint(kSteel), alignY({x, -kSplit - 0.0112f, float(q) * 0.1055f}, {0, -1, 0}));
        bb.append(hexBolt(0.0070f).paint(kSteel), alignY({x + 0.018f, 0.0112f, float(q) * 0.1070f}, {0, 1, 0}));
    }
    a.part("crankcase bolts", std::move(bb), gBlock, kClip | kCasing, cSteel).explode = {0, -0.27f, 0};
    const float fx = d.frontX + kCaseDepth;
    const std::vector<Vec2> o = caseOutline(d, 0.0075f);
    for (size_t k = 0; k < o.size(); ++k) {
        const Vec2 p = o[k], q = o[(k + 1) % o.size()];
        if (p.y > D + d.railU - 0.01f && q.y > D + d.railU - 0.01f) continue;
        const int n = std::max(1, int(length(q - p) / 0.052f));
        for (int j = 0; j < n; ++j) { const Vec2 w = p + (q - p) * ((float(j) + 0.5f) / float(n)); fb.append(hexBolt(0.0058f).paint(kSteel), alignY({fx - 0.0015f, w.y, w.x}, {1, 0, 0})); }
    }
    for (float y : {0.136f, 0.180f}) fb.append(hexBolt(0.0052f).paint(kSteel), alignY({fx + 0.0055f, y, 0.0600f + (y > 0.15f ? 0.012f : -0.012f)}, {1, 0, 0}));
    a.part("chain case bolts", std::move(fb), gFront, kClip | kCasing, cSteel).explode = {0.36f, 0, 0};
    {   // Oil-control valves: the one that feeds the cam phaser in the chain case, the VTEC spool at the gearbox end of the head
        Mesh m = lathe({{0, 0}, {0.0135f, 0}, {0.0140f, 0.0010f}, {0.0140f, 0.0220f}, {0.0115f, 0.0250f}, {0, 0.0250f}}, 28).paint(kPlastic).transformed(alignY({fx + 0.0135f, D + 0.062f, -0.062f}, {1, 0, 0}));
        const Vec3 v{-H - 0.002f, D + 0.056f, -0.052f};
        m.append(box({0.0120f, 0.0240f, 0.0190f}, 0.003f).paint(kCastAlu), translate(v + Vec3{-0.011f, 0, 0}));
        m.append(lathe({{0, 0}, {0.0125f, 0}, {0.0130f, 0.001f}, {0.0130f, 0.0340f}, {0.0100f, 0.0370f}, {0, 0.0370f}}, 28).paint(kDarkSteel), alignY(v + Vec3{-0.012f, 0.0220f, 0}, {0, 1, 0}));
        m.append(box({0.0085f, 0.0065f, 0.0100f}, 0.0015f).paint(kPlastic), translate(v + Vec3{-0.012f, 0.0420f, -0.0180f}));
        for (int q = -1; q < 2; q += 2) m.append(hexBolt(0.0052f).paint(kSteel), alignY(v + Vec3{-0.0225f, -0.0160f, float(q) * 0.0120f}, {-1, 0, 0}));
        a.part("oil control valves", std::move(m), gHeads, kClipCross, cSteel).explode = {0, 0.17f, 0};
    }
}

}  // namespace geo
