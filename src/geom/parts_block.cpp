// Castings: cylinder block, lower crankcase, cylinder heads, cam covers, timing cover, liners, gaskets, fasteners.
#include "assembly.h"
#include <thread>
#include "../render/renderer.h"

namespace geo {

using gfx::kCasing;
using gfx::kClip;
using gfx::kClipCross;

// Interpolated lumped-temperature channel along the engine for a part of bank b.
static std::function<float(const Vertex&)> alongBank(const Datums& d, int base) {
    return [&d, base](const Vertex& v) {
        const int b = v.p.z < 0 ? 1 : 0;
        const float t = clampf(2.0f - (v.p.x - (b ? -0.5f : 0.5f) * d.stag) / d.pitch, 0.0f, 3.999f);
        return float(base + b * 8) + t;
    };
}

static Mesh blockMesh(const Datums& d) {
    Sdf f(kCastAlu, kMachined);
    const float H = d.half, rb = 0.5f * d.B, x0 = -H, x1 = H;
    // Crankcase tunnel and the two cylinder banks, blended with generous casting radii
    f.cyl(Sdf::Add, {x0, 0, 0}, {x1, 0, 0}, 0.098f, 0.004f);
    for (int b = 0; b < 2; ++b) {
        const Xform k = d.bankMirror(b), up = {{1, 0, 0}, k.Y, cross(Vec3{1, 0, 0}, k.Y), {}};
        const float uc = 0.5f * (0.052f + d.deck), uh = 0.5f * (d.deck - 0.052f);
        f.box(Sdf::Add, up * translate(0, uc, 0), {H, uh, rb + 0.0165f}, 0.007f, 0.030f);
        // Head-bolt columns between the bores stand proud of the wall
        for (int j = 0; j <= d.throws; ++j)
            for (int q = -1; q < 2; q += 2) {
                const float x = clampf(d.cylX(b) + d.pitch * 0.5f - float(j) * d.pitch, -H + 0.010f, H - 0.010f);
                f.capsule(Sdf::Add, k.point({x, 0.085f, float(q) * (rb + 0.0115f)}), k.point({x, d.deck, float(q) * (rb + 0.0115f)}), 0.0095f, 0.0105f, 0.007f);
            }
        // Longitudinal rib and core plugs on the outer wall
        f.capsule(Sdf::Add, k.point({x0 + 0.01f, 0.098f, rb + 0.017f}), k.point({x1 - 0.01f, 0.098f, rb + 0.017f}), 0.0045f, 0.0045f, 0.006f);
        f.capsule(Sdf::Add, k.point({x0 + 0.01f, d.deck - 0.010f, rb + 0.0165f}), k.point({x1 - 0.01f, d.deck - 0.010f, rb + 0.0165f}), 0.006f, 0.006f, 0.005f);
        for (int t = 0; t < d.throws; ++t) f.cyl(Sdf::Add, k.point({d.cylX(2 * t + b), 0.150f, rb + 0.008f}), k.point({d.cylX(2 * t + b), 0.150f, rb + 0.0215f}), 0.0205f, 0.0015f, 0.004f);
    }
    // Main bulkhead ribs on the outside of the skirt, pan rail, engine mounts, bell-housing flange
    for (int j = 0; j <= d.throws; ++j) {
        const float x = clampf((2.5f - float(j)) * d.pitch, -H + 0.006f, H - 0.006f);
        f.begin().torus(Sdf::Add, alignY({x, 0, 0}, {1, 0, 0}), 0.100f, 0.0055f).half(Sdf::And, {0, 1, 0}, 0.075f).end(Sdf::Add, 0.006f);
    }
    f.box(Sdf::Add, translate(0, 0.004f, 0), {H, 0.009f, 0.121f}, 0.002f, 0.010f);
    for (int q = -1; q < 2; q += 2) {
        f.box(Sdf::Add, translate(0.045f, 0.040f, float(q) * 0.114f), {0.046f, 0.030f, 0.013f}, 0.004f, 0.012f);
        for (int i = -1; i < 2; i += 2) f.cyl(Sdf::Sub, {0.045f + float(i) * 0.030f, 0.040f, float(q) * 0.105f}, {0.045f + float(i) * 0.030f, 0.040f, float(q) * 0.13f}, 0.0052f);
    }
    f.begin();
    f.cyl(Sdf::Add, {-H - 0.012f, 0.012f, 0}, {-H + 0.006f, 0.012f, 0}, 0.166f, 0.002f);
    f.cyl(Sdf::Sub, {-H - 0.05f, 0, 0}, {-H + 0.05f, 0, 0}, 0.060f);
    f.half(Sdf::And, {0, -1, 0}, 0.0045f);
    f.end(Sdf::Add, 0.010f);
    // Valley floor carries the oil cooler and breather chamber
    f.box(Sdf::Add, translate(0, 0.142f, 0), {H - 0.004f, 0.012f, 0.058f}, 0.004f, 0.018f);
    // Oil gallery along the valley
    f.capsule(Sdf::Add, {x0 + 0.005f, 0.112f, 0}, {x1 - 0.005f, 0.112f, 0}, 0.013f, 0.013f, 0.012f);

    // --- Everything machined or cored away ---
    f.half(Sdf::And, {0, -1, 0}, 0.004f);                                         // pan rail joint at y = -0.004
    for (int b = 0; b < 2; ++b) { const Xform k = d.bankMirror(b); f.half(Sdf::And, k.Y, d.deck); }
    f.half(Sdf::And, {1, 0, 0}, H).half(Sdf::And, {-1, 0, 0}, H + 0.012f);
    for (int t = 0; t < d.throws; ++t) {                                             // crank bays between the main bulkheads
        const float x = float(2 - t) * d.pitch;
        f.cyl(Sdf::Sub, {x - 0.5f * d.pitch + 0.0105f, 0, 0}, {x + 0.5f * d.pitch - 0.0105f, 0, 0}, 0.0865f, 0.004f).finish(kCastAlu);
    }
    f.cyl(Sdf::Sub, {-H - 0.03f, 0, 0}, {H + 0.02f, 0, 0}, 0.0315f);                // main bearing line bore
    f.cyl(Sdf::Sub, {-H - 0.03f, 0.112f, 0}, {H + 0.02f, 0.112f, 0}, 0.0065f);
    for (int i = 0; i < d.cylinders; ++i) {
        const Xform k = d.cyl(i);
        f.cyl(Sdf::Sub, k.point({0, 0.020f, 0}), k.point({0, d.deck + 0.02f, 0}), rb + 0.0025f);       // liner bore
    }
    for (int b = 0; b < 2; ++b) {                                                    // water jackets around siamesed bores
        const Xform k = d.bankMirror(b);
        f.begin();
        for (int t = 0; t < d.throws; ++t) f.cyl(Sdf::Add, k.point({d.cylX(2 * t + b), 0.100f, 0}), k.point({d.cylX(2 * t + b), d.deck - 0.009f, 0}), rb + 0.0118f, 0.003f, 0.002f).finish(kCastAlu);
        for (int t = 0; t < d.throws; ++t) f.cyl(Sdf::Sub, k.point({d.cylX(2 * t + b), 0.05f, 0}), k.point({d.cylX(2 * t + b), d.deck + 0.02f, 0}), rb + 0.0062f).finish(kCastAlu);
        f.end(Sdf::Sub).finish(kCastAlu);
        for (int j = 0; j <= d.throws; ++j)
            for (int q = -1; q < 2; q += 2) {
                const float x = clampf(d.cylX(b) + d.pitch * 0.5f - float(j) * d.pitch, -H + 0.010f, H - 0.010f);
                f.cyl(Sdf::Sub, k.point({x, d.deck - 0.055f, float(q) * (rb + 0.0115f)}), k.point({x, d.deck + 0.01f, float(q) * (rb + 0.0115f)}), 0.0052f);
            }
        for (int t = 0; t < d.throws; ++t) f.cyl(Sdf::Sub, k.point({d.cylX(2 * t + b), 0.150f, rb + 0.0185f}), k.point({d.cylX(2 * t + b), 0.150f, rb + 0.03f}), 0.0165f, 0.001f).finish(kMachined);
    }
    return meshSdf(f, {0.0026f, 0.00020f, 28, 0.0007f});
}

static Mesh crankcaseMesh(const Datums& d) {   // structural lower crankcase with a shallow dry-sump floor
    Sdf f(kCastAlu, kMachined);
    const float H = d.half;
    f.cyl(Sdf::Add, {-H, 0, 0}, {H, 0, 0}, 0.099f, 0.004f);
    f.box(Sdf::Add, translate(0, -0.012f, 0), {H, 0.010f, 0.121f}, 0.002f, 0.010f);
    f.box(Sdf::Add, translate(0, -0.078f, 0), {H - 0.004f, 0.030f, 0.066f}, 0.010f, 0.022f);
    for (int j = 0; j <= d.throws; ++j) {
        const float x = clampf((2.5f - float(j)) * d.pitch, -H + 0.006f, H - 0.006f);
        f.begin().torus(Sdf::Add, alignY({x, 0, 0}, {1, 0, 0}), 0.101f, 0.006f).half(Sdf::And, {0, 1, 0}, -0.012f).end(Sdf::Add, 0.006f);
    }
    for (int q = -1; q < 2; q += 2) f.capsule(Sdf::Add, {-H + 0.012f, -0.060f, float(q) * 0.086f}, {H - 0.012f, -0.060f, float(q) * 0.086f}, 0.0045f, 0.0045f, 0.006f);
    // Scavenge gallery with one pick-up per crank bay
    f.capsule(Sdf::Add, {-H + 0.02f, -0.094f, 0.050f}, {H - 0.012f, -0.094f, 0.050f}, 0.0165f, 0.0165f, 0.010f);
    f.begin();
    f.cyl(Sdf::Add, {-H - 0.012f, 0.012f, 0}, {-H + 0.006f, 0.012f, 0}, 0.166f, 0.002f);
    f.cyl(Sdf::Sub, {-H - 0.05f, 0, 0}, {-H + 0.05f, 0, 0}, 0.060f);
    f.half(Sdf::And, {0, 1, 0}, -0.0045f);
    f.end(Sdf::Add, 0.010f);
    f.half(Sdf::And, {0, 1, 0}, -0.0045f).half(Sdf::And, {0, -1, 0}, 0.1195f);
    f.half(Sdf::And, {1, 0, 0}, H).half(Sdf::And, {-1, 0, 0}, H + 0.012f);
    for (int t = 0; t < d.throws; ++t) {
        const float x = float(2 - t) * d.pitch;
        f.cyl(Sdf::Sub, {x - 0.5f * d.pitch + 0.0125f, 0, 0}, {x + 0.5f * d.pitch - 0.0125f, 0, 0}, 0.0868f, 0.004f).finish(kCastAlu);
    }
    f.cyl(Sdf::Sub, {-H - 0.03f, 0, 0}, {H + 0.02f, 0, 0}, 0.0315f);
    f.cyl(Sdf::Sub, {-H - 0.03f, -0.094f, 0.050f}, {H + 0.02f, -0.094f, 0.050f}, 0.0105f);
    for (int k = -2; k < 3; ++k) for (int q = -1; q < 2; q += 2) f.box(Sdf::Sub, translate(float(k) * d.pitch, -0.1235f, float(q) * 0.026f), {0.036f, 0.0085f, 0.019f}, 0.003f).finish(kCastAlu);
    return meshSdf(f, {0.0026f, 0.00013f});
}

static Mesh headMesh(const Datums& d) {   // right-hand head in bank coordinates; the left one is its mirror image
    Sdf f(kCastAlu, kMachined);
    const float H = d.half, D = d.deck, top = D + d.railU, rb = 0.5f * d.B, sg = 0.5f * d.stag;
    const float wi = d.inFlange.z, we = d.exFlange.z;
    const Datums::Valve I = d.valve(0), E = d.valve(2);
    // Deck slab, body and cam gallery
    f.box(Sdf::Add, translate(0, D + 0.040f, 0.5f * (wi + we)), {H, 0.040f, 0.5f * (we - wi) - 0.010f}, 0.005f);
    f.box(Sdf::Add, translate(0, D + 0.090f, 0.5f * (I.cam.z + E.cam.z)), {H, 0.024f, 0.5f * (E.cam.z - I.cam.z) + 0.034f}, 0.006f, 0.022f);
    f.box(Sdf::Add, translate(0, top - 0.005f, 0.5f * (I.cam.z + E.cam.z)), {H, 0.007f, 0.5f * (E.cam.z - I.cam.z) + 0.040f}, 0.002f, 0.004f);
    for (int t = 0; t < d.throws; ++t) {
        const float x = float(2 - t) * d.pitch + sg;
        const Vec3 fi = d.inFlange + Vec3{x, 0, 0}, fe = d.exFlange + Vec3{x, 0, 0};
        // Port bosses and flanges
        f.capsule(Sdf::Add, {x, D + 0.030f, -0.030f}, fi - d.inDir * 0.012f, 0.028f, 0.027f, 0.010f);
        f.box(Sdf::Add, Xform{{1, 0, 0}, normalize(cross(d.inDir, {1, 0, 0})), d.inDir, fi - d.inDir * 0.006f}, {0.0445f, 0.0275f, 0.006f}, 0.004f, 0.004f);
        f.capsule(Sdf::Add, {x, D + 0.028f, 0.030f}, fe - d.exDir * 0.012f, 0.027f, 0.029f, 0.012f);
        f.box(Sdf::Add, Xform{{1, 0, 0}, normalize(cross(d.exDir, {1, 0, 0})), d.exDir, fe - d.exDir * 0.006f}, {0.040f, 0.0265f, 0.006f}, 0.004f, 0.005f);
        // Cooling ribs between the exhaust ports
        f.capsule(Sdf::Add, {x - 0.5f * d.pitch, D + 0.006f, we - 0.014f}, {x - 0.5f * d.pitch, D + 0.074f, we - 0.012f}, 0.0045f, 0.0045f, 0.006f);
    }
    f.half(Sdf::And, {0, -1, 0}, -D).half(Sdf::And, {0, 1, 0}, top).half(Sdf::And, {1, 0, 0}, H).half(Sdf::And, {-1, 0, 0}, H);
    // Cam gallery: open box above the spring seats
    f.box(Sdf::Sub, translate(0, D + 0.108f, 0.5f * (I.cam.z + E.cam.z)), {H - 0.007f, 0.030f, 0.5f * (E.cam.z - I.cam.z) + 0.030f}, 0.005f).finish(kCastAlu);
    for (int t = 0; t < d.throws; ++t) {
        const float x = float(2 - t) * d.pitch + sg;
        const Vec3 o{x, 0, 0};
        // Plug tower, added back into the gallery
        f.cyl(Sdf::Add, {x, D + 0.060f, 0.002f}, {x, top, 0.002f}, 0.0165f, 0.001f, 0.004f);
        for (int k = 0; k < 4; ++k) {
            const Datums::Valve v = d.valve(k);

            f.cyl(Sdf::Sub, o + v.seat + v.axis * 0.0575f, o + v.seat + v.axis * 0.112f, 0.0158f);          // spring pocket
        }
        // Pent-roof chamber: bore outline capped by two inclined planes
        f.begin();
        f.cyl(Sdf::Add, {x, D - 0.02f, 0}, {x, D + 0.03f, 0}, rb - 0.0010f);
        f.half(Sdf::And, I.axis, dot(I.axis, I.seat)).finish(kMachined);
        f.half(Sdf::And, E.axis, dot(E.axis, E.seat)).finish(kMachined);
        f.end(Sdf::Sub, 0.0015f);
        // Ports: one throat per valve, joining into a single runner
        const Vec3 mi{x, D + 0.0345f, -0.046f}, me{x, D + 0.034f, 0.046f};
        for (int k = 0; k < 4; ++k) {
            const Datums::Valve v = d.valve(k);
            const bool in = k < 2;
            const float rv = (in ? 0.5f * 0.036f : 0.5f * 0.0305f) * d.B / 0.088f, rp = rv * 0.88f;
            const Vec3 s0 = o + v.seat;
            f.duct(Sdf::Sub, {s0 - v.axis * 0.004f, s0 + v.axis * 0.004f, s0 + v.axis * 0.018f + Vec3{0, 0, in ? -0.004f : 0.006f}, lerp(s0 + v.axis * 0.026f, in ? mi : me, 0.55f), in ? mi : me},
                   {rv * 0.94f, rp, rp, rp * 0.98f, in ? 0.0195f : 0.0180f}, 0.003f);
        }
        f.duct(Sdf::Sub, {mi, o + d.inFlange - d.inDir * 0.012f, o + d.inFlange + d.inDir * 0.01f}, {0.0195f, 0.0215f, 0.0218f}, 0.004f);
        f.duct(Sdf::Sub, {me, o + d.exFlange - d.exDir * 0.012f, o + d.exFlange + d.exDir * 0.01f}, {0.0180f, 0.0200f, 0.0205f}, 0.004f);
        // Guides are pressed in afterwards; drill for them, the plug and its well
        for (int k = 0; k < 4; ++k) { const Datums::Valve v = d.valve(k); f.cyl(Sdf::Sub, o + v.seat + v.axis * 0.02f, o + v.seat + v.axis * 0.07f, 0.0049f); }
        f.cyl(Sdf::Sub, {x, D + 0.004f, 0.002f}, {x, D + 0.036f, 0.002f}, 0.0060f);
        f.cyl(Sdf::Sub, {x, D + 0.030f, 0.002f}, {x, top + 0.01f, 0.002f}, 0.0122f);
        // Coolant space over the chamber, either side of the plug
        for (int q = -1; q < 2; q += 2) f.capsule(Sdf::Sub, {x + float(q) * 0.034f, D + 0.018f, -0.006f}, {x + float(q) * 0.034f, D + 0.018f, 0.020f}, 0.0065f, 0.0065f).finish(kCastAlu);
        f.capsule(Sdf::Sub, {x - 0.032f, D + 0.0265f, 0.026f}, {x + 0.032f, D + 0.0265f, 0.026f}, 0.0042f, 0.0042f).finish(kCastAlu);
    }
    // Cam journals: bearing webs with bored saddles
    for (int j = 0; j <= d.throws; ++j) {
        const float x = clampf((2.5f - float(j)) * d.pitch + sg, -H + 0.011f, H - 0.011f);
        for (const Vec3& cam : {I.cam, E.cam}) f.box(Sdf::Add, translate(x, D + 0.092f, cam.z), {0.0085f, 0.021f, 0.022f}, 0.002f, 0.003f);
    }
    for (const Vec3& cam : {I.cam, E.cam}) f.cyl(Sdf::Sub, {-H - 0.02f, cam.y, cam.z}, {H + 0.02f, cam.y, cam.z}, 0.0142f);
    f.half(Sdf::And, {0, 1, 0}, top);
    for (int j = 0; j <= d.throws; ++j) for (int q = -1; q < 2; q += 2) {
        const float x = clampf((2.5f - float(j)) * d.pitch + sg, -H + 0.010f, H - 0.010f);
        f.cyl(Sdf::Sub, {x, D + 0.004f, float(q) * (rb + 0.0115f)}, {x, D + 0.09f, float(q) * (rb + 0.0115f)}, 0.0055f);
    }
    return meshSdf(f, {0.0022f, 0.00011f});
}

static Mesh coverMesh(const Datums& d) {   // cam cover: two barrel roofs joined by a coil valley
    Sdf f(kMagnesium, kMachined);
    const float H = d.half, D = d.deck, y0 = D + d.railU + 0.0008f, sg = 0.5f * d.stag;
    const Vec3 I = d.valve(0).cam, E = d.valve(2).cam;
    const float zc = 0.5f * (I.z + E.z), hw = 0.5f * (E.z - I.z);
    f.box(Sdf::Add, translate(0, y0 + 0.004f, zc), {H, 0.004f, hw + 0.040f}, 0.0015f);
    for (const Vec3& cam : {I, E}) {
        f.capsule(Sdf::Add, {-H + 0.034f, cam.y + 0.002f, cam.z}, {H - 0.034f, cam.y + 0.002f, cam.z}, 0.0330f, 0.0330f, 0.006f);
        for (int k = -9; k <= 9; ++k) f.torus(Sdf::Add, alignY({float(k) * 0.0215f, cam.y + 0.002f, cam.z}, {1, 0, 0}), 0.0318f, 0.0032f, 0.0030f);   // cooling ribs across each barrel
    }
    f.box(Sdf::Add, translate(0, y0 + 0.015f, zc), {H - 0.016f, 0.014f, hw}, 0.005f, 0.010f);
    f.half(Sdf::And, {0, -1, 0}, -y0);
    // Inside
    f.begin();
    for (const Vec3& cam : {I, E}) f.capsule(Sdf::Add, {-H + 0.036f, cam.y + 0.002f, cam.z}, {H - 0.036f, cam.y + 0.002f, cam.z}, 0.0292f, 0.0292f, 0.004f);
    f.box(Sdf::Add, translate(0, y0 + 0.008f, zc), {H - 0.022f, 0.0165f, hw - 0.006f}, 0.004f, 0.004f);
    f.end(Sdf::Sub).finish(kCastAlu);
    for (int t = 0; t < d.throws; ++t) {
        const float x = float(2 - t) * d.pitch + sg;
        f.cyl(Sdf::Add, {x, y0, 0.002f}, {x, y0 + 0.032f, 0.002f}, 0.0205f, 0.0015f, 0.004f);
        f.cyl(Sdf::Sub, {x, y0 - 0.01f, 0.002f}, {x, y0 + 0.05f, 0.002f}, 0.0126f);
        f.box(Sdf::Sub, translate(x + 0.5f * d.pitch, y0 + 0.031f, zc), {0.020f, 0.0045f, hw * 0.40f}, 0.003f).finish(kMagnesium);
    }
    f.half(Sdf::And, {1, 0, 0}, H).half(Sdf::And, {-1, 0, 0}, H);
    return meshSdf(f, {0.0017f, 0.00009f});
}

constexpr float kFrontDepth = 0.051f;

static Mesh frontCoverMesh(const Datums& d) {   // timing cover: a shell stretched over the chain run
    Sdf f(kCastAlu, kMachined);
    const float x0 = d.frontX, dep = kFrontDepth;
    const Datums::Valve I = d.valve(0), E = d.valve(2);
    const Xform al = rotY(kPiF / 2);           // prism local z -> world x
    (void)al;
    auto disc = [&](Vec3 p, float r, float rn, float k) { f.cyl(Sdf::Add, {x0, p.y, p.z}, {x0 + dep, p.y, p.z}, r, rn, k); };
    auto bar = [&](Vec3 a, Vec3 b, float r, float k) {
        const Vec3 m = (a + b) * 0.5f, t = normalize(b - a);
        f.box(Sdf::Add, Xform{{1, 0, 0}, t, cross(Vec3{1, 0, 0}, t), {x0 + dep * 0.5f, m.y, m.z}}, {dep * 0.5f, 0.5f * length(b - a), r}, 0.005f, k);
    };
    disc({0, 0, 0}, 0.092f, 0.006f, 0);
    for (int b = 0; b < 2; ++b) {
        const Xform k = d.bankMirror(b);
        const Vec3 ci = k.point(I.cam), ce = k.point(E.cam);
        disc(ci, 0.0725f, 0.006f, 0.02f); disc(ce, 0.0725f, 0.006f, 0.02f);
        bar({0, 0, 0}, ci, 0.056f, 0.02f); bar({0, 0, 0}, ce, 0.056f, 0.02f); bar(ci, ce, 0.0725f, 0.010f);
    }
    f.box(Sdf::Add, translate(x0 + dep * 0.5f, -0.050f, 0), {dep * 0.5f, 0.055f, 0.100f}, 0.006f, 0.02f);
    // Stiffening ribs and the phaser domes
    for (int b = 0; b < 2; ++b) {
        const Xform k = d.bankMirror(b);
        for (const Vec3& cam : {I.cam, E.cam}) {
            const Vec3 q = k.point(cam);
            f.cyl(Sdf::Add, {x0 + dep - 0.004f, q.y, q.z}, {x0 + dep + 0.004f, q.y, q.z}, 0.046f, 0.0025f, 0.004f);
            f.capsule(Sdf::Add, {x0 + dep, 0.10f * (q.y > 0 ? 0.6f : 1.0f), q.z * 0.25f}, {x0 + dep, q.y * 0.86f, q.z * 0.86f}, 0.0038f, 0.0038f, 0.006f);
        }
    }
    f.cyl(Sdf::Add, {x0 + dep - 0.004f, 0, 0}, {x0 + dep + 0.007f, 0, 0}, 0.044f, 0.003f, 0.006f);
    f.half(Sdf::And, {-1, 0, 0}, -x0);
    // Hollow
    f.begin();
    auto disc2 = [&](Vec3 p, float r, float k) { f.cyl(Sdf::Add, {x0 - 0.02f, p.y, p.z}, {x0 + dep - 0.005f, p.y, p.z}, r, 0.004f, k); };
    disc2({0, 0, 0}, 0.085f, 0);
    for (int b = 0; b < 2; ++b) {
        const Xform k = d.bankMirror(b);
        const Vec3 ci = k.point(I.cam), ce = k.point(E.cam);
        disc2(ci, 0.0668f, 0.015f); disc2(ce, 0.0668f, 0.015f);
        for (const Vec3& e : {ci, ce}) { const Vec3 m = e * 0.5f, t = normalize(Vec3{0, e.y, e.z}); f.box(Sdf::Add, Xform{{1, 0, 0}, t, cross(Vec3{1, 0, 0}, t), {x0 + dep * 0.5f - 0.0125f, m.y, m.z}}, {dep * 0.5f + 0.0075f, 0.5f * length(Vec3{0, e.y, e.z}), 0.050f}, 0.003f, 0.015f); }
    }
    f.end(Sdf::Sub).finish(kCastAlu);
    f.cyl(Sdf::Sub, {x0 - 0.02f, 0, 0}, {x0 + 0.08f, 0, 0}, 0.024f);
    return meshSdf(f, {0.0026f, 0.00013f});
}

void buildBlock(BuildContext& c) {
    const Datums& d = c.d;
    Assembly& a = c.a;
    Mesh block, sump, head, cover, front;
    {
        std::thread t[] = {std::thread([&] { block = blockMesh(d); }), std::thread([&] { sump = crankcaseMesh(d); }), std::thread([&] { head = headMesh(d); }), std::thread([&] { cover = coverMesh(d); }), std::thread([&] { front = frontCoverMesh(d); })};
        for (auto& q : t) q.join();
    }
    block.bind(kFieldLump, alongBank(d, lump::kBlock));
    sump.bind(kFieldLump, [](const Vertex&) { return float(lump::kOilReturn); });
    front.bind(kFieldLump, [](const Vertex&) { return float(lump::kOilGallery); });
    a.part("cylinder block", std::move(block), gBlock, kClip | kCasing, cAlu);
    a.part("lower crankcase", std::move(sump), gBlock, kClip | kCasing, cAlu).explode = {0, -0.26f, 0};
    a.part("timing cover", std::move(front), gFront, kClip | kCasing, cAlu).explode = {0.34f, 0, 0};
    const float H = d.half, D = d.deck, rb = 0.5f * d.B, sg = 0.5f * d.stag;
    for (int b = 0; b < 2; ++b) {
        const Xform k = d.bankMirror(b);
        // Mirror about x as well, so the bank stagger lands on the correct side for the left head
        const Xform km = b ? k * translate(-d.stag, 0, 0) : k;
        const Vec3 up = k.Y;
        Mesh h = head.transformed(km);
        h.bind(kFieldLump, alongBank(d, lump::kHead));
        a.part(b ? "left cylinder head" : "right cylinder head", std::move(h), gHeads, kClip | kCasing, cHead).explode = up * 0.17f;
        Mesh cv = cover.transformed(km);
        cv.bind(kFieldLump, [](const Vertex&) { return float(lump::kOilGallery); });
        a.part(b ? "left cam cover" : "right cam cover", std::move(cv), gCovers, kClip | kCasing, cCover).explode = up * 0.37f;

        Mesh liners, gasket, guides, bolts, coils, plugs;
        for (int t = 0; t < d.throws; ++t) {
            const Xform q = d.cyl(2 * t + b);
            Mesh l = tube(rb + 0.0025f, rb, D - 0.074f, 72, 0.0006f).paint(kSteel);
            l.bind(kFieldLump, [t, b](const Vertex&) { return float(lump::kLiner + (2 * t + b) * 2); });
            liners.append(l, q * translate(0, 0.0735f, 0));
            for (int v = 0; v < 4; ++v) {
                const Datums::Valve w = d.valve(v);
                guides.append(lathe({{0.0029f, 0}, {0.0049f, 0}, {0.0049f, 0.040f}, {0.0062f, 0.0405f}, {0.0062f, 0.047f}, {0.0029f, 0.047f}}, 18).paint(kBrass), q * alignY(w.seat + w.axis * 0.0225f, w.axis));
                const float rv = float(v < 2 ? c.s.intake.dia : c.s.exhaust.dia) * 0.5f;
                guides.append(lathe({{rv * 0.86f, 0.0005f}, {rv * 0.985f, 0.0005f}, {rv * 1.045f, 0.0020f}, {rv * 1.045f, 0.0070f}, {rv * 0.86f, 0.0070f}}, 36).paint(kSteel), q * alignY(w.seat, w.axis));
            }
            // Spark plug, coil on plug with its connector
            Mesh pl = lathe({{0, 0}, {0.0022f, 0}, {0.0022f, 0.002f}, {0.0056f, 0.002f}, {0.0056f, 0.026f}, {0.0088f, 0.027f}, {0.0088f, 0.034f}, {0.0052f, 0.036f}, {0.0048f, 0.058f}, {0, 0.058f}}, 20).paint(kSteel);
            plugs.append(pl, q * translate(0, D + 0.0065f, 0.002f));
            Mesh cl = lathe({{0, 0}, {0.0098f, 0}, {0.0102f, 0.070f}, {0.0165f, 0.076f}, {0.0165f, 0.080f}, {0, 0.080f}}, 24).paint(kRubber);
            cl.append(box({0.0170f, 0.0095f, 0.0245f}, 0.003f).paint(kPlastic), translate(0, 0.0890f, 0.006f));
            cl.append(box({0.0085f, 0.0065f, 0.0105f}, 0.0015f).paint(kPlastic), translate(0, 0.0905f, 0.037f));
            cl.append(capScrew(0.0055f).paint(kSteel), translate(0, 0.0985f, -0.0105f));
            coils.append(cl, q * translate(0, D + 0.062f, 0.002f));
        }
        a.part("cylinder liners", std::move(liners), gBlock, kClip | kCasing, cSteel);
        a.part("valve guides and seats", std::move(guides), gHeads, kClip, cSteel).explode = up * 0.17f;
        a.part("spark plugs", std::move(plugs), gHeads, kClipCross, cSteel).explode = up * 0.17f;
        a.part("ignition coils", std::move(coils), gCovers, kClipCross, cResin).explode = up * 0.52f;
        // Multi-layer steel head gasket
        std::vector<Vec2> o = {{-H, -rb - 0.0165f}, {H, -rb - 0.0165f}, {H, rb + 0.0165f}, {-H, rb + 0.0165f}};
        std::vector<std::vector<Vec2>> holes;
        for (int t = 0; t < d.throws; ++t) { std::vector<Vec2> r; for (int j = 0; j < 48; ++j) { const float q = 2 * kPiF * float(j) / 48; r.push_back({d.cylX(2 * t + b) + (rb + 0.0008f) * std::cos(q), (rb + 0.0008f) * std::sin(q)}); } holes.push_back(r); }
        gasket = extrude(o, 0.0008f, 0, holes).paint(kCopper);
        a.part("head gasket", gasket.transformed(Xform{{1, 0, 0}, k.Z, k.Y * (dot(cross(Vec3{1, 0, 0}, k.Z), k.Y) > 0 ? 1.0f : -1.0f), k.Y * (D - 0.0004f)}), gHeads, kClip | kCasing, cSteel).explode = up * 0.085f;
        // Cover perimeter bolts
        const Vec3 I = d.valve(0).cam, E = d.valve(2).cam;
        for (int j = 0; j < 7; ++j) for (int q = 0; q < 2; ++q) {
            const float x = mixf(-H + 0.012f, H - 0.012f, float(j) / 6.0f), z = q ? E.z + 0.0355f : I.z - 0.0355f;
            bolts.append(hexBolt(0.0058f).paint(kSteel), k * translate(x, D + d.railU + 0.0085f, z));
        }
        a.part("cover bolts", std::move(bolts), gCovers, kClip | kCasing, cSteel).explode = up * 0.42f;
        (void)sg;
    }
    // Pan-rail bolts, bell-housing bolts, timing-cover bolts
    Mesh pb, fb;
    for (int j = 0; j < 9; ++j) for (int q = -1; q < 2; q += 2)
        pb.append(hexBolt(0.0075f).paint(kSteel), alignY({mixf(-H + 0.018f, H - 0.018f, float(j) / 8.0f), -0.0225f, float(q) * 0.1135f}, {0, -1, 0}));
    a.part("crankcase bolts", std::move(pb), gBlock, kClip | kCasing, cSteel).explode = {0, -0.32f, 0};
    const float fx = d.frontX + kFrontDepth;
    for (int b = 0; b < 2; ++b) {
        const Xform k = d.bankMirror(b);
        for (const Vec3& cam : {d.valve(0).cam, d.valve(2).cam}) {
            const Vec3 q = k.point(cam);
            for (int j = 0; j < 5; ++j) { const float t = 2 * kPiF * float(j) / 5 + 0.3f; fb.append(hexBolt(0.0055f).paint(kSteel), alignY({fx - 0.002f, q.y + 0.0625f * std::cos(t), q.z + 0.0625f * std::sin(t)}, {1, 0, 0})); }
        }
    }
    for (int j = 0; j < 6; ++j) { const float t = kPiF * (1.0f + float(j) / 5.0f); fb.append(hexBolt(0.0065f).paint(kSteel), alignY({fx - 0.002f, -0.030f + 0.066f * std::sin(t), 0.088f * std::cos(t)}, {1, 0, 0})); }
    a.part("timing cover bolts", std::move(fb), gFront, kClip | kCasing, cSteel).explode = {0.40f, 0, 0};
}

}  // namespace geo
