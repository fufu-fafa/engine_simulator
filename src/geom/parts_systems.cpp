// Cooling, lubrication, accessory drive, driveline and the display stand.
#include "fittings.h"
#include "../render/renderer.h"

namespace geo {

using gfx::kCasing;
using gfx::kClip;
using gfx::kClipCross;

void buildSystems(BuildContext& c) {
    const Datums& d = c.d;
    const v10::EngineSpec& s = c.s;
    const v10::Layout& L = c.lay;
    Assembly& a = c.a;
    const float fy = float(L.floorY);
    Mesh hoses, clamps, pipes, brackets;
    const auto along = [](int base, float s0, float s1, float f0, float f1) { return [=](const Vertex& v) { return float(base) + mixf(f0, f1, clampf((v.u - s0) / std::max(1e-5f, s1 - s0), 0, 1)) * 23.0f; }; };

    // --- Rear radiators, one behind each rear wheel, with shroud and fan ---
    const float W = float(s.radWidth), H = float(s.radHeight), T = float(s.radDepth);
    Vec3 inPort[2], outPort[2], inDir[2], outDir[2];
    for (int k = 0; k < 2; ++k) {
        const float side = k ? -1.0f : 1.0f, yaw = float(L.radiatorYaw);
        const Vec3 n = normalize({std::cos(yaw), 0, side * std::sin(yaw)}), up{0, 1, 0}, wd = cross(up, n);        // n faces the incoming air, wd points inboard for the right core
        const Xform f{wd, up, n, v3(L.radiator[k])};
        Mesh core = coreMesh(W, H, T);
        Part& p = a.part(k ? "left radiator core" : "right radiator core", std::move(core), gCooling, 0);
        p.rest = f; p.idx = k + 1; p.explode = {-0.10f, 0, side * 0.20f};
        for (auto& v : a.meshes.back().v) if (k == 0) v.u = v.mat == kRadCore ? 1.0f - v.u : v.u;                  // coolant enters at the inboard tank
        Sdf q(kMachined, kMachined);
        for (int e = -1; e < 2; e += 2) {
            q.box(Sdf::Add, translate(float(e) * (W * 0.5f + 0.019f), 0, 0), {0.021f, H * 0.5f + 0.006f, T * 0.5f + 0.006f}, 0.012f);
            q.box(Sdf::Add, translate(float(e) * (W * 0.5f + 0.001f), 0, 0), {0.0045f, H * 0.5f + 0.008f, T * 0.5f + 0.009f}, 0.0015f, 0.003f);
            q.box(Sdf::Add, translate(0, float(e) * (H * 0.5f + 0.004f), 0), {W * 0.5f, 0.0035f, T * 0.5f + 0.002f}, 0.001f);
        }
        const float in = k ? 1.0f : 1.0f;                                                                        // local +x is inboard for the right core
        const float ib = k ? -in : in;
        q.cyl(Sdf::Add, {ib * (W * 0.5f + 0.015f), H * 0.5f - 0.045f, 0}, {ib * (W * 0.5f + 0.080f), H * 0.5f - 0.045f, 0}, 0.0190f, 0.001f, 0.006f);
        q.cyl(Sdf::Add, {ib * (W * 0.5f + 0.015f), -H * 0.5f + 0.045f, 0}, {ib * (W * 0.5f + 0.080f), -H * 0.5f + 0.045f, 0}, 0.0190f, 0.001f, 0.006f);
        Mesh tk = meshSdf(q, {0.0021f, 0.00012f});
        tk.bind(kFieldLump, channel(lump::kRadOut + 2 * k));
        a.part("radiator tanks", std::move(tk), gCooling, 0).rest = f; a.parts.back().explode = {-0.10f, 0, side * 0.20f};
        inPort[k] = f.point({ib * (W * 0.5f + 0.066f), H * 0.5f - 0.045f, 0}); outPort[k] = f.point({ib * (W * 0.5f + 0.066f), -H * 0.5f + 0.045f, 0});
        inDir[k] = outDir[k] = wd * ib;
        const float fr = H * 0.5f - 0.014f;
        Sdf sh(kPlastic, kPlastic);
        sh.box(Sdf::Add, translate(0, 0, -T * 0.5f - 0.016f), {W * 0.5f - 0.004f, H * 0.5f + 0.002f, 0.015f}, 0.004f);
        sh.cyl(Sdf::Add, {0, 0, -T * 0.5f - 0.052f}, {0, 0, -T * 0.5f - 0.010f}, fr + 0.0090f, 0.002f, 0.014f);
        sh.box(Sdf::Sub, translate(0, 0, -T * 0.5f + 0.004f), {W * 0.5f - 0.009f, H * 0.5f - 0.004f, 0.030f}, 0.006f);
        sh.cyl(Sdf::Sub, {0, 0, -T * 0.5f - 0.08f}, {0, 0, -T * 0.5f + 0.02f}, fr + 0.0045f);
        for (int j = 0; j < 5; ++j) { const float g = 2 * kPiF * float(j) / 5 + 0.3f; sh.capsule(Sdf::Add, {0.03f * std::cos(g), 0.03f * std::sin(g), -T * 0.5f - 0.047f}, {(fr + 0.006f) * std::cos(g + 0.25f), (fr + 0.006f) * std::sin(g + 0.25f), -T * 0.5f - 0.047f}, 0.0045f, 0.0040f, 0.004f); }
        sh.cyl(Sdf::Add, {0, 0, -T * 0.5f - 0.066f}, {0, 0, -T * 0.5f - 0.040f}, 0.044f, 0.004f, 0.004f);
        a.part("fan shroud", meshSdf(sh, {0.0024f, 0.00014f, 28, 0.0009f, false}), gCooling, 0).rest = f; a.parts.back().explode = {-0.24f, 0, side * 0.12f};
        Part& fn = a.part("cooling fan", fanMesh(fr), gCooling, 0);
        fn.anim = Anim::Fan; fn.idx = k; fn.rest = f * translate(0, 0, -T * 0.5f - 0.026f) * Xform{{1, 0, 0}, {0, 0, -1}, {0, 1, 0}, {}}; fn.explode = {-0.36f, 0, side * 0.06f};
    }

    // --- Coolant circuit ---
    // Thermostat housing at the back of the vee collects both heads
    const Vec3 th{d.rearX - 0.012f, 0.232f, 0};
    {
        Sdf q(kCastAlu, kMachined);
        q.cyl(Sdf::Add, th + Vec3{0, -0.024f, 0}, th + Vec3{0, 0.022f, 0}, 0.034f, 0.006f);
        q.capsule(Sdf::Add, th, th + Vec3{-0.055f, 0.006f, 0.030f}, 0.024f, 0.0205f, 0.012f);
        for (int b = -1; b < 2; b += 2) q.capsule(Sdf::Add, th, th + Vec3{0.012f, 0.014f, float(b) * 0.062f}, 0.020f, 0.0165f, 0.010f);
        q.capsule(Sdf::Add, th + Vec3{0, 0.01f, 0}, th + Vec3{0.0f, 0.040f, -0.004f}, 0.018f, 0.015f, 0.008f);
        Mesh m = meshSdf(q, {0.0018f, 0.0001f}); m.bind(kFieldLump, channel(lump::kMix));
        a.part("thermostat housing", std::move(m), gCooling, 0);
        for (int b = 0; b < 2; ++b) {   // elbows into the back of each head
            const Xform k = d.bankMirror(b);
            const Vec3 e = k.point({d.rearX + 0.012f, d.deck + 0.030f, -0.030f}), st = th + Vec3{0.012f, 0.014f, b ? -0.058f : 0.058f};
            hose(hoses, clamps, spline({st, st + Vec3{-0.004f, 0.004f, b ? -0.020f : 0.020f}, e + Vec3{-0.034f, 0.006f, 0}, e + Vec3{-0.004f, 0, 0}}, 0.005f), 0.0185f, channel(lump::kMix));
        }
    }
    // Hot pipe over the torque tube, then a wye to both radiators; cold return on the other side
    const float rl = 0.0190f;
    auto metal = [&](const Path& p, const std::function<float(const Vertex&)>& b) { Mesh m = sweep(p, [&](float) { return rl; }, 0.0015f, 28).paint(kMachined); m.bind(kFieldLump, b); pipes.append(m); pipes.append(ring(rl + 0.0008f, 0.0017f, 28, 8).paint(kMachined), p.frame(0.006f)); pipes.append(ring(rl + 0.0008f, 0.0017f, 28, 8).paint(kMachined), p.frame(p.len - 0.006f)); };
    const Vec3 h0 = th + Vec3{-0.055f, 0.006f, 0.030f}, h1{-0.52f, 0.135f, 0.112f}, h2{-1.78f, 0.135f, 0.112f}, hy{-2.28f, 0.235f, 0.02f};
    hose(hoses, clamps, spline({h0, h0 + Vec3{-0.04f, 0.0f, 0.020f}, h1 + Vec3{0.05f, 0.004f, 0}, h1 + Vec3{-0.015f, 0, 0}}), 0.0222f, along(lump::kHot, 0, 1, 0, 0.02f));
    metal(makePath({h1, h2}), along(lump::kHot, 0, 1.26f, 0.05f, 0.62f));
    const Path hotRear = bentTube({h2 + Vec3{0.02f, 0, 0}, h2 + Vec3{-0.06f, 0, 0}, {-1.92f, 0.235f, 0.075f}, hy}, 0.07f);
    hose(hoses, clamps, hotRear, 0.0222f, along(lump::kHot, 0, hotRear.len, 0.62f, 0.85f));
    const Vec3 c1{-0.52f, 0.115f, -0.112f}, c2{-1.78f, 0.115f, -0.112f}, cy{-2.30f, 0.150f, -0.03f};
    metal(makePath({c2, c1}), along(lump::kCold, 0, 1.26f, 0.30f, 0.80f));
    const Path coldRear = bentTube({cy, {-1.94f, 0.150f, -0.09f}, c2 + Vec3{-0.05f, 0, 0}, c2 + Vec3{0.02f, 0, 0}}, 0.07f);
    hose(hoses, clamps, coldRear, 0.0222f, along(lump::kCold, 0, coldRear.len, 0.15f, 0.30f));
    for (int k = 0; k < 2; ++k) {
        const float side = k ? -1.0f : 1.0f;
        const Path hp = spline({hy, hy + Vec3{-0.03f, 0.002f, side * 0.05f}, inPort[k] + inDir[k] * 0.11f + Vec3{0.01f, 0.004f, 0}, inPort[k] + inDir[k] * 0.030f, inPort[k] - inDir[k] * 0.030f});
        hose(hoses, clamps, hp, 0.0222f, along(lump::kHot, 0, hp.len, 0.85f, 1));
        const Path cp = spline({outPort[k] - outDir[k] * 0.030f, outPort[k] + outDir[k] * 0.030f, outPort[k] + outDir[k] * 0.09f + Vec3{0.02f, 0.025f, 0}, {-2.375f, 0.115f, side * 0.15f}, cy + Vec3{-0.03f, 0, side * 0.04f}, cy});
        hose(hoses, clamps, cp, 0.0222f, along(lump::kCold, 0, cp.len, 0, 0.15f));
    }
    // Return along the left side of the crankcase to the pump at the front right
    const float bx = d.frontX + 0.074f;                                   // belt plane
    const Vec2 pc{0.186f, 0.040f};                                          // water pump centre (z, y)
    const Path back = spline({c1 + Vec3{-0.02f, 0, 0}, c1 + Vec3{0.03f, 0, 0}, {-0.40f, 0.06f, -0.190f}, {-0.27f, -0.050f, -0.192f}, {-0.12f, -0.092f, -0.158f}, {0.10f, -0.098f, -0.152f}, {0.255f, -0.105f, -0.150f}, {0.300f, -0.142f, -0.060f}, {0.300f, -0.142f, 0.080f}, {0.285f, -0.085f, pc.x + 0.004f}, {0.285f, -0.022f, pc.x}, {0.285f, -0.004f, pc.x}});
    hose(hoses, clamps, back, 0.0222f, along(lump::kCold, 0, back.len, 0.80f, 1));
    // Bypass from the housing down the vee to the pump
    const Path byp = spline({th + Vec3{0, 0.045f, -0.004f}, th + Vec3{0.02f, 0.052f, 0}, {-0.16f, 0.222f, 0.0f}, {0.12f, 0.222f, 0.0f}, {0.255f, 0.200f, 0.012f}, {d.frontX + 0.025f, 0.150f, 0.045f}, {d.frontX + 0.068f - 0.045f, 0.110f, 0.050f}});
    (void)byp;

    {   // Water pump: volute, inlet neck, discharge into the block
        const Vec3 o{d.frontX + 0.022f, pc.y, pc.x};
        Sdf q(kCastAlu, kMachined);
        q.cyl(Sdf::Add, o + Vec3{-0.016f, 0, 0}, o + Vec3{0.018f, 0, 0}, 0.052f, 0.006f);
        q.torus(Sdf::Add, alignY(o + Vec3{-0.004f, 0, 0}, {1, 0, 0}), 0.044f, 0.0165f, 0.008f);
        q.capsule(Sdf::Add, o + Vec3{-0.004f, 0.036f, -0.030f}, o + Vec3{-0.006f, 0.030f, -0.100f}, 0.019f, 0.017f, 0.012f);
        q.capsule(Sdf::Add, o + Vec3{0, -0.02f, 0}, o + Vec3{0, -0.052f, 0}, 0.022f, 0.0200f, 0.010f);
        q.cyl(Sdf::Add, o + Vec3{0.015f, 0, 0}, o + Vec3{0.040f, 0, 0}, 0.0185f, 0.002f, 0.005f);
        for (int k = 0; k < 6; ++k) { const float g = 2 * kPiF * float(k) / 6; q.cyl(Sdf::Add, o + Vec3{0.004f, 0.050f * std::cos(g), 0.050f * std::sin(g)}, o + Vec3{0.020f, 0.050f * std::cos(g), 0.050f * std::sin(g)}, 0.0068f, 0.001f, 0.003f); }
        Mesh m = meshSdf(q, {0.0018f, 0.0001f}); m.bind(kFieldLump, channel(lump::kPumpIn));
        for (int k = 0; k < 6; ++k) { const float g = 2 * kPiF * float(k) / 6; m.append(hexBolt(0.0055f).paint(kSteel), alignY(o + Vec3{0.020f, 0.050f * std::cos(g), 0.050f * std::sin(g)}, {1, 0, 0})); }
        a.part("water pump", std::move(m), gCooling, kClipCross).explode = {0.30f, 0, 0.12f};
    }
    const Vec3 et{-0.47f, 0.270f, 0.345f};                                 // expansion tank at the bulkhead, clear of the engine
    {
        Sdf q(kPlastic, kPlastic);
        q.box(Sdf::Add, translate(et), {0.062f, 0.066f, 0.052f}, 0.026f);
        q.box(Sdf::Add, translate(et), {0.0645f, 0.0035f, 0.0545f}, 0.003f, 0.003f);
        q.cyl(Sdf::Add, et + Vec3{0, 0.055f, 0}, et + Vec3{0, 0.082f, 0}, 0.024f, 0.001f, 0.006f);
        Mesh m = meshSdf(q, {0.0022f, 0.00012f}); m.bind(kFieldLump, channel(lump::kMix));
        m.append(lathe({{0, 0}, {0.030f, 0}, {0.031f, 0.003f}, {0.031f, 0.014f}, {0.027f, 0.018f}, {0, 0.018f}}, 28).paint(kPlastic), translate(et + Vec3{0, 0.080f, 0}));
        a.part("expansion tank", std::move(m), gCooling, 0).explode = {-0.10f, 0.10f, 0.14f};
        hose(hoses, clamps, spline({et + Vec3{0.030f, 0.030f, -0.044f}, et + Vec3{0.050f, 0.036f, -0.090f}, th + Vec3{-0.060f, 0.066f, 0.060f}, th + Vec3{-0.012f, 0.058f, 0.006f}, th + Vec3{0, 0.040f, -0.004f}}), 0.0085f, channel(lump::kMix));
    }

    // --- Accessory drive ---
    const Vec2 crankC{0, 0}, idler{0.028f, 0.128f}, alt{-0.205f, 0.052f};
    const float rC = 0.0660f, rW = 0.0480f, rI = 0.0300f, rA = 0.0290f, bw = 0.0230f;
    Mesh damper = pulley(rC, bw, true).paint(kDarkSteel);
    damper.append(tube(rC * 0.60f, rC * 0.55f, bw * 0.62f, 40).paint(kRubber), translate(0, -bw * 0.34f, 0));
    damper.append(hexBolt(0.0160f).paint(kSteel), translate(0, bw * 0.20f, 0));
    for (int k = 0; k < 3; ++k) { const float g = 2 * kPiF * float(k) / 3; damper.append(cylinder(0.0052f, bw * 0.42f, 14).paint(kPlastic), translate(rC * 0.42f * std::cos(g), -bw * 0.2f, rC * 0.42f * std::sin(g))); }
    auto spinner = [&](const char* n, Mesh m, Vec2 at, float ratio, Vec3 ex) { Part& p = a.part(n, m.transformed(alignY({0, 0, 0}, {1, 0, 0})), gFront, kClipCross); p.anim = Anim::Accessory; p.ratio = ratio; p.rest = translate(bx, at.y, at.x); p.explode = ex; };
    spinner("crank damper", std::move(damper), crankC, 1, {0.46f, 0, 0});
    Mesh wp = pulley(rW, bw, true).paint(kDarkSteel); for (int k = 0; k < 4; ++k) { const float g = kPiF / 2 * float(k); wp.append(hexBolt(0.005f).paint(kSteel), translate(0.020f * std::cos(g), bw * 0.20f, 0.020f * std::sin(g))); }
    spinner("water pump pulley", std::move(wp), pc, rC / rW, {0.46f, 0, 0.12f});
    Mesh id = pulley(rI, bw, false).paint(kMachined); id.append(hexBolt(0.0085f).paint(kSteel), translate(0, bw * 0.20f, 0));
    spinner("belt tensioner", std::move(id), idler, rC / rI, {0.46f, 0.08f, 0});
    Mesh al = pulley(rA, bw, true).paint(kDarkSteel); al.append(nut(0.013f).paint(kSteel), translate(0, bw * 0.2f, 0));
    spinner("alternator pulley", std::move(al), alt, rC / rA, {0.46f, 0, -0.14f});
    {
        const Path run = beltRun({{crankC, rC + 0.001f}, {pc, rW + 0.001f}, {idler, rI + 0.001f}, {alt, rA + 0.001f}}, bx);
        Mesh b = beltMesh(run, bw * 0.44f);
        Part& p = a.part("accessory belt", std::move(b), gFront, kClipCross); p.anim = Anim::Belt; p.explode = {0.46f, 0, 0};
    }
    {   // Alternator with slotted end frames; tensioner arm
        Mesh m; const Vec3 o{bx - 0.022f, alt.y, alt.x};
        m.append(lathe({{0, 0}, {0.050f, 0}, {0.059f, 0.006f}, {0.061f, 0.012f}, {0.061f, 0.030f}, {0.057f, 0.034f}, {0.057f, 0.058f}, {0.061f, 0.062f}, {0.061f, 0.080f}, {0.054f, 0.092f}, {0, 0.094f}}, 48).paint(kCastAlu), alignY(o, {-1, 0, 0}));
        for (int k = 0; k < 14; ++k) { const float g = 2 * kPiF * float(k) / 14; for (float x : {0.004f, 0.086f}) m.append(box({0.0052f, 0.0030f, 0.0125f}, 0.001f).paint(kPlastic), Xform{{0, std::cos(g), std::sin(g)}, {1, 0, 0}, {0, std::sin(g), -std::cos(g)}, o + Vec3{-x, 0.050f * std::cos(g), 0.050f * std::sin(g)}}); }
        for (int k = -1; k < 2; k += 2) { m.append(box({0.010f, 0.022f, 0.011f}, 0.004f).paint(kCastAlu), translate(o + Vec3{-0.020f, float(k) * 0.066f, 0.012f})); m.append(hexBolt(0.008f).paint(kSteel), alignY(o + Vec3{-0.010f, float(k) * 0.074f, 0.012f}, {1, 0, 0})); }
        m.append(box({0.0100f, 0.010f, 0.045f}, 0.003f).paint(kCastAlu), translate(o + Vec3{-0.022f, -0.070f, 0.052f}));
        a.part("alternator", std::move(m), gFront, kClipCross).explode = {0.24f, 0, -0.18f};
        Sdf t(kCastAlu, kMachined);
        t.capsule(Sdf::Add, {bx - 0.017f, idler.y, idler.x}, {bx - 0.020f, 0.074f, 0.070f}, 0.0125f, 0.020f);
        t.cyl(Sdf::Add, {bx - 0.030f, 0.074f, 0.070f}, {bx - 0.006f, 0.074f, 0.070f}, 0.026f, 0.003f, 0.004f);
        a.part("tensioner arm", meshSdf(t, {0.0018f, 0.0001f}), gFront, kClipCross).explode = {0.40f, 0.06f, 0};
    }

    // --- Dry-sump oil system ---
    const Vec3 ot = v3(L.oilTank);
    {
        Mesh m = lathe({{0, -0.175f}, {0.030f, -0.175f}, {0.072f, -0.130f}, {0.0755f, -0.122f}, {0.0755f, 0.150f}, {0.070f, 0.165f}, {0.040f, 0.178f}, {0, 0.180f}}, 56).paint(kMachined);
        for (float y : {-0.118f, -0.03f, 0.06f, 0.146f}) m.append(ring(0.0755f, 0.0024f, 56, 10).paint(kMachined), translate(0, y, 0));
        m.append(lathe({{0, 0}, {0.030f, 0}, {0.032f, 0.004f}, {0.032f, 0.018f}, {0.028f, 0.022f}, {0, 0.022f}}, 32).paint(kRedPaint), translate(0, 0.176f, 0));
        m.bind(kFieldLump, channel(lump::kOilTank));
        a.part("oil tank", std::move(m), gOil, 0).rest = translate(ot); a.parts.back().explode = {0.10f, 0, -0.20f};
        for (float y : {-0.06f, 0.10f}) { brackets.append(tube(0.0790f, 0.0760f, 0.016f, 56, 0.0006f).paint(kDarkSteel), translate(ot + Vec3{0, y, 0})); brackets.append(box({0.014f, 0.010f, 0.026f}, 0.002f).paint(kDarkSteel), translate(ot + Vec3{0, y + 0.008f, 0.098f})); }
    }
    const Vec3 sp{0.075f, -0.092f, 0.136f};                                  // scavenge pump alongside the crankcase
    {
        Mesh m;
        for (int k = 0; k < 5; ++k) { m.append(lathe({{0, 0}, {0.026f, 0}, {0.0275f, 0.0015f}, {0.0275f, 0.0235f}, {0.026f, 0.025f}, {0, 0.025f}}, 36).paint(k & 1 ? kMachined : kCastAlu), alignY(sp + Vec3{-0.065f + 0.026f * float(k), 0, 0}, {1, 0, 0})); m.append(cylinder(0.0078f, 0.030f, 16).paint(kBrass), alignY(sp + Vec3{-0.052f + 0.026f * float(k), 0, -0.018f}, {0, -0.2f, -1})); }
        for (int k = 0; k < 4; ++k) { const float g = kPiF / 4 + kPiF / 2 * float(k); m.append(capScrew(0.0048f).paint(kSteel), alignY(sp + Vec3{0.065f, 0.021f * std::cos(g), 0.021f * std::sin(g)}, {1, 0, 0})); }
        m.append(cylinder(0.0075f, 0.13f, 16).paint(kSteel), alignY(sp + Vec3{0.06f, 0, 0}, {1, 0, 0}));
        m.bind(kFieldLump, channel(lump::kOilReturn));
        a.part("scavenge pump", std::move(m), gOil, 0).explode = {0, -0.18f, 0.12f};
    }
    const Vec3 oc = v3(L.oilCooler);
    {
        const float w = 0.340f, h = 0.170f, t = 0.044f;
        const Xform f{{0, 0, -1}, {0, 1, 0}, {1, 0, 0}, oc};
        Part& p = a.part("oil cooler core", coreMesh(w, h, t), gOil, 0); p.rest = f; p.idx = 3; p.explode = {0.30f, 0, 0};
        Mesh m;
        for (int e = -1; e < 2; e += 2) { m.append(box({0.0145f, h * 0.5f + 0.008f, t * 0.5f + 0.004f}, 0.005f).paint(kMachined), f * translate(float(e) * (w * 0.5f + 0.0135f), 0, 0)); m.append(box({w * 0.5f, 0.003f, t * 0.5f + 0.002f}, 0.001f).paint(kMachined), f * translate(0, float(e) * (h * 0.5f + 0.003f), 0)); }
        m.bind(kFieldLump, channel(lump::kOilReturn));
        a.part("oil cooler tanks", std::move(m), gOil, 0).explode = {0.30f, 0, 0};
    }
    Mesh lines;
    const float ro = 0.0125f;
    braided(lines, {sp + Vec3{0.02f, -0.030f, 0.004f}, sp + Vec3{0.05f, -0.075f, 0.010f}, {0.32f, -0.190f, 0.160f}, {0.70f, -0.170f, 0.190f}, {0.90f, -0.095f, 0.190f}, {0.945f, -0.055f, 0.1835f}, {0.960f, -0.055f, 0.1835f}}, ro, lump::kOilReturn);
    braided(lines, {{0.960f, 0.030f, -0.1835f}, {0.930f, 0.030f, -0.1835f}, {0.80f, 0.040f, -0.235f}, {0.60f, 0.160f, -0.360f}, ot + Vec3{0.095f, 0.130f, 0.012f}, ot + Vec3{0.070f, 0.130f, 0}}, ro, lump::kOilTank);
    braided(lines, {ot + Vec3{0.0f, -0.172f, 0}, ot + Vec3{-0.005f, -0.215f, 0.010f}, {0.40f, -0.160f, -0.300f}, {0.350f, -0.110f, -0.150f}, {d.frontX + 0.052f, -0.075f, -0.066f}, {d.frontX + 0.030f, -0.072f, -0.060f}}, ro * 1.1f, lump::kOilTank);
    a.part("oil lines", std::move(lines), gOil, 0);

    // --- Driveline: bell housing, torque tube above the exhaust, rear transaxle ---
    {
        Sdf q(kCastAlu, kMachined);
        const float x0 = d.rearX - 0.0125f, x1 = x0 - 0.150f;
        q.capsule(Sdf::Add, {x0 - 0.02f, 0.003f, 0}, {x1 + 0.055f, 0, 0}, 0.158f, 0.085f);
        q.cyl(Sdf::Add, {x0 - 0.013f, 0.012f, 0}, {x0, 0.012f, 0}, 0.166f, 0.002f, 0.010f);
        q.cyl(Sdf::Add, {x1 - 0.004f, 0, 0}, {x1 + 0.05f, 0, 0}, 0.078f, 0.002f, 0.012f);
        for (int k = 0; k < 9; ++k) { const float g = 2 * kPiF * float(k) / 9; q.capsule(Sdf::Add, {x0 - 0.010f, 0.012f + 0.150f * std::cos(g), 0.150f * std::sin(g)}, {x1 + 0.02f, 0.074f * std::cos(g), 0.074f * std::sin(g)}, 0.0055f, 0.0045f, 0.007f); }
        q.half(Sdf::And, {1, 0, 0}, x0);
        q.capsule(Sdf::Sub, {x0 + 0.03f, 0.003f, 0}, {x1 + 0.055f, 0, 0}, 0.1485f, 0.074f).finish(kCastAlu);
        q.cyl(Sdf::Sub, {x1 - 0.05f, 0, 0}, {x1 + 0.1f, 0, 0}, 0.054f);
        a.part("bell housing", meshSdf(q, {0.0026f, 0.00014f}), gDrive, kClip | kCasing, cAlu).explode = {-0.20f, 0, 0};
        const float t0 = x1 - 0.004f, t1 = float(L.transaxle.x) + 0.330f;
        Mesh t = tube(0.0620f, 0.0575f, t0 - t1, 56).paint(kMachined).transformed(alignY({t0, 0, 0}, {-1, 0, 0}));
        for (float x : {t0, t1}) { t.append(lathe({{0.0575f, -0.008f}, {0.0780f, -0.008f}, {0.0795f, -0.006f}, {0.0795f, 0.006f}, {0.0780f, 0.008f}, {0.0575f, 0.008f}}, 56).paint(kMachined), alignY({x + (x == t0 ? -0.008f : 0.008f), 0, 0}, {-1, 0, 0})); for (int k = 0; k < 8; ++k) { const float g = 2 * kPiF * (float(k) + 0.5f) / 8; t.append(hexBolt(0.0065f).paint(kSteel), alignY({x + (x == t0 ? -0.016f : 0.016f), 0.0705f * std::cos(g), 0.0705f * std::sin(g)}, {x == t0 ? -1.0f : 1.0f, 0, 0})); } }
        a.part("torque tube", std::move(t), gDrive, 0);
        Part& sh = a.part("propeller shaft", cylinder(0.0230f, t0 - t1 + 0.10f, 32).paint(kCarbon).transformed(alignY({t0 + 0.05f, 0, 0}, {-1, 0, 0})), gDrive, 0); sh.anim = Anim::Shaft;

        const Vec3 g0 = v3(L.transaxle);
        Sdf x(kCastAlu, kMachined);
        x.box(Sdf::Add, translate(g0 + Vec3{0.075f, 0.010f, 0}), {0.225f, 0.112f, 0.105f}, 0.040f);
        x.cyl(Sdf::Add, g0 + Vec3{-0.020f, -0.020f, -0.140f}, g0 + Vec3{-0.020f, -0.020f, 0.140f}, 0.125f, 0.020f, 0.040f);
        x.cyl(Sdf::Add, g0 + Vec3{-0.020f, -0.020f, -0.195f}, g0 + Vec3{-0.020f, -0.020f, 0.195f}, 0.060f, 0.008f, 0.020f);
        x.cyl(Sdf::Add, g0 + Vec3{0.24f, -0.030f, 0}, g0 + Vec3{0.315f, -0.030f, 0}, 0.098f, 0.004f, 0.030f);
        for (int k = -4; k <= 4; ++k) x.box(Sdf::Add, translate(g0 + Vec3{0.075f + float(k) * 0.044f, 0.010f, 0}), {0.0035f, 0.117f, 0.110f}, 0.003f, 0.005f);
        for (int k = 0; k < 10; ++k) { const float g = 2 * kPiF * float(k) / 10; for (int e = -1; e < 2; e += 2) x.cyl(Sdf::Add, g0 + Vec3{-0.020f + 0.112f * std::cos(g), -0.020f + 0.112f * std::sin(g), float(e) * 0.120f}, g0 + Vec3{-0.020f + 0.112f * std::cos(g), -0.020f + 0.112f * std::sin(g), float(e) * 0.146f}, 0.0088f, 0.001f, 0.004f); }
        x.box(Sdf::Add, translate(g0 + Vec3{0.06f, 0.132f, 0.020f}), {0.095f, 0.022f, 0.048f}, 0.007f, 0.006f);
        for (int e = -1; e < 2; e += 2) x.cyl(Sdf::Sub, g0 + Vec3{-0.020f, -0.020f, float(e) * 0.17f}, g0 + Vec3{-0.020f, -0.020f, float(e) * 0.22f}, 0.044f);
        Mesh m = meshSdf(x, {0.0024f, 0.00012f});
        for (int k = 0; k < 10; ++k) { const float g = 2 * kPiF * float(k) / 10; for (int e = -1; e < 2; e += 2) m.append(hexBolt(0.0068f).paint(kSteel), alignY(g0 + Vec3{-0.020f + 0.112f * std::cos(g), -0.020f + 0.112f * std::sin(g), float(e) * 0.146f}, {0, 0, float(e)})); }
        for (int k = 0; k < 3; ++k) m.append(cylinder(0.0145f, 0.060f, 24, 0.002f).paint(kDarkSteel), alignY(g0 + Vec3{0.005f + 0.045f * float(k), 0.146f, 0.020f}, {0, 1, 0}));
        a.part("transaxle", std::move(m), gDrive, 0).explode = {-0.14f, 0.12f, 0};
        for (int e = 0; e < 2; ++e) {
            Mesh h = lathe({{0, 0}, {0.042f, 0}, {0.042f, 0.020f}, {0.047f, 0.024f}, {0.047f, 0.040f}, {0.040f, 0.046f}, {0.036f, 0.050f}, {0.040f, 0.056f}, {0.031f, 0.062f}, {0.035f, 0.068f}, {0.026f, 0.074f}, {0.029f, 0.080f}, {0.021f, 0.086f}, {0.0145f, 0.092f}, {0.0145f, 0.330f}, {0.021f, 0.336f}, {0.029f, 0.342f}, {0.026f, 0.348f}, {0.035f, 0.354f}, {0.031f, 0.360f}, {0.044f, 0.372f}, {0.046f, 0.405f}, {0.018f, 0.410f}, {0.018f, 0.440f}, {0, 0.440f}}, 40).paint(kDarkSteel);
            for (int k = 0; k < 6; ++k) { const float g = 2 * kPiF * float(k) / 6; h.append(capScrew(0.0060f).paint(kSteel), translate(0.0385f * std::cos(g), 0.0405f, 0.0385f * std::sin(g))); }
            Part& p = a.part("half shaft", std::move(h), gDrive, 0); p.anim = Anim::HalfShaft; p.idx = e; p.rest = alignY(g0 + Vec3{-0.020f, -0.020f, e ? -0.178f : 0.178f}, {0, 0, e ? -1.0f : 1.0f}); p.explode = {0, 0, e ? -0.20f : 0.20f};
        }
    }
    {   // Starter motor at the ring gear, left side
        Mesh m; const Vec3 o{d.rearX + 0.016f, -0.040f, -0.154f};
        m.append(lathe({{0, 0}, {0.030f, 0}, {0.034f, 0.004f}, {0.034f, 0.095f}, {0.030f, 0.105f}, {0, 0.108f}}, 36).paint(kDarkSteel), alignY(o, {1, 0, 0}));
        m.append(lathe({{0, 0}, {0.017f, 0}, {0.0185f, 0.003f}, {0.0185f, 0.062f}, {0, 0.064f}}, 28).paint(kMachined), alignY(o + Vec3{0.010f, 0.050f, 0.008f}, {1, 0, 0}));
        m.append(cylinder(0.0045f, 0.014f, 12).paint(kCopper), alignY(o + Vec3{0.074f, 0.056f, 0.008f}, {1, 0, 0}));
        a.part("starter motor", std::move(m), gDrive, 0).explode = {0.10f, -0.06f, -0.20f};
    }

    // --- Ignition harness along both cam covers ---
    Mesh loom;
    for (int b = 0; b < 2; ++b) {
        std::vector<Vec3> trunk;
        for (int t = 0; t < d.throws; ++t) {
            const Xform q = d.cyl(2 * t + b);
            const Vec3 e = q.point({0, d.deck + 0.1525f, 0.050f}), k = q.point({0.020f, d.deck + 0.1450f, 0.0285f + 0.030f});
            trunk.push_back(k);
            loom.append(sweep(spline({e, lerp(e, k, 0.5f) + q.dir({0, 0.004f, 0.004f}), k + Vec3{-0.012f, 0, 0}}, 0.004f), [](float) { return 0.0030f; }, 0, 8).paint(kPlastic));
        }
        trunk.push_back(trunk.back() + Vec3{-0.075f, -0.01f, b ? 0.02f : -0.02f}); trunk.push_back(trunk.back() + Vec3{-0.05f, -0.06f, b ? 0.05f : -0.05f});
        loom.append(sweep(spline(trunk, 0.006f), [](float) { return 0.0058f; }, 0, 12).paint(kPlastic));
    }
    a.part("ignition harness", std::move(loom), gCovers, kClipCross).explode = {0, 0.44f, 0};

    a.part("coolant hoses", std::move(hoses), gCooling, 0);
    a.part("coolant pipes", std::move(pipes), gCooling, 0);
    a.part("coolant clamps", std::move(clamps), gCooling, 0);
    a.part("oil tank brackets", std::move(brackets), gOil, 0).explode = {0.10f, 0, -0.20f};

    // --- Display stand ---
    Mesh st;
    auto beam = [&](Vec3 p, Vec3 q, float w) { const Vec3 t = normalize(q - p), n = perp(t); st.append(box({w, 0.5f * length(q - p), w}, 0.003f).paint(kRubber), Xform{n, t, cross(n, t), (p + q) * 0.5f}); };
    auto post = [&](float x, float z, float top) { beam({x, fy + 0.008f, z}, {x, top, z}, 0.0105f); st.append(cylinder(0.050f, 0.007f, 40, 0.0015f).paint(kRubber), translate(x, fy, z)); for (int k = 0; k < 4; ++k) st.append(capScrew(0.007f).paint(kDarkSteel), translate(x + (k & 1 ? 0.027f : -0.027f), fy + 0.006f, z + (k & 2 ? 0.027f : -0.027f))); };
    auto puck = [&](Vec3 p) { st.append(cylinder(0.024f, 0.026f, 28, 0.003f).paint(kRubber), translate(p)); st.append(cylinder(0.028f, 0.004f, 28, 0.001f).paint(kSteel), translate(p + Vec3{0, 0.024f, 0})); };
    for (float x : {0.215f, -0.345f}) {
        const float top = x > 0 ? -0.1195f : -0.128f, by = top - 0.040f;
        for (int k = -1; k < 2; k += 2) { post(x, float(k) * 0.52f, by); puck({x, by + 0.0125f, float(k) * 0.055f}); }
        beam({x, by, -0.53f}, {x, by, 0.53f}, 0.0125f);
    }
    const Vec3 tx = v3(L.transaxle);
    for (int k = -1; k < 2; k += 2) { post(tx.x - 0.02f, float(k) * 0.262f, -0.075f); st.append(tube(0.066f, 0.0605f, 0.022f, 40).paint(kRubber), alignY({tx.x - 0.02f, tx.y - 0.020f, float(k) * 0.176f}, {0, 0, float(k)})); beam({tx.x - 0.02f, -0.060f, float(k) * 0.187f}, {tx.x - 0.02f, -0.060f, float(k) * 0.262f}, 0.012f); }
    for (int k = -1; k < 2; k += 2) {      // either side of the main silencer, however wide it is
        const Vec3 m = v3(L.muffler);
        const float z = float(k) * (0.5f * float(c.s.mufflerWidth) + 0.075f);
        post(m.x + 0.02f, z, m.y + 0.160f); beam({m.x + 0.02f, m.y + 0.153f, float(k) * 0.268f}, {m.x + 0.02f, m.y + 0.153f, z}, 0.010f);
    }
    for (int k = 0; k < 2; ++k) for (int e = -1; e < 2; e += 2) {
        const Part* core = nullptr; for (const Part& p : a.parts) if (p.idx == k + 1 && p.anim == Anim::Static && p.group == gCooling && p.name.find("core") != std::string::npos) core = &p;
        const Vec3 q = core->rest.point({float(e) * W * 0.36f, -H * 0.5f - 0.006f, 0});
        post(q.x, q.z, q.y - 0.012f); st.append(cylinder(0.016f, 0.014f, 20, 0.002f).paint(kRubber), translate(q + Vec3{0, -0.014f, 0}));
    }
    post(ot.x, ot.z + 0.120f, ot.y + 0.13f);
    // The oil cooler's posts carry on up to the air cleaners, which keeps the view of the engine clear
    const float base = airCleanerBase(c) - 0.0085f;
    for (int k = -1; k < 2; k += 2) { post(oc.x, float(k) * 0.215f, base - 0.016f); beam({oc.x, base - 0.016f, float(k) * 0.215f}, {0.62f, base, float(k) * 0.250f}, 0.0085f); }
    post(et.x, et.z + 0.030f, et.y - 0.068f);
    a.part("display stand", std::move(st), gStand, 0);

    floorPart(c);
}

}  // namespace geo
