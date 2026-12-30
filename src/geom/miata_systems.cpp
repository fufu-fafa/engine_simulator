// Around the K24 in the Miata: radiator in the nose, belt drive, oil filter, the Miata's own gearbox behind the engine,
// propeller shaft, rear axle and the frame that ties the two together, mounts, wiring and the display stand.
#include "fittings.h"
#include "../render/renderer.h"

namespace geo {

using gfx::kCasing;
using gfx::kClip;
using gfx::kClipCross;

namespace {

// Drive shaft along +Y with a joint in a rubber boot at either end and a flange for the hub
Mesh driveShaft(float len) {
    const float l = len;
    Mesh m = lathe({{0, 0}, {0.0380f, 0}, {0.0400f, 0.0020f}, {0.0400f, 0.0480f}, {0.0370f, 0.0520f}, {0.0130f, 0.0560f}, {0.0130f, l - 0.0980f}, {0.0360f, l - 0.0940f}, {0.0430f, l - 0.0860f}, {0.0430f, l - 0.0400f}, {0.0300f, l - 0.0320f}, {0.0170f, l - 0.0300f}, {0.0170f, l - 0.0120f}, {0.0620f, l - 0.0110f}, {0.0640f, l - 0.0090f}, {0.0640f, l - 0.0020f}, {0.0620f, l}, {0, l}}, 48).paint(kDarkSteel);
    const auto boot = [&](float y0, float y1, float r0, float r1) {     // pleated bellows from the joint down to the shaft
        std::vector<Vec2> p = {{0.0132f, y0}};
        for (int k = 0; k <= 12; ++k) { const float t = float(k) / 12; p.push_back({mixf(r0, r1, t) + (k & 1 ? 0.0035f : 0.0f), mixf(y0, y1, t)}); }
        p.push_back({0.0132f, y1});
        if (y1 < y0) std::reverse(p.begin(), p.end());
        m.append(lathe(p, 40, 60).paint(kRubber));
    };
    boot(0.0525f, 0.1080f, 0.0370f, 0.0165f);
    boot(l - 0.0950f, l - 0.1560f, 0.0400f, 0.0165f);
    for (int k = 0; k < 5; ++k) { const float g = 2 * kPiF * float(k) / 5; m.append(cylinder(0.0060f, 0.0340f, 16, 0.0008f).paint(kSteel), translate(0.0480f * std::cos(g), l - 0.0010f, 0.0480f * std::sin(g))); }
    return m;
}

// Flange with the fork of a universal joint along +Y; the joint's centre lies kJoint above the flange's face
constexpr float kJoint = 0.0450f;
Mesh jointFlange() {
    Mesh m = lathe({{0, 0}, {0.0440f, 0}, {0.0450f, 0.0010f}, {0.0450f, 0.0090f}, {0.0440f, 0.0100f}, {0.0320f, 0.0110f}, {0.0300f, 0.0160f}, {0, 0.0160f}}, 48).paint(kSteel);
    for (int k = -1; k < 2; k += 2) m.append(box({0.0050f, 0.0225f, 0.0140f}, 0.0025f).paint(kSteel), translate(float(k) * 0.0245f, 0.0365f, 0));
    for (int k = 0; k < 4; ++k) { const float g = kPiF * (0.25f + 0.5f * float(k)); m.append(hexBolt(0.0075f).paint(kDarkSteel), translate(0.0375f * std::cos(g), 0.0098f, 0.0375f * std::sin(g))); }
    return m;
}

// Propeller shaft along +Y, from one joint's centre to the other's
Mesh propShaft(float len) {
    const float l = len;
    Mesh m = lathe({{0, 0.0300f}, {0.0290f, 0.0300f}, {0.0310f, 0.0330f}, {0.0310f, 0.0480f}, {0.0320f, 0.0600f}, {0.0320f, l - 0.0600f}, {0.0310f, l - 0.0480f}, {0.0310f, l - 0.0330f}, {0.0290f, l - 0.0300f}, {0, l - 0.0300f}}, 48).paint(kDarkSteel);
    for (int e = 0; e < 2; ++e) {
        const float y = e ? l : 0, s = e ? -1.0f : 1.0f;
        for (int k = -1; k < 2; k += 2) m.append(box({0.0140f, 0.0225f, 0.0050f}, 0.0025f).paint(kSteel), translate(0, y + s * 0.0085f, float(k) * 0.0245f));
        for (Vec3 a : {Vec3{1, 0, 0}, Vec3{0, 0, 1}}) m.append(cylinder(0.0080f, 0.0620f, 24, 0.001f).paint(kMachined), alignY(Vec3{0, y, 0} - a * 0.0310f, a));
    }
    return m;
}

// Billet bracket with a urethane bushing; the arm runs from the eye to a pad on the engine
Mesh mount(Vec3 eye, Vec3 axis, Vec3 pad) {
    Sdf f(kMachined, kMachined);
    const Vec3 u = normalize(axis);
    f.cyl(Sdf::Add, eye - u * 0.0240f, eye + u * 0.0240f, 0.0300f, 0.0015f);
    f.capsule(Sdf::Add, eye, pad, 0.0190f, 0.0165f, 0.010f);
    f.box(Sdf::Add, translate(pad), {0.0240f, 0.0100f, 0.0240f}, 0.004f, 0.006f);
    f.cyl(Sdf::Sub, eye - u * 0.04f, eye + u * 0.04f, 0.0235f);
    Mesh m = meshSdf(f, {0.0018f, 0.00010f});
    m.append(tube(0.0234f, 0.0082f, 0.0500f, 36, 0.0010f).paint(kRubber), alignY(eye - u * 0.0250f, u));
    m.append(tube(0.0081f, 0.0052f, 0.0560f, 28, 0.0006f).paint(kSteel), alignY(eye - u * 0.0280f, u));
    m.append(hexBolt(0.0100f).paint(kSteel), alignY(eye + u * 0.0282f, u));
    return m;
}

}  // namespace

void buildMiataSystems(BuildContext& c) {
    const Datums& d = c.d;
    const v10::EngineSpec& s = c.s;
    const v10::Layout& L = c.lay;
    Assembly& a = c.a;
    const float fy = float(L.floorY), D = d.deck;
    Mesh hoses, clamps;
    const auto along = [](int base, float len, float f0, float f1) { return [=](const Vertex& v) { return float(base) + mixf(f0, f1, clampf(v.u / len, 0, 1)) * 23.0f; }; };

    // --- Radiator across the nose, its fan towards the engine ---
    const float W = float(s.radWidth), H = float(s.radHeight), T = float(s.radDepth);
    const Xform f{{0, 0, -1}, {0, 1, 0}, {1, 0, 0}, v3(L.radiator[0])};           // local z faces the wind, local x points to the left of the car
    {
        Part& p = a.part("radiator core", coreMesh(W, H, T), gCooling, 0);
        p.rest = f; p.idx = 1; p.explode = {0.34f, 0, 0};              // hot coolant comes in on the right
        Sdf q(kMachined, kMachined);
        for (int e = -1; e < 2; e += 2) {
            q.box(Sdf::Add, translate(float(e) * (W * 0.5f + 0.0190f), 0, 0), {0.0200f, H * 0.5f + 0.0060f, T * 0.5f + 0.0060f}, 0.012f);
            q.box(Sdf::Add, translate(0, float(e) * (H * 0.5f + 0.0040f), 0), {W * 0.5f, 0.0035f, T * 0.5f + 0.0020f}, 0.001f);
        }
        q.cyl(Sdf::Add, {-W * 0.5f - 0.0190f, H * 0.5f - 0.040f, -T * 0.4f}, {-W * 0.5f - 0.0190f, H * 0.5f - 0.040f, -T * 0.5f - 0.0620f}, 0.0165f, 0.001f, 0.006f);
        q.cyl(Sdf::Add, {W * 0.5f + 0.0190f, -H * 0.5f + 0.040f, -T * 0.4f}, {W * 0.5f + 0.0190f, -H * 0.5f + 0.040f, -T * 0.5f - 0.0620f}, 0.0165f, 0.001f, 0.006f);
        q.cyl(Sdf::Add, {-W * 0.5f - 0.0190f, H * 0.5f, 0}, {-W * 0.5f - 0.0190f, H * 0.5f + 0.0240f, 0}, 0.0165f, 0.001f, 0.004f);
        Mesh tk = meshSdf(q, {0.0021f, 0.00012f}); tk.bind(kFieldLump, channel(lump::kRadOut));
        tk.append(lathe({{0, 0}, {0.0240f, 0}, {0.0250f, 0.002f}, {0.0250f, 0.0100f}, {0.0190f, 0.0140f}, {0, 0.0145f}}, 32).paint(kStainless), translate(-W * 0.5f - 0.0190f, H * 0.5f + 0.0230f, 0));
        a.part("radiator tanks", std::move(tk), gCooling, 0).rest = f; a.parts.back().explode = {0.34f, 0, 0};
        const float fr = H * 0.5f - 0.0220f, x0 = 0.0f;
        Sdf sh(kPlastic, kPlastic);
        sh.cyl(Sdf::Add, {x0, 0, -T * 0.5f - 0.0520f}, {x0, 0, -T * 0.5f - 0.0020f}, fr + 0.0090f, 0.002f);
        for (int k = 0; k < 4; ++k) { const float g = kPiF * (0.25f + 0.5f * float(k)); sh.capsule(Sdf::Add, {x0 + fr * std::cos(g), fr * std::sin(g), -T * 0.5f - 0.0070f}, {x0 + 1.32f * fr * std::cos(g), 1.09f * fr * std::sin(g), -T * 0.5f - 0.0050f}, 0.0060f, 0.0060f, 0.006f); }
        sh.cyl(Sdf::Sub, {x0, 0, -T * 0.5f - 0.08f}, {x0, 0, -T * 0.5f + 0.02f}, fr + 0.0045f);
        for (int j = 0; j < 5; ++j) { const float g = 2 * kPiF * float(j) / 5 + 0.3f; sh.capsule(Sdf::Add, {x0 + 0.03f * std::cos(g), 0.03f * std::sin(g), -T * 0.5f - 0.0470f}, {x0 + (fr + 0.006f) * std::cos(g + 0.25f), (fr + 0.006f) * std::sin(g + 0.25f), -T * 0.5f - 0.0470f}, 0.0042f, 0.0038f, 0.004f); }
        sh.cyl(Sdf::Add, {x0, 0, -T * 0.5f - 0.0660f}, {x0, 0, -T * 0.5f - 0.0400f}, 0.0420f, 0.004f, 0.004f);
        a.part("fan shroud", meshSdf(sh, {0.0022f, 0.00013f, 28, 0.0009f, false}), gCooling, 0).rest = f; a.parts.back().explode = {0.22f, 0, 0};
        Part& fn = a.part("cooling fan", fanMesh(fr), gCooling, 0);
        fn.anim = Anim::Fan; fn.idx = 0; fn.rest = f * translate(x0, 0, -T * 0.5f - 0.0260f) * Xform{{1, 0, 0}, {0, 0, -1}, {0, 1, 0}, {}}; fn.explode = {0.14f, 0, 0};
    }

    // --- Coolant: out of the head at the gearbox end, under the intake manifold to the nose, back in at the pump on the left of the block ---
    const Vec3 pump{d.frontX - 0.006f, 0.0720f, -0.1280f};
    {
        Sdf q(kCastAlu, kMachined);
        const Vec3 o{d.rearX, D + 0.034f, -0.006f};
        q.box(Sdf::Add, translate(o + Vec3{-0.0060f, 0, 0}), {0.0060f, 0.0260f, 0.0300f}, 0.003f);
        q.capsule(Sdf::Add, o + Vec3{-0.012f, 0, 0}, o + Vec3{-0.042f, 0.004f, -0.018f}, 0.0215f, 0.0185f, 0.010f);
        q.capsule(Sdf::Add, o + Vec3{-0.042f, 0.004f, -0.018f}, o + Vec3{-0.052f, 0.006f, -0.056f}, 0.0185f, 0.0165f, 0.010f);
        Mesh m = meshSdf(q, {0.0018f, 0.0001f}); m.bind(kFieldLump, channel(lump::kMix));
        for (int k = -1; k < 2; k += 2) m.append(hexBolt(0.0055f).paint(kSteel), alignY(o + Vec3{-0.0118f, float(k) * 0.0190f, float(k) * 0.0210f}, {-1, 0, 0}));
        Part& p = a.part("coolant outlet", std::move(m), gCooling, kClipCross); p.onEngine = true; p.explode = {-0.10f, 0.17f, 0};
        const Vec3 h0 = o + Vec3{-0.050f, 0.0055f, -0.048f}, h1 = f.point({-W * 0.5f - 0.0190f, H * 0.5f - 0.040f, -T * 0.5f - 0.0500f});
        const Path hp = spline({h0, h0 + Vec3{-0.012f, 0.001f, -0.046f}, {-0.285f, 0.150f, -0.190f}, {-0.235f, 0.020f, -0.232f}, {-0.130f, -0.022f, -0.236f}, {0.160f, -0.022f, -0.236f}, {0.330f, -0.012f, -0.200f}, {0.400f, 0.030f, -0.050f}, {0.415f, 0.110f, 0.150f}, h1 + Vec3{-0.070f, -0.012f, -0.050f}, h1 + Vec3{-0.034f, 0, -0.002f}, h1});
        hose(hoses, clamps, hp, 0.0185f, along(lump::kHot, hp.len, 0, 1));
        const Vec3 c0 = f.point({W * 0.5f + 0.0190f, -H * 0.5f + 0.040f, -T * 0.5f - 0.0500f}), c1 = pump + Vec3{-0.052f, -0.052f, -0.006f};
        const Path cp = spline({c0, c0 + Vec3{-0.036f, -0.002f, 0}, {0.380f, -0.098f, -0.240f}, {0.240f, -0.092f, -0.180f}, c1 + Vec3{0.026f, -0.078f, -0.012f}, c1 + Vec3{0.002f, -0.040f, -0.004f}, c1});
        hose(hoses, clamps, cp, 0.0185f, along(lump::kCold, cp.len, 0, 1));
    }
    {   // Pump and thermostat housing in one casting on the block
        Sdf q(kCastAlu, kMachined);
        q.cyl(Sdf::Add, pump + Vec3{-0.040f, 0, 0}, pump + Vec3{0.012f, 0, 0}, 0.0410f, 0.004f);
        q.torus(Sdf::Add, alignY(pump + Vec3{-0.022f, 0, 0}, {1, 0, 0}), 0.0340f, 0.0140f, 0.008f);
        q.capsule(Sdf::Add, pump + Vec3{-0.040f, 0.010f, 0.010f}, pump + Vec3{-0.085f, 0.026f, 0.030f}, 0.0230f, 0.0210f, 0.012f);
        q.capsule(Sdf::Add, pump + Vec3{-0.052f, 0, -0.004f}, pump + Vec3{-0.052f, -0.060f, -0.006f}, 0.0200f, 0.0172f, 0.010f);
        q.cyl(Sdf::Add, pump + Vec3{0.010f, 0, 0}, pump + Vec3{0.058f, 0, 0}, 0.0170f, 0.002f, 0.005f);
        Mesh m = meshSdf(q, {0.0018f, 0.0001f}); m.bind(kFieldLump, channel(lump::kPumpIn));
        for (int k = 0; k < 6; ++k) { const float g = 2 * kPiF * float(k) / 6; m.append(hexBolt(0.0052f).paint(kSteel), alignY(pump + Vec3{0.0118f, 0.0350f * std::cos(g), 0.0350f * std::sin(g)}, {1, 0, 0})); }
        Part& p = a.part("water pump", std::move(m), gCooling, kClipCross); p.onEngine = true; p.explode = {0.10f, 0, -0.16f};
    }
    const Vec3 et = v3(L.vent) + Vec3{0, -0.085f, 0};             // coolant bottle at the front right
    {
        Mesh m = lathe({{0, -0.0750f}, {0.0360f, -0.0750f}, {0.0400f, -0.0700f}, {0.0400f, 0.0600f}, {0.0350f, 0.0680f}, {0.0200f, 0.0700f}, {0.0200f, 0.0790f}, {0, 0.0790f}}, 44).paint(kMachined);
        m.append(lathe({{0, 0}, {0.0230f, 0}, {0.0240f, 0.002f}, {0.0240f, 0.0120f}, {0.0200f, 0.0150f}, {0, 0.0150f}}, 28).paint(kPlastic), translate(0, 0.0780f, 0));
        for (float y : {-0.040f, 0.030f}) m.append(ring(0.0402f, 0.0022f, 44, 10).paint(kDarkSteel), translate(0, y, 0));
        m.bind(kFieldLump, channel(lump::kMix));
        a.part("coolant bottle", std::move(m), gCooling, 0).rest = translate(et); a.parts.back().explode = {0.14f, 0.14f, 0.16f};
        const Vec3 cap = f.point({-W * 0.5f - 0.0190f, H * 0.5f + 0.0180f, -0.0160f});
        hose(hoses, clamps, spline({et + Vec3{0.040f, 0.050f, 0}, et + Vec3{0.075f, 0.054f, -0.002f}, lerp(et + Vec3{0.075f, 0.054f, 0}, cap, 0.6f) + Vec3{0, 0.024f, 0}, cap + Vec3{-0.040f, 0.012f, 0}, cap}), 0.0062f, channel(lump::kMix));
    }

    // --- Belt: crank, tensioner, alternator, water pump. No power steering, no air conditioning ---
    const float bx = d.frontX + 0.0680f, bw = 0.0210f, rC = 0.0640f, rW = 0.0500f, rI = 0.0330f, rA = 0.0285f;
    const Vec2 crankC{0, 0}, ten{-0.0480f, 0.1480f}, alt{-0.1600f, 0.2220f}, pc{pump.z, pump.y};
    const auto spinner = [&](const char* n, Mesh m, Vec2 at, float ratio, Vec3 ex) { Part& p = a.part(n, m.transformed(alignY({0, 0, 0}, {1, 0, 0})), gFront, kClipCross); p.anim = Anim::Accessory; p.ratio = ratio; p.rest = translate(bx, at.y, at.x); p.explode = ex; };
    {
        Mesh m = pulley(rC, bw, true).paint(kMachined);           // light one-piece pulley
        for (int k = 0; k < 6; ++k) { const float g = 2 * kPiF * float(k) / 6; m.append(cylinder(0.0095f, bw * 0.10f, 20).paint(kPlastic), translate(rC * 0.44f * std::cos(g), bw * 0.195f, rC * 0.44f * std::sin(g))); }
        m.append(hexBolt(0.0160f).paint(kSteel), translate(0, bw * 0.20f, 0));
        spinner("crank pulley", std::move(m), crankC, 1, {0.44f, 0, 0});
        m = pulley(rW, bw, true).paint(kDarkSteel); for (int k = 0; k < 4; ++k) { const float g = kPiF / 2 * float(k); m.append(hexBolt(0.005f).paint(kSteel), translate(0.020f * std::cos(g), bw * 0.20f, 0.020f * std::sin(g))); }
        spinner("water pump pulley", std::move(m), pc, rC / rW, {0.44f, 0, -0.12f});
        m = pulley(rI, bw, false).paint(kPlastic); m.append(hexBolt(0.0085f).paint(kSteel), translate(0, bw * 0.20f, 0));
        spinner("belt tensioner", std::move(m), ten, rC / rI, {0.44f, 0.06f, 0});
        m = pulley(rA, bw, true).paint(kDarkSteel); m.append(nut(0.013f).paint(kSteel), translate(0, bw * 0.2f, 0));
        spinner("alternator pulley", std::move(m), alt, rC / rA, {0.44f, 0.06f, -0.14f});
        Part& p = a.part("accessory belt", beltMesh(beltRun({{crankC, rC + 0.001f}, {ten, rI + 0.001f}, {alt, rA + 0.001f}, {pc, rW + 0.001f}}, bx), bw * 0.44f), gFront, kClipCross);
        p.anim = Anim::Belt; p.explode = {0.44f, 0, 0};
    }
    {   // Alternator, and the arm of the tensioner
        Mesh m; const Vec3 o{bx - 0.0200f, alt.y, alt.x}; const float k = 0.80f;
        m.append(lathe({{0, 0}, {0.0480f, 0}, {0.0560f, 0.0060f * k}, {0.0580f, 0.0120f * k}, {0.0580f, 0.0300f * k}, {0.0540f, 0.0340f * k}, {0.0540f, 0.0580f * k}, {0.0580f, 0.0620f * k}, {0.0580f, 0.0800f * k}, {0.0510f, 0.0920f * k}, {0, 0.0940f * k}}, 48).paint(kCastAlu), alignY(o, {-1, 0, 0}));
        for (int j = 0; j < 14; ++j) { const float g = 2 * kPiF * float(j) / 14; for (float x : {0.0040f, 0.0700f}) m.append(box({0.0050f, 0.0030f, 0.0120f}, 0.001f).paint(kPlastic), Xform{{0, std::cos(g), std::sin(g)}, {1, 0, 0}, {0, std::sin(g), -std::cos(g)}, o + Vec3{-x, 0.047f * std::cos(g), 0.047f * std::sin(g)}}); }
        for (float z : {0.0560f, -0.0100f}) { m.append(box({0.0110f, 0.0120f, 0.0200f}, 0.004f).paint(kCastAlu), translate(o + Vec3{-0.0240f, z > 0 ? -0.0300f : 0.0620f, z})); m.append(hexBolt(0.0080f).paint(kSteel), alignY(o + Vec3{-0.0130f, z > 0 ? -0.0300f : 0.0660f, z}, {1, 0, 0})); }
        Part& p = a.part("alternator", std::move(m), gFront, kClipCross); p.explode = {0.22f, 0.06f, -0.18f};
        Sdf t(kCastAlu, kMachined);
        t.capsule(Sdf::Add, {bx - 0.0160f, ten.y, ten.x}, {bx - 0.0170f, 0.0960f, -0.0700f}, 0.0120f, 0.0180f);
        t.cyl(Sdf::Add, {d.frontX + 0.0455f, 0.0960f, -0.0700f}, {bx - 0.0070f, 0.0960f, -0.0700f}, 0.0240f, 0.002f, 0.004f);
        a.part("tensioner arm", meshSdf(t, {0.0018f, 0.0001f}), gFront, kClipCross).explode = {0.38f, 0.05f, 0};
    }

    // --- Oil filter on the exhaust side, over the little cooler that the coolant runs through ---
    {
        const Vec3 o{0.132f, 0.030f, 0.1232f};
        Mesh m = lathe({{0, 0}, {0.0360f, 0}, {0.0385f, 0.0015f}, {0.0385f, 0.0065f}, {0.0360f, 0.0080f}, {0.0360f, 0.0100f}, {0.0385f, 0.0115f}, {0.0385f, 0.0165f}, {0.0360f, 0.0180f}, {0, 0.0180f}}, 48).paint(kMachined);
        m.append(lathe({{0, 0}, {0.0320f, 0}, {0.0335f, 0.0020f}, {0.0335f, 0.0600f}, {0.0300f, 0.0680f}, {0.0180f, 0.0715f}, {0, 0.0720f}}, 14).paint(kBluePaint), translate(0, 0.0180f, 0));
        m.bind(kFieldLump, channel(lump::kOilGallery));
        Part& p = a.part("oil filter and cooler", m.transformed(alignY(o, {0, 0, 1})), gOil, kClipCross, cSteel); p.onEngine = true; p.explode = {0.10f, -0.04f, 0.20f};
    }

    // --- Adapter plate, the Miata's six-speed gearbox, a propeller shaft to the differential between the rear wheels ---
    const Vec3 g0 = v3(L.transaxle), r0 = v3(L.rearDiff);
    const float nose = 0.2150f;                                   // from the rear axle to the flange in front of it
    {
        const float xa = d.rearX - 0.0005f, x0 = xa - 0.0190f, x1 = x0 - 0.1650f, x2 = x1 - 0.3000f, end = g0.x + 0.0040f;
        Sdf ad(kMachined, kMachined);
        ad.cyl(Sdf::Add, {x0, 0.004f, 0}, {xa, 0.004f, 0}, 0.1620f, 0.0010f);
        for (int k = -1; k < 2; k += 2) ad.box(Sdf::Add, translate(0.5f * (x0 + xa), -0.060f, float(k) * 0.1180f), {0.0095f, 0.0420f, 0.0340f}, 0.008f, 0.010f);
        ad.cyl(Sdf::Sub, {x0 - 0.01f, 0.004f, 0}, {xa + 0.01f, 0.004f, 0}, 0.1440f);
        Mesh am = meshSdf(ad, {0.0024f, 0.00013f}); flatten(am);
        for (int k = 0; k < 8; ++k) { const float g = 2 * kPiF * (float(k) + 0.5f) / 8; am.append(hexBolt(0.0080f).paint(kSteel), alignY({x0 - 0.0125f, 0.004f + 0.1530f * std::cos(g), 0.1530f * std::sin(g)}, {-1, 0, 0})); }
        Part& ap = a.part("adapter plate", std::move(am), gDrive, kClip | kCasing, cAlu); ap.onEngine = true; ap.explode = {-0.12f, 0, 0};

        Sdf q(kCastAlu, kMachined);
        q.capsule(Sdf::Add, {x0 - 0.020f, 0.004f, 0}, {x1 + 0.040f, 0, 0}, 0.1500f, 0.1000f);
        q.cyl(Sdf::Add, {x0 - 0.0120f, 0.004f, 0}, {x0, 0.004f, 0}, 0.1600f, 0.002f, 0.010f);
        for (int k = 0; k < 9; ++k) { const float g = 2 * kPiF * float(k) / 9; q.capsule(Sdf::Add, {x0 - 0.010f, 0.004f + 0.1440f * std::cos(g), 0.1440f * std::sin(g)}, {x1 + 0.005f, 0.0920f * std::cos(g), 0.0920f * std::sin(g)}, 0.0052f, 0.0045f, 0.007f); }
        q.half(Sdf::And, {1, 0, 0}, x0).half(Sdf::And, {-1, 0, 0}, -x1);
        q.capsule(Sdf::Sub, {x0 + 0.030f, 0.004f, 0}, {x1 + 0.040f, 0, 0}, 0.1410f, 0.0900f).finish(kCastAlu);
        Part& p = a.part("bell housing", meshSdf(q, {0.0026f, 0.00014f}), gDrive, kClip | kCasing, cAlu); p.onEngine = true; p.explode = {-0.24f, 0, 0};

        Sdf x(kCastAlu, kMachined);
        x.box(Sdf::Add, translate(0.5f * (x1 + x2), -0.0100f, 0), {0.5f * (x1 - x2), 0.0880f, 0.0820f}, 0.0360f);                                  // case
        x.cyl(Sdf::Add, {x1 - 0.0120f, 0, 0}, {x1, 0, 0}, 0.1040f, 0.002f, 0.010f);                                                                // flange to the bell housing
        x.box(Sdf::Add, translate(x2, -0.0100f, 0), {0.0100f, 0.0940f, 0.0880f}, 0.0340f, 0.004f);                                                 // joint of the extension
        x.capsule(Sdf::Add, {x2 - 0.010f, -0.0080f, 0}, {end + 0.0500f, g0.y, 0}, 0.0740f, 0.0440f, 0.020f);
        x.cyl(Sdf::Add, {end, g0.y, 0}, {end + 0.0600f, g0.y, 0}, 0.0410f, 0.0030f, 0.008f);
        for (int k = -3; k <= 3; ++k) x.box(Sdf::Add, translate(0.5f * (x1 + x2) + float(k) * 0.0380f, -0.0100f, 0), {0.0028f, 0.0920f, 0.0860f}, 0.003f, 0.005f);
        x.box(Sdf::Add, translate(x2 - 0.0900f, 0.0620f, 0), {0.0420f, 0.0260f, 0.0330f}, 0.008f, 0.012f);                                         // turret of the gear lever
        x.box(Sdf::Add, translate(end + 0.0900f, -0.0100f, -0.0480f), {0.0480f, 0.0340f, 0.0180f}, 0.005f, 0.010f);                                // seat of the frame that runs to the rear axle
        x.half(Sdf::And, {1, 0, 0}, x1).half(Sdf::And, {-1, 0, 0}, -end);
        Mesh m = meshSdf(x, {0.0024f, 0.00013f});
        flatten(m);
        for (int k = 0; k < 10; ++k) { const float g = 2 * kPiF * (float(k) + 0.5f) / 10, cy = 0.0860f * std::cos(g), cz = 0.0810f * std::sin(g); m.append(hexBolt(0.0062f).paint(kSteel), alignY({x2 - 0.0105f, -0.0100f + cy, cz}, {-1, 0, 0})); }
        const Vec3 lv{x2 - 0.0900f, 0.0860f, 0};
        m.append(lathe({{0, 0}, {0.0290f, 0}, {0.0300f, 0.0020f}, {0.0260f, 0.0100f}, {0.0270f, 0.0160f}, {0.0200f, 0.0240f}, {0.0210f, 0.0300f}, {0.0100f, 0.0400f}, {0, 0.0400f}}, 40).paint(kRubber), translate(lv));
        m.append(cylinder(0.0062f, 0.1500f, 20, 0.001f).paint(kSteel), alignY(lv + Vec3{0, 0.0200f, 0}, {-0.10f, 1, 0}));
        m.append(sphere(0.0230f, 28).paint(kPlastic), translate(lv + Vec3{-0.0165f, 0.1800f, 0}));
        Part& gb = a.part("gearbox", std::move(m), gDrive, 0); gb.onEngine = true; gb.explode = {-0.36f, 0, 0};

        // Propeller shaft with a universal joint at either end
        const auto facing = [](Vec3 o, Vec3 dir) { const Vec3 y = normalize(dir), up = normalize(Vec3{0, 1, 0} - y * y.y); return Xform{cross(y, up), y, up, o}; };
        const Vec3 f1{r0.x + nose, r0.y, r0.z}, j0 = g0 - Vec3{kJoint, 0, 0}, j1 = f1 + Vec3{kJoint, 0, 0};
        const auto turning = [&](const char* n, Mesh w, Xform at, float way, Vec3 ex) {
            Part& z = a.part(n, std::move(w), gDrive, 0);
            z.anim = Anim::Propeller; z.ratio = way; z.rest = at; z.explode = ex;
        };
        turning("gearbox flange", jointFlange(), facing(g0, {-1, 0, 0}), 1, {-0.40f, 0, 0});
        turning("open propeller shaft", propShaft(length(j1 - j0)), facing(j0, j1 - j0), 1, {-0.44f, 0, 0});
        turning("rear axle flange", jointFlange(), facing(f1, {1, 0, 0}), -1, {-0.48f, 0, 0});

        // Rear axle: differential in its casing, and a shaft to either wheel
        Sdf q2(kCastAlu, kMachined);
        q2.cyl(Sdf::Add, r0 - Vec3{0, 0, 0.0620f}, r0 + Vec3{0, 0, 0.0620f}, 0.1000f, 0.0250f);
        q2.cyl(Sdf::Add, r0 - Vec3{0, 0, 0.1200f}, r0 + Vec3{0, 0, 0.1200f}, 0.0480f, 0.0040f, 0.025f);
        q2.capsule(Sdf::Add, r0 + Vec3{0.0600f, 0, 0}, r0 + Vec3{0.1550f, 0, 0}, 0.0780f, 0.0480f, 0.025f);
        q2.cyl(Sdf::Add, r0 + Vec3{0.1300f, 0, 0}, r0 + Vec3{nose - 0.0030f, 0, 0}, 0.0400f, 0.0030f, 0.010f);
        q2.box(Sdf::Add, translate(r0 - Vec3{0.0850f, 0, 0}), {0.0200f, 0.0820f, 0.0820f}, 0.0180f, 0.008f);                                      // rear cover
        for (int k = -2; k <= 2; ++k) q2.box(Sdf::Add, translate(r0 + Vec3{-0.1060f, 0, float(k) * 0.0260f}), {0.0080f, 0.0560f, 0.0025f}, 0.002f, 0.004f);
        q2.box(Sdf::Add, translate(r0 + Vec3{0.1350f, 0.0050f, -0.0620f}), {0.0420f, 0.0360f, 0.0120f}, 0.005f, 0.012f);                          // seat of the frame
        for (int k = -1; k < 2; k += 2) {                                                                                                          // arms that hang it from the subframe
            q2.capsule(Sdf::Add, r0 + Vec3{-0.0500f, 0.0600f, float(k) * 0.0400f}, r0 + Vec3{-0.0600f, 0.0900f, float(k) * 0.2100f}, 0.0220f, 0.0150f, 0.015f);
            q2.cyl(Sdf::Add, r0 + Vec3{-0.0600f, 0.0650f, float(k) * 0.2250f}, r0 + Vec3{-0.0600f, 0.1150f, float(k) * 0.2250f}, 0.0290f, 0.002f, 0.006f);
            q2.cyl(Sdf::Sub, r0 + Vec3{-0.0600f, 0.0500f, float(k) * 0.2250f}, r0 + Vec3{-0.0600f, 0.1300f, float(k) * 0.2250f}, 0.0210f);
        }
        Mesh df = meshSdf(q2, {0.0022f, 0.00013f});
        for (int k = 0; k < 10; ++k) { const float g = 2 * kPiF * (float(k) + 0.5f) / 10; df.append(hexBolt(0.0062f).paint(kSteel), alignY(r0 + Vec3{-0.1048f, clampf(0.0900f * std::sin(g), -0.0720f, 0.0720f), clampf(0.0900f * std::cos(g), -0.0720f, 0.0720f)}, {-1, 0, 0})); }
        for (int k = -1; k < 2; k += 2) df.append(tube(0.0212f, 0.0070f, 0.0560f, 32).paint(kRubber), translate(r0 + Vec3{-0.0600f, 0.0620f, float(k) * 0.2250f}));
        const Vec3 rear{-0.60f, 0, 0};
        a.part("rear differential", std::move(df), gDrive, 0).explode = rear;
        const float hub = 0.700f;
        for (int e = 0; e < 2; ++e) {
            const float side = e ? -1.0f : 1.0f;
            Part& h = a.part(e ? "left drive shaft" : "right drive shaft", driveShaft(hub - 0.1200f), gDrive, 0);
            h.anim = Anim::HalfShaft; h.idx = e; h.rest = alignY(r0 + Vec3{0, 0, side * 0.1200f}, {0, 0, side}); h.explode = rear + Vec3{0, 0, side * 0.20f};
        }

        // The Miata's power plant frame: a pressed channel of aluminium that keeps gearbox and differential in line
        const Vec3 a0{end + 0.0420f, g0.y + 0.002f, -0.0700f}, a1{r0.x + 0.0950f, r0.y + 0.005f, -0.0780f}, u = normalize(a1 - a0), up = normalize(Vec3{0, 1, 0} - u * u.y), out = cross(u, up);
        const float hl = 0.5f * length(a1 - a0) + 0.0480f, side = out.z < 0 ? 1.0f : -1.0f;
        const Xform w{u, up, out, (a0 + a1) * 0.5f};
        Sdf pf(kMachined, kMachined);
        pf.box(Sdf::Add, w, {hl, 0.0430f, 0.0030f}, 0.0015f);
        for (int k = -1; k < 2; k += 2) pf.box(Sdf::Add, w * translate(0, float(k) * 0.0410f, side * 0.0160f), {hl, 0.0028f, 0.0170f}, 0.0015f, 0.003f);
        for (int k = -4; k <= 4; ++k) pf.cyl(Sdf::Sub, w.point({float(k) * 0.092f, 0, -0.02f}), w.point({float(k) * 0.092f, 0, 0.02f}), 0.0240f);
        Mesh pm = meshSdf(pf, {0.0024f, 0.00012f}); flatten(pm);
        for (int e = -1; e < 2; e += 2) for (int k = -1; k < 2; k += 2) pm.append(hexBolt(0.0090f).paint(kSteel), alignY(w.point({float(e) * (hl - 0.0480f) + float(k) * 0.0260f, 0, side * 0.0028f}), out * side));
        a.part("power plant frame", std::move(pm), gDrive, 0).explode = {-0.44f, 0, -0.20f};
    }
    {   // Starter motor on the left, below the intake manifold
        Mesh m; const Vec3 o{d.rearX + 0.0140f, 0.0300f, -0.1480f};
        m.append(lathe({{0, 0}, {0.0300f, 0}, {0.0340f, 0.004f}, {0.0340f, 0.0950f}, {0.0300f, 0.1050f}, {0, 0.1080f}}, 36).paint(kDarkSteel), alignY(o, {1, 0, 0}));
        m.append(lathe({{0, 0}, {0.0170f, 0}, {0.0185f, 0.003f}, {0.0185f, 0.0620f}, {0, 0.0640f}}, 28).paint(kMachined), alignY(o + Vec3{0.010f, 0.0480f, 0.0140f}, {1, 0, 0}));
        m.append(cylinder(0.0045f, 0.014f, 12).paint(kCopper), alignY(o + Vec3{0.074f, 0.0540f, 0.0140f}, {1, 0, 0}));
        Part& p = a.part("starter motor", std::move(m), gDrive, 0); p.onEngine = true; p.explode = {0.06f, -0.06f, -0.20f};
    }
    {   // Mounts down to the subframe, one on either side
        Mesh m = mount({0.0700f, -0.0780f, 0.2350f}, {1, 0, 0}, {0.0700f, -0.0250f, 0.1200f});
        m.append(mount({0.0700f, -0.0780f, -0.2350f}, {1, 0, 0}, {0.0700f, -0.0250f, -0.1200f}));
        a.part("engine mounts", std::move(m), gDrive, kClipCross).explode = {0, -0.10f, 0};
    }
    {   // Ignition wiring in the channel of the cover
        Mesh loom; std::vector<Vec3> trunk;
        const float y = d.valve(0).cam.y + 0.0430f;
        for (int i = 0; i < d.cylinders; ++i) {
            const Vec3 e{d.cylX(i) + 0.0060f, y - 0.0050f, -0.0270f}, k{d.cylX(i) - 0.010f, y + 0.0040f, -0.0350f};
            trunk.push_back(k);
            loom.append(sweep(spline({e, lerp(e, k, 0.5f) + Vec3{0, 0.004f, 0}, k + Vec3{-0.012f, 0, 0}}, 0.004f), [](float) { return 0.0028f; }, 0, 8).paint(kPlastic));
        }
        trunk.push_back(trunk.back() + Vec3{-0.055f, -0.004f, 0.004f}); trunk.push_back(trunk.back() + Vec3{-0.035f, -0.060f, 0.020f}); trunk.push_back(trunk.back() + Vec3{-0.060f, -0.050f, 0.060f});
        loom.append(sweep(spline(trunk, 0.006f), [](float) { return 0.0055f; }, 0, 12).paint(kPlastic));
        loom.append(box({0.0130f, 0.0085f, 0.0180f}, 0.002f).paint(kPlastic), translate(trunk.back() + Vec3{-0.004f, -0.004f, 0.008f}));
        a.part("ignition harness", std::move(loom), gCovers, kClipCross).explode = {0, 0.50f, 0};
    }
    a.part("coolant hoses", std::move(hoses), gCooling, 0).explode = {0.34f, 0, 0};
    a.part("coolant clamps", std::move(clamps), gCooling, 0).explode = {0.34f, 0, 0};

    // --- Display stand ---
    Stand st{{}, fy};
    const auto puck = [&](Vec3 p) { st.m.append(cylinder(0.024f, 0.026f, 28, 0.003f).paint(kRubber), translate(p)); st.m.append(cylinder(0.028f, 0.004f, 28, 0.001f).paint(kSteel), translate(p + Vec3{0, 0.024f, 0})); };
    const struct { float x, under, z0, z1; } cradle[2] = {{0.1300f, -0.1000f, -0.30f, 0.30f}, {d.rearX - 0.3000f, -0.0980f, -0.24f, 0.12f}};
    for (const auto& q : cradle) {
        const float by = q.under - 0.0400f;
        st.post(q.x, q.z0, by); st.post(q.x, q.z1, by); st.beam({q.x, by, q.z0 - 0.010f}, {q.x, by, q.z1 + 0.010f}, 0.0125f);
        for (float z : {-0.055f, 0.055f}) puck({q.x, by + 0.0125f, z});
    }
    for (int k = -1; k < 2; k += 2) {                             // radiator, the ends of the drive shafts, and the rear axle between them
        const Vec3 q = f.point({float(k) * W * 0.36f, -H * 0.5f - 0.0080f, 0});
        st.post(q.x, q.z, q.y - 0.0120f); st.m.append(cylinder(0.016f, 0.014f, 20, 0.002f).paint(kRubber), translate(q + Vec3{0, -0.0140f, 0}));
        const float hz = float(k) * 0.6860f;
        st.post(r0.x, hz, r0.y - 0.0480f); st.m.append(tube(0.0480f, 0.0182f, 0.0120f, 40).paint(kRubber), alignY({r0.x, r0.y, hz - 0.0060f}, {0, 0, 1}));
        st.post(r0.x, r0.z + float(k) * 0.1500f, r0.y - 0.1360f);
    }
    st.beam({r0.x, r0.y - 0.1360f, r0.z - 0.1600f}, {r0.x, r0.y - 0.1360f, r0.z + 0.1600f}, 0.0125f); puck({r0.x, r0.y - 0.1260f, r0.z});
    st.post(g0.x + 0.0450f, g0.z, g0.y - 0.0460f);                // end of the gearbox
    st.post(et.x, et.z, et.y - 0.0780f);
    const Vec3 sn = v3(L.snorkel[0]);                             // the intake pipe, just before its filter
    st.post(sn.x - 0.040f, sn.z + 0.028f, sn.y - 0.0300f);
    a.part("display stand", std::move(st.m), gStand, 0);
    floorPart(c);
}

}  // namespace geo
