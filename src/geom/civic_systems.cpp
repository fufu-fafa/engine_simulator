// Around the K24 in the Civic: radiator in the nose, belt drive, oil filter, gearbox with its differential behind the
// engine, drive shafts to the front wheels, mounts, wiring and the display stand.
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

void buildCivicSystems(BuildContext& c) {
    const Datums& d = c.d;
    const v10::EngineSpec& s = c.s;
    const v10::Layout& L = c.lay;
    Assembly& a = c.a;
    const float fy = float(L.floorY), D = d.deck;
    Mesh hoses, clamps;
    const auto along = [](int base, float len, float f0, float f1) { return [=](const Vertex& v) { return float(base) + mixf(f0, f1, clampf(v.u / len, 0, 1)) * 23.0f; }; };

    // --- Radiator across the nose, its fan towards the engine ---
    const float W = float(s.radWidth), H = float(s.radHeight), T = float(s.radDepth);
    const Xform f{{-1, 0, 0}, {0, 1, 0}, {0, 0, -1}, v3(L.radiator[0])};          // local z faces the wind, local x points to the left of the car
    {
        Part& p = a.part("radiator core", coreMesh(W, H, T), gCooling, 0);
        p.rest = f; p.idx = 1; p.explode = {0, 0, -0.34f};
        for (auto& v : a.meshes.back().v) if (v.mat == kRadCore) v.u = 1.0f - v.u;        // hot coolant comes in on the left
        Sdf q(kMachined, kMachined);
        for (int e = -1; e < 2; e += 2) {
            q.box(Sdf::Add, translate(float(e) * (W * 0.5f + 0.0190f), 0, 0), {0.0200f, H * 0.5f + 0.0060f, T * 0.5f + 0.0060f}, 0.012f);
            q.box(Sdf::Add, translate(0, float(e) * (H * 0.5f + 0.0040f), 0), {W * 0.5f, 0.0035f, T * 0.5f + 0.0020f}, 0.001f);
        }
        q.cyl(Sdf::Add, {W * 0.5f + 0.0190f, H * 0.5f - 0.040f, -T * 0.4f}, {W * 0.5f + 0.0190f, H * 0.5f - 0.040f, -T * 0.5f - 0.0620f}, 0.0165f, 0.001f, 0.006f);
        q.cyl(Sdf::Add, {-W * 0.5f - 0.0190f, -H * 0.5f + 0.040f, -T * 0.4f}, {-W * 0.5f - 0.0190f, -H * 0.5f + 0.040f, -T * 0.5f - 0.0620f}, 0.0165f, 0.001f, 0.006f);
        q.cyl(Sdf::Add, {W * 0.5f + 0.0190f, H * 0.5f, 0}, {W * 0.5f + 0.0190f, H * 0.5f + 0.0240f, 0}, 0.0165f, 0.001f, 0.004f);
        Mesh tk = meshSdf(q, {0.0021f, 0.00012f}); tk.bind(kFieldLump, channel(lump::kRadOut));
        tk.append(lathe({{0, 0}, {0.0240f, 0}, {0.0250f, 0.002f}, {0.0250f, 0.0100f}, {0.0190f, 0.0140f}, {0, 0.0145f}}, 32).paint(kStainless), translate(W * 0.5f + 0.0190f, H * 0.5f + 0.0230f, 0));
        a.part("radiator tanks", std::move(tk), gCooling, 0).rest = f; a.parts.back().explode = {0, 0, -0.34f};
        const float fr = H * 0.5f - 0.0220f, x0 = 0.080f;
        Sdf sh(kPlastic, kPlastic);
        sh.cyl(Sdf::Add, {x0, 0, -T * 0.5f - 0.0520f}, {x0, 0, -T * 0.5f - 0.0020f}, fr + 0.0090f, 0.002f);
        for (int k = 0; k < 4; ++k) { const float g = kPiF * (0.25f + 0.5f * float(k)); sh.capsule(Sdf::Add, {x0 + fr * std::cos(g), fr * std::sin(g), -T * 0.5f - 0.0070f}, {x0 + 1.32f * fr * std::cos(g), 1.09f * fr * std::sin(g), -T * 0.5f - 0.0050f}, 0.0060f, 0.0060f, 0.006f); }
        sh.cyl(Sdf::Sub, {x0, 0, -T * 0.5f - 0.08f}, {x0, 0, -T * 0.5f + 0.02f}, fr + 0.0045f);
        for (int j = 0; j < 5; ++j) { const float g = 2 * kPiF * float(j) / 5 + 0.3f; sh.capsule(Sdf::Add, {x0 + 0.03f * std::cos(g), 0.03f * std::sin(g), -T * 0.5f - 0.0470f}, {x0 + (fr + 0.006f) * std::cos(g + 0.25f), (fr + 0.006f) * std::sin(g + 0.25f), -T * 0.5f - 0.0470f}, 0.0042f, 0.0038f, 0.004f); }
        sh.cyl(Sdf::Add, {x0, 0, -T * 0.5f - 0.0660f}, {x0, 0, -T * 0.5f - 0.0400f}, 0.0420f, 0.004f, 0.004f);
        a.part("fan shroud", meshSdf(sh, {0.0022f, 0.00013f, 28, 0.0009f, false}), gCooling, 0).rest = f; a.parts.back().explode = {0, 0, -0.22f};
        Part& fn = a.part("cooling fan", fanMesh(fr), gCooling, 0);
        fn.anim = Anim::Fan; fn.idx = 0; fn.rest = f * translate(x0, 0, -T * 0.5f - 0.0260f) * Xform{{1, 0, 0}, {0, 0, -1}, {0, 1, 0}, {}}; fn.explode = {0, 0, -0.14f};
    }

    // --- Coolant: out of the head at the gearbox end, back in at the pump on the front of the block ---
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
        const Vec3 h0 = o + Vec3{-0.050f, 0.0055f, -0.048f}, h1 = f.point({W * 0.5f + 0.0190f, H * 0.5f - 0.040f, -T * 0.5f - 0.0500f});
        const Path hp = spline({h0, h0 + Vec3{-0.012f, 0.001f, -0.046f}, h0 + Vec3{-0.030f, -0.012f, -0.140f}, h1 + Vec3{-0.006f, 0.030f, 0.120f}, h1 + Vec3{0, 0.002f, 0.036f}, h1});
        hose(hoses, clamps, hp, 0.0195f, along(lump::kHot, hp.len, 0, 1));
        const Vec3 c0 = f.point({-W * 0.5f - 0.0190f, -H * 0.5f + 0.040f, -T * 0.5f - 0.0500f}), c1 = pump + Vec3{-0.052f, -0.052f, -0.006f};
        const Path cp = spline({c0, c0 + Vec3{0, 0.002f, 0.036f}, c0 + Vec3{-0.012f, 0.012f, 0.130f}, c1 + Vec3{0.075f, -0.062f, -0.080f}, c1 + Vec3{0.008f, -0.042f, -0.012f}, c1});
        hose(hoses, clamps, cp, 0.0195f, along(lump::kCold, cp.len, 0, 1));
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
    const Vec3 et = v3(L.vent) + Vec3{0, -0.085f, 0};             // coolant bottle at the bulkhead
    {
        Mesh m = lathe({{0, -0.0750f}, {0.0360f, -0.0750f}, {0.0400f, -0.0700f}, {0.0400f, 0.0600f}, {0.0350f, 0.0680f}, {0.0200f, 0.0700f}, {0.0200f, 0.0790f}, {0, 0.0790f}}, 44).paint(kMachined);
        m.append(lathe({{0, 0}, {0.0230f, 0}, {0.0240f, 0.002f}, {0.0240f, 0.0120f}, {0.0200f, 0.0150f}, {0, 0.0150f}}, 28).paint(kPlastic), translate(0, 0.0780f, 0));
        for (float y : {-0.040f, 0.030f}) m.append(ring(0.0402f, 0.0022f, 44, 10).paint(kDarkSteel), translate(0, y, 0));
        m.bind(kFieldLump, channel(lump::kMix));
        a.part("coolant bottle", std::move(m), gCooling, 0).rest = translate(et); a.parts.back().explode = {-0.10f, 0.14f, 0.10f};
        const Vec3 cap = f.point({W * 0.5f + 0.0190f, H * 0.5f + 0.0180f, -0.0160f});
        hose(hoses, clamps, spline({et + Vec3{0, 0.050f, -0.040f}, et + Vec3{-0.010f, 0.054f, -0.080f}, {-0.560f, 0.270f, -0.190f}, {-0.420f, 0.262f, -0.390f}, cap + Vec3{0, 0.012f, 0.050f}, cap}), 0.0062f, channel(lump::kMix));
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

    // --- Gearbox to the left of the engine, differential behind it, a shaft to each front wheel ---
    const Vec3 g0 = v3(L.transaxle);                              // on the axis of the drive shafts
    {
        const float x0 = d.rearX - 0.0125f, x1 = x0 - 0.1050f;
        Sdf q(kCastAlu, kMachined);
        q.capsule(Sdf::Add, {x0 - 0.020f, 0.004f, 0}, {x1 + 0.040f, 0.002f, 0.012f}, 0.1500f, 0.1180f);
        q.cyl(Sdf::Add, {x0 - 0.0130f, 0.004f, 0}, {x0, 0.004f, 0}, 0.1580f, 0.002f, 0.010f);
        for (int k = 0; k < 9; ++k) { const float g = 2 * kPiF * float(k) / 9; q.capsule(Sdf::Add, {x0 - 0.010f, 0.004f + 0.1440f * std::cos(g), 0.1440f * std::sin(g)}, {x1 + 0.005f, 0.002f + 0.1080f * std::cos(g), 0.012f + 0.1080f * std::sin(g)}, 0.0052f, 0.0045f, 0.007f); }
        q.half(Sdf::And, {1, 0, 0}, x0).half(Sdf::And, {-1, 0, 0}, -x1);
        q.capsule(Sdf::Sub, {x0 + 0.030f, 0.004f, 0}, {x1 + 0.040f, 0.002f, 0.012f}, 0.1410f, 0.1080f).finish(kCastAlu);
        Part& p = a.part("bell housing", meshSdf(q, {0.0026f, 0.00014f}), gDrive, kClip | kCasing, cAlu); p.onEngine = true; p.explode = {-0.22f, 0, 0};

        Sdf x(kCastAlu, kMachined);
        x.box(Sdf::Add, translate(x1 - 0.0950f, 0.0020f, 0.0300f), {0.0980f, 0.0920f, 0.1000f}, 0.0400f);
        x.cyl(Sdf::Add, {x1 - 0.0120f, 0.0020f, 0.0120f}, {x1, 0.0020f, 0.0120f}, 0.1210f, 0.002f, 0.010f);                                       // flange to the bell housing
        x.box(Sdf::Add, translate(x1 - 0.2020f, 0.0060f, 0.0260f), {0.0170f, 0.0760f, 0.0860f}, 0.0150f, 0.006f);                                    // end cover
        x.cyl(Sdf::Add, {g0.x - 0.0050f, g0.y, g0.z}, {g0.x + 0.0850f, g0.y, g0.z}, 0.1060f, 0.0180f, 0.030f);                                    // final drive
        x.cyl(Sdf::Add, {g0.x - 0.0450f, g0.y, g0.z}, {g0.x + 0.1250f, g0.y, g0.z}, 0.0480f, 0.0060f, 0.020f);
        for (int k = -2; k <= 2; ++k) x.box(Sdf::Add, translate(x1 - 0.0950f + float(k) * 0.0360f, 0.0020f, 0.0300f), {0.0030f, 0.0965f, 0.1045f}, 0.003f, 0.005f);
        for (int k = 0; k < 8; ++k) { const float g = 2 * kPiF * float(k) / 8 + 0.2f; x.capsule(Sdf::Add, {g0.x + 0.0850f, g0.y + 0.0400f * std::cos(g), g0.z + 0.0400f * std::sin(g)}, {g0.x + 0.0800f, g0.y + 0.0980f * std::cos(g), g0.z + 0.0980f * std::sin(g)}, 0.0045f, 0.0045f, 0.006f); }
        x.box(Sdf::Add, translate(x1 - 0.0780f, 0.0980f, 0.0140f), {0.0480f, 0.0160f, 0.0400f}, 0.006f, 0.006f);                                    // shift tower
        x.half(Sdf::And, {1, 0, 0}, std::max(x1, g0.x + 0.1250f));
        Mesh m = meshSdf(x, {0.0024f, 0.00013f});
        flatten(m);
        for (int k = 0; k < 10; ++k) { const float g = 2 * kPiF * float(k) / 10; m.append(hexBolt(0.0066f).paint(kSteel), alignY({x1 - 0.2185f, 0.0060f + 0.0660f * std::cos(g), 0.0260f + 0.0760f * std::sin(g)}, {-1, 0, 0})); }
        for (int k = 0; k < 2; ++k) { m.append(cylinder(0.0085f, 0.0420f, 20, 0.001f).paint(kSteel), translate(x1 - 0.0560f - 0.0440f * float(k), 0.1120f, 0.0140f)); m.append(box({0.0060f, 0.0035f, 0.0260f}, 0.0015f).paint(kDarkSteel), translate(x1 - 0.0560f - 0.0440f * float(k), 0.1520f, 0.0300f)); }
        Part& t = a.part("gearbox", std::move(m), gDrive, 0); t.onEngine = true; t.explode = {-0.40f, 0, 0};

        const float hub = 0.700f, left = g0.x - 0.0450f, right = 0.2150f;
        for (int e = 0; e < 2; ++e) {
            Part& h = a.part(e ? "left drive shaft" : "right drive shaft", driveShaft(e ? hub + left : hub - right), gDrive, 0);
            h.anim = Anim::HalfShaft; h.idx = e; h.rest = alignY({e ? left : right, g0.y, g0.z}, {e ? -1.0f : 1.0f, 0, 0}); h.explode = {e ? -0.52f : 0.24f, 0, 0};
        }
        Part& i = a.part("intermediate shaft", lathe({{0, 0}, {0.0140f, 0}, {0.0140f, right - g0.x - 0.1200f}, {0, right - g0.x - 0.1200f}}, 32).paint(kSteel), gDrive, 0);
        i.anim = Anim::HalfShaft; i.idx = 0; i.rest = alignY({g0.x + 0.1200f, g0.y, g0.z}, {1, 0, 0});
        Sdf b(kCastAlu, kMachined);                               // its bearing on the back of the block
        b.cyl(Sdf::Add, {right - 0.0420f, g0.y, g0.z}, {right - 0.0160f, g0.y, g0.z}, 0.0330f, 0.002f);
        b.capsule(Sdf::Add, {right - 0.0290f, g0.y, g0.z - 0.020f}, {right - 0.0420f, -0.010f, 0.1120f}, 0.0120f, 0.0110f, 0.008f);
        b.cyl(Sdf::Sub, {right - 0.06f, g0.y, g0.z}, {right + 0.01f, g0.y, g0.z}, 0.0142f);
        Part& r = a.part("shaft bearing", meshSdf(b, {0.0018f, 0.0001f}), gDrive, 0); r.onEngine = true;
    }
    {   // Starter motor at the front, below the intake manifold
        Mesh m; const Vec3 o{d.rearX + 0.0140f, 0.0300f, -0.1480f};
        m.append(lathe({{0, 0}, {0.0300f, 0}, {0.0340f, 0.004f}, {0.0340f, 0.0950f}, {0.0300f, 0.1050f}, {0, 0.1080f}}, 36).paint(kDarkSteel), alignY(o, {1, 0, 0}));
        m.append(lathe({{0, 0}, {0.0170f, 0}, {0.0185f, 0.003f}, {0.0185f, 0.0620f}, {0, 0.0640f}}, 28).paint(kMachined), alignY(o + Vec3{0.010f, 0.0480f, 0.0140f}, {1, 0, 0}));
        m.append(cylinder(0.0045f, 0.014f, 12).paint(kCopper), alignY(o + Vec3{0.074f, 0.0540f, 0.0140f}, {1, 0, 0}));
        Part& p = a.part("starter motor", std::move(m), gDrive, 0); p.onEngine = true; p.explode = {0.06f, -0.06f, -0.20f};
    }
    {   // Billet mounts: chain end, gearbox, and one behind that takes the engine's twist
        Mesh m = mount({0.3300f, 0.2150f, 0.0450f}, {0, 0, 1}, {0.2400f, 0.1980f, 0.0300f});
        m.append(mount({d.rearX - 0.2450f, 0.1750f, -0.0450f}, {0, 0, 1}, {d.rearX - 0.2300f, 0.1060f, -0.0250f}));
        m.append(mount({-0.1500f, -0.1180f, 0.2600f}, {1, 0, 0}, {-0.2300f, -0.0900f, 0.1700f}));
        a.part("engine mounts", std::move(m), gDrive, kClipCross).explode = {0, 0.10f, 0};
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
    a.part("coolant hoses", std::move(hoses), gCooling, 0).explode = {0, 0, -0.34f};
    a.part("coolant clamps", std::move(clamps), gCooling, 0).explode = {0, 0, -0.34f};

    // --- Display stand ---
    Stand st{{}, fy};
    const auto puck = [&](Vec3 p) { st.m.append(cylinder(0.024f, 0.026f, 28, 0.003f).paint(kRubber), translate(p)); st.m.append(cylinder(0.028f, 0.004f, 28, 0.001f).paint(kSteel), translate(p + Vec3{0, 0.024f, 0})); };
    const struct { float x, under, z0, z1; } cradle[2] = {{0.1300f, -0.1000f, -0.30f, 0.30f}, {d.rearX - 0.2050f, -0.0905f, -0.30f, 0.33f}};
    for (const auto& q : cradle) {
        const float by = q.under - 0.0400f;
        st.post(q.x, q.z0, by); st.post(q.x, q.z1, by); st.beam({q.x, by, q.z0 - 0.010f}, {q.x, by, q.z1 + 0.010f}, 0.0125f);
        for (float z : {-0.055f, 0.055f}) puck({q.x, by + 0.0125f, z});
    }
    for (int k = -1; k < 2; k += 2) {                             // radiator, and the ends of the drive shafts
        const Vec3 q = f.point({float(k) * W * 0.36f, -H * 0.5f - 0.0080f, 0});
        st.post(q.x, q.z, q.y - 0.0120f); st.m.append(cylinder(0.016f, 0.014f, 20, 0.002f).paint(kRubber), translate(q + Vec3{0, -0.0140f, 0}));
        const float hx = float(k) * 0.6860f;
        st.post(hx, g0.z, g0.y - 0.0480f); st.m.append(tube(0.0480f, 0.0182f, 0.0120f, 40).paint(kRubber), alignY({hx - 0.0060f, g0.y, g0.z}, {1, 0, 0}));
    }
    st.post(et.x, et.z, et.y - 0.0780f);
    const Vec3 sn = v3(L.snorkel[0]);
    st.post(sn.x - 0.10f, sn.z + 0.05f, sn.y - 0.010f); st.beam({sn.x - 0.10f, sn.y - 0.010f, sn.z + 0.05f}, {sn.x - 0.030f, sn.y - 0.010f, sn.z + 0.05f}, 0.0070f);
    a.part("display stand", std::move(st.m), gStand, 0);
    floorPart(c);
}

}  // namespace geo
