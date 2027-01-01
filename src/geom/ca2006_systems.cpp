// What the Cosworth is bolted to and fed by, after the Williams FW28: pumps along both sides of the sump, the carbon oil tank ahead of the
// engine, radiators in the side pods, the bottle of compressed gas for the valves, a seven-speed gearbox with real gears that carries the rear
// axle, and the stand under it all.
#include "ca2006.h"
#include "fittings.h"
#include "rotating.h"
#include "../render/renderer.h"

namespace geo {

using gfx::kCasing;
using gfx::kClip;
using gfx::kClipCross;

namespace { using CL = Ca2006Lines; }

void buildCa2006Systems(BuildContext& c) {
    const Datums& d = c.d;
    const v10::EngineSpec& s = c.s;
    const v10::Layout& L = c.lay;
    const CL l(d);
    Assembly& a = c.a;
    Mesh hoses, clamps, lines;
    const auto along = [](int base, float len, float f0, float f1) { return [=](const Vertex& v) { return float(base) + mixf(f0, f1, clampf(v.u / len, 0, 1)) * 23.0f; }; };
    const auto on = [&](const char* n, Mesh m, int group, uint32_t flags, int cap, Vec3 ex) -> Part& { Part& p = a.part(n, std::move(m), group, flags, cap); p.onEngine = true; p.explode = ex; return p; };

    // --- Pumps, driven from the front: on the right the oil's pressure pump and the scavenge pumps that suck the sump empty, on the left the water pump
    // in front and more scavenge pumps behind it ---
    const float x1 = d.half - 0.0040f;
    for (int b = 0; b < 2; ++b) {
        const Vec3 p = l.pump[b]; const float side = b ? -1.0f : 1.0f;
        Mesh m;
        const float from = b ? x1 - 0.0780f : x1 - 0.0120f; const int n = b ? 4 : 6;
        for (int k = 0; k < n; ++k) {
            const float w = b == 0 && k == 0 ? 0.0420f : 0.0300f, x = from - (b == 0 && k > 0 ? 0.0440f + 0.0320f * float(k - 1) : 0.0320f * float(k));
            m.append(lathe({{0, 0}, {0.0270f, 0}, {0.0290f, 0.0016f}, {0.0290f, w - 0.0016f}, {0.0270f, w}, {0, w}}, 40).paint(k & 1 ? kMachined : kCastAlu), alignY({x, p.y, p.z}, {-1, 0, 0}));
            for (int j = 0; j < 4; ++j) { const float g = kPiF / 4 + kPiF / 2 * float(j); m.append(cylinder(0.0042f, w + 0.0010f, 12, 0.0005f).paint(kDarkSteel), alignY({x, p.y + 0.0270f * std::cos(g), p.z + 0.0270f * std::sin(g)}, {-1, 0, 0})); }
            m.append(cylinder(0.0105f, 0.0260f, 20, 0.001f).paint(kMachined), alignY({x - 0.5f * w, p.y, p.z - side * 0.0250f}, {0, 0, -side}));                    // a short way into the sump
        }
        m.bind(kFieldLump, channel(b ? lump::kOilReturn : lump::kOilTank));
        on(b ? "scavenge pumps" : "oil pumps", std::move(m), gOil, kClipCross, cSteel, {0, -0.20f, side * 0.16f});
    }
    const Vec3 wp = CL::at(x1 - 0.0360f, l.pump[1]);
    {   // Water pump: volute with an outlet to either bank
        Sdf q(kCastAlu, kMachined);
        q.cyl(Sdf::Add, wp + Vec3{-0.0260f, 0, 0}, wp + Vec3{0.0340f, 0, 0}, 0.0300f, 0.003f);
        q.torus(Sdf::Add, alignY(wp + Vec3{0.0020f, 0, 0}, {1, 0, 0}), 0.0290f, 0.0135f, 0.006f);
        q.capsule(Sdf::Add, wp + Vec3{0.0020f, 0.0280f, -0.0080f}, wp + Vec3{-0.0020f, 0.0600f, -0.0010f}, 0.0135f, 0.0125f, 0.007f);
        q.cyl(Sdf::Add, wp + Vec3{-0.0100f, 0, -0.0200f}, wp + Vec3{-0.0100f, -0.0020f, -0.0620f}, 0.0190f, 0.001f, 0.008f);
        for (int k = 0; k < 6; ++k) { const float g = 2 * kPiF * float(k) / 6; q.cyl(Sdf::Add, wp + Vec3{0.0100f, 0.0310f * std::cos(g), 0.0310f * std::sin(g)}, wp + Vec3{0.0300f, 0.0310f * std::cos(g), 0.0310f * std::sin(g)}, 0.0052f, 0.0008f, 0.003f); }
        Mesh m = meshSdf(q, {0.0017f, 0.0001f}); m.bind(kFieldLump, channel(lump::kPumpIn));
        on("water pump", std::move(m), gCooling, kClipCross, cAlu, {0, -0.16f, -0.22f});
    }

    // --- Radiators, one in each side pod, leaning into the wind; the blowers of the garage stand in front of them ---
    const float W = float(s.radWidth), H = float(s.radHeight), T = float(s.radDepth);
    Vec3 inPort[2], outPort[2], portDir[2];
    Stand st{{}, float(L.floorY)}, wet{{}, float(L.floorY)}, oily{{}, float(L.floorY)};      // what holds the radiators and the oil's vessels vanishes with them
    for (int k = 0; k < 2; ++k) {
        const float side = k ? -1.0f : 1.0f, yaw = float(L.radiatorYaw), ib = side;
        const Vec3 n = normalize({std::cos(yaw), 0, side * std::sin(yaw)}), up{0, 1, 0}, wd = cross(up, n);      // n faces the wind; wd points inboard on the right
        const Xform f{wd, up, n, v3(L.radiator[k])};
        const Vec3 ex{0.22f, 0, side * 0.42f};
        Part& p = a.part(k ? "left radiator core" : "right radiator core", coreMesh(W, H, T), gCooling, 0);
        p.rest = f; p.idx = k + 1; p.explode = ex;
        if (k == 0) for (auto& v : a.meshes.back().v) if (v.mat == kRadCore) v.u = 1.0f - v.u;                      // the water comes in at the inboard end
        Sdf q(kMachined, kMachined);
        for (int e = -1; e < 2; e += 2) { q.box(Sdf::Add, translate(float(e) * (W * 0.5f + 0.0150f), 0, 0), {0.0165f, H * 0.5f + 0.005f, T * 0.5f + 0.005f}, 0.011f); q.box(Sdf::Add, translate(0, float(e) * (H * 0.5f + 0.0030f), 0), {W * 0.5f, 0.0030f, T * 0.5f + 0.0020f}, 0.001f); }
        for (float y : {H * 0.5f - 0.050f, -H * 0.5f + 0.050f}) q.cyl(Sdf::Add, {ib * (W * 0.5f + 0.012f), y, 0}, {ib * (W * 0.5f + 0.0640f), y, 0}, 0.0170f, 0.001f, 0.006f);
        Mesh tk = meshSdf(q, {0.0021f, 0.00012f}); tk.bind(kFieldLump, channel(lump::kRadOut + 2 * k));
        a.part("radiator tanks", std::move(tk), gCooling, 0).rest = f; a.parts.back().explode = ex;
        inPort[k] = f.point({ib * (W * 0.5f + 0.0520f), H * 0.5f - 0.050f, 0}); outPort[k] = f.point({ib * (W * 0.5f + 0.0520f), -H * 0.5f + 0.050f, 0}); portDir[k] = wd * ib;
        // Blower: a fan in a short duct on a stand of its own
        const float fr = 0.1500f, z0 = T * 0.5f + 0.1100f;
        Sdf sh(kPlastic, kPlastic);
        sh.cyl(Sdf::Add, {0, 0, z0 - 0.0500f}, {0, 0, z0 + 0.0500f}, fr + 0.0100f, 0.002f); sh.torus(Sdf::Add, alignY({0, 0, z0 + 0.0480f}, {0, 0, 1}), fr + 0.0110f, 0.0060f, 0.003f);
        sh.cyl(Sdf::Sub, {0, 0, z0 - 0.08f}, {0, 0, z0 + 0.08f}, fr + 0.0055f);
        for (int j = 0; j < 4; ++j) { const float g = kPiF / 2 * float(j) + 0.3f; sh.capsule(Sdf::Add, {0.025f * std::cos(g), 0.025f * std::sin(g), z0 + 0.0320f}, {(fr + 0.008f) * std::cos(g + 0.2f), (fr + 0.008f) * std::sin(g + 0.2f), z0 + 0.0320f}, 0.0040f, 0.0036f, 0.004f); }
        sh.cyl(Sdf::Add, {0, 0, z0 + 0.0180f}, {0, 0, z0 + 0.0440f}, 0.0400f, 0.004f, 0.004f);
        a.part("garage blower", meshSdf(sh, {0.0024f, 0.00014f, 28, 0.0009f, false}), gCooling, 0).rest = f; a.parts.back().explode = ex * 1.35f;
        Part& fn = a.part("cooling fan", fanMesh(fr), gCooling, 0);
        fn.anim = Anim::Fan; fn.idx = k; fn.rest = f * translate(0, 0, z0 - 0.0060f) * Xform{{1, 0, 0}, {0, 0, -1}, {0, 1, 0}, {}}; fn.explode = ex * 1.25f;
        for (int e = -1; e < 2; e += 2) {
            const Vec3 g = f.point({float(e) * 0.1000f, 0, z0}); wet.post(g.x, g.z, g.y - 0.1180f);
            const Vec3 h = f.point({float(e) * W * 0.34f, -H * 0.5f - 0.0060f, 0}); wet.post(h.x, h.z, h.y - 0.0100f); wet.m.append(cylinder(0.0140f, 0.0120f, 20, 0.002f).paint(kRubber), translate(h + Vec3{0, -0.0120f, 0}));
        }
    }

    // --- Water: out of the front of either head, round the outside to its radiator, and back below to the pump ---
    for (int b = 0; b < 2; ++b) {
        const float side = b ? -1.0f : 1.0f;
        const Xform k = d.bankMirror(b);
        const Vec3 h0 = k.point({d.half - 0.0300f, d.deck + 0.0260f, d.exFlange.z - 0.0280f}), dir = normalize(k.dir({0.20f, 0.15f, 1.0f}));
        Mesh el = lathe({{0, 0}, {0.0200f, 0}, {0.0210f, 0.002f}, {0.0210f, 0.0070f}, {0.0165f, 0.0100f}, {0.0160f, 0.0340f}, {0, 0.0340f}}, 32).paint(kMachined);
        el.bind(kFieldLump, channel(lump::kMix));
        on("water outlets", el.transformed(alignY(h0 + dir * 0.0180f, dir)), gCooling, kClipCross, cAlu, k.Y * 0.16f);
        const Vec3 w0 = h0 + dir * 0.0440f;
        const Path hot = spline({w0, w0 + dir * 0.030f + Vec3{0.018f, 0, 0}, {0.330f, 0.150f, side * 0.265f}, inPort[b] + portDir[b] * 0.050f + Vec3{-0.012f, 0.004f, 0}, inPort[b]});
        hose(hoses, clamps, hot, 0.0185f, along(lump::kHot, hot.len, 0, 1));
        const Vec3 in = wp + Vec3{-0.0100f, -0.0020f, -0.0600f};
        const Path cold = b ? spline({outPort[1], outPort[1] + portDir[1] * 0.040f, {0.280f, -0.110f, -0.330f}, in + Vec3{0.020f, -0.004f, -0.050f}, in})
                            : spline({outPort[0], outPort[0] + portDir[0] * 0.040f, {0.345f, -0.125f, 0.200f}, {0.335f, -0.135f, 0.0f}, {0.310f, -0.120f, -0.200f}, in + Vec3{0.012f, -0.030f, -0.045f}, in + Vec3{-0.004f, -0.014f, -0.004f}});
        hose(hoses, clamps, cold, 0.0185f, along(lump::kCold, cold.len, 0, 1));
    }
    const Vec3 et = v3(L.vent) + Vec3{0, -0.0900f, 0};
    {   // Header tank with the relief valve that the rules prescribe: 3.75 bar
        Mesh m = lathe({{0, -0.0600f}, {0.0360f, -0.0600f}, {0.0400f, -0.0540f}, {0.0400f, 0.0540f}, {0.0350f, 0.0620f}, {0.0190f, 0.0660f}, {0.0190f, 0.0740f}, {0, 0.0740f}}, 44).paint(kMachined);
        m.bind(kFieldLump, channel(lump::kMix));
        m.append(lathe({{0, 0}, {0.0220f, 0}, {0.0230f, 0.002f}, {0.0230f, 0.0110f}, {0.0180f, 0.0150f}, {0, 0.0155f}}, 32).paint(kRedPaint), translate(0, 0.0730f, 0));
        a.part("header tank", std::move(m), gCooling, 0).rest = translate(et); a.parts.back().explode = {0.06f, 0.10f, -0.16f};
        const Vec3 h0 = d.bankMirror(1).point({d.half - 0.0650f, d.deck + 0.0300f, d.exFlange.z - 0.0100f});
        hose(hoses, clamps, spline({et + Vec3{-0.0100f, -0.0570f, 0.0100f}, et + Vec3{-0.0200f, -0.0950f, 0.0200f}, lerp(et, h0, 0.6f) + Vec3{0.02f, -0.060f, 0}, h0 + Vec3{0.012f, -0.006f, -0.040f}, h0}), 0.0075f, channel(lump::kMix));
        wet.post(et.x, et.z, et.y - 0.0640f);
    }
    a.part("coolant hoses", std::move(hoses), gCooling, 0).explode = {0.06f, 0, 0};
    a.part("coolant clamps", std::move(clamps), gCooling, 0).explode = {0.06f, 0, 0};

    // --- Oil: a carbon tank in the niche between engine and fuel cell, its cooler in the right side pod ---
    const Vec3 ot = v3(L.oilTank), oc = v3(L.oilCooler);
    {
        Mesh m = lathe({{0, -0.1650f}, {0.0300f, -0.1650f}, {0.0640f, -0.1350f}, {0.0700f, -0.1240f}, {0.0700f, 0.1450f}, {0.0640f, 0.1600f}, {0.0360f, 0.1720f}, {0, 0.1740f}}, 64).paint(kCarbon);
        for (float y : {-0.1180f, 0.1380f}) m.append(tube(0.0716f, 0.0696f, 0.0100f, 64, 0.0005f).paint(kMachined), translate(0, y, 0));
        m.append(lathe({{0, 0}, {0.0250f, 0}, {0.0265f, 0.0030f}, {0.0265f, 0.0150f}, {0.0230f, 0.0190f}, {0, 0.0190f}}, 36).paint(kMachined), translate(0, 0.1710f, 0));
        m.bind(kFieldLump, channel(lump::kOilTank));
        a.part("oil tank", std::move(m), gOil, kClipCross, cResin).rest = translate(ot); a.parts.back().explode = {0.34f, 0, 0};
        const Xform g = translate(oc) * rotY(kPiF / 2);     // local z looks ahead
        Part& o = a.part("oil cooler core", coreMesh(0.300f, 0.110f, 0.040f), gOil, 0);
        o.rest = g; o.idx = 3; o.explode = {0.05f, -0.10f, 0.20f};
        Mesh t;
        for (int e = -1; e < 2; e += 2) { t.append(box({0.0120f, 0.0600f, 0.0230f}, 0.006f).paint(kMachined), translate(float(e) * 0.1610f, 0, 0)); t.append(cylinder(0.0095f, 0.0280f, 24, 0.001f).paint(kMachined), alignY({float(e) * 0.1610f, 0.0360f, -0.0200f}, {0, 0, -1})); }
        t.bind(kFieldLump, channel(lump::kOilReturn));
        a.part("oil cooler tanks", std::move(t), gOil, 0).rest = g; a.parts.back().explode = {0.05f, -0.10f, 0.20f};
        const Vec3 ci = g.point({-0.1610f, 0.0360f, -0.0480f}), co = g.point({0.1610f, 0.0360f, -0.0480f}), sp = CL::at(-0.0500f, l.pump[0]), pp = CL::at(x1 - 0.0300f, l.pump[0]);
        braided(lines, {sp + Vec3{0, -0.0270f, 0.0060f}, sp + Vec3{0.0040f, -0.0560f, 0.0120f}, {0.030f, -0.1050f, 0.200f}, {0.150f, -0.1150f, 0.330f}, ci + Vec3{-0.060f, 0.002f, 0}, ci}, 0.0100f, lump::kOilReturn);      // well below the headers
        braided(lines, {co, co + Vec3{-0.040f, 0.006f, 0}, {0.270f, 0.000f, 0.260f}, ot + Vec3{-0.020f, 0.110f, 0.120f}, ot + Vec3{0, 0.1200f, 0.0660f}}, 0.0100f, lump::kOilTank);
        braided(lines, {ot + Vec3{0, -0.1600f, 0.0100f}, ot + Vec3{-0.010f, -0.2050f, 0.040f}, {0.330f, -0.0980f, 0.150f}, pp + Vec3{0.060f, -0.034f, 0.050f}, pp + Vec3{0, -0.0100f, 0.0270f}}, 0.0120f, lump::kOilTank);
        a.part("oil lines", std::move(lines), gOil, 0).explode = {0.10f, -0.05f, 0};
        for (int k = -1; k < 2; k += 2) oily.post(oc.x, oc.z + float(k) * 0.1100f, oc.y - 0.0600f);
        oily.post(ot.x, ot.z, ot.y - 0.1660f);
    }
    {   // Compressed gas for the valve springs: a bottle, its regulator, and a thin line to each head
        const Vec3 at{0.3550f, 0.2350f, -0.1650f};
        Mesh m = lathe({{0, -0.0850f}, {0.0120f, -0.0850f}, {0.0260f, -0.0740f}, {0.0300f, -0.0600f}, {0.0300f, 0.0600f}, {0.0260f, 0.0740f}, {0.0110f, 0.0840f}, {0.0110f, 0.0960f}, {0, 0.0960f}}, 44).paint(kCarbon).transformed(alignY(at, {-1, 0, 0}));
        m.append(cylinder(0.0125f, 0.0120f, 28, 0.001f).paint(kMachined), alignY(at + Vec3{-0.0800f, 0, 0}, {-1, 0, 0}));
        m.append(box({0.0150f, 0.0130f, 0.0160f}, 0.003f).paint(kMachined), translate(at + Vec3{-0.1040f, 0, 0}));
        for (float x : {-0.0350f, 0.0350f}) m.append(tube(0.0318f, 0.0298f, 0.0080f, 44, 0.0005f).paint(kMachined), alignY(at + Vec3{x - 0.0040f, 0, 0}, {1, 0, 0}));
        for (int b = 0; b < 2; ++b) {
            const Vec3 e = d.bankMirror(b).point({d.half - 0.0200f, d.deck + 0.0620f, d.valve(0).pivot.z - 0.0120f}), o = at + Vec3{-0.1040f, b ? -0.0120f : 0.0120f, 0};
            m.append(sweep(spline({o, o + Vec3{-0.004f, b ? -0.018f : 0.018f, 0}, lerp(o, e, 0.6f) + Vec3{0.012f, 0.012f, 0}, e + Vec3{0.010f, 0.020f, 0}, e}), [](float) { return 0.0024f; }, 0, 10).paint(kBraid));
        }
        a.part("gas bottle and lines", std::move(m), gValvetrain, 0).explode = {0.12f, 0.20f, 0.10f};
        st.post(at.x + 0.0350f, at.z, at.y - 0.0310f);
    }
    {   // Alternator in the back of the vee, turned by a quill from the gears in front
        Mesh m = lathe({{0, 0}, {0.0260f, 0}, {0.0285f, 0.0025f}, {0.0285f, 0.0700f}, {0.0260f, 0.0730f}, {0.0120f, 0.0740f}, {0.0120f, 0.0820f}, {0, 0.0820f}}, 40).paint(kDarkSteel).transformed(alignY({-0.0550f, 0.1530f, 0}, {-1, 0, 0}));
        for (int k = 0; k < 16; ++k) { const float g = 2 * kPiF * float(k) / 16; m.append(box({0.0240f, 0.0016f, 0.0010f}, 0.0004f).paint(kMachined), Xform{{1, 0, 0}, {0, std::cos(g), std::sin(g)}, {0, -std::sin(g), std::cos(g)}, {-0.0910f, 0.1530f + 0.0288f * std::cos(g), 0.0288f * std::sin(g)}}); }
        m.append(cylinder(0.0050f, d.half - 0.0100f + 0.0550f, 18, 0.0006f).paint(kSteel), alignY({-0.0550f, 0.1530f, 0}, {1, 0, 0}));
        on("alternator", std::move(m), gFront, kClipCross, cSteel, {0, 0.17f, 0});
    }

    // --- Gearbox: the casing carries the suspension and the wing, and inside it are seven pairs of gears, all in mesh all the time ---
    const Vec3 up = l.upper; const float xAxle = float(L.rearAxleX), yAxle = float(L.transaxle.y), xIn = l.xBox;
    const float g0 = xIn - 0.0180f, pitchG = 0.0265f, wG = 0.0060f, xBevel = g0 - 6 * pitchG - 0.0400f, rb = 0.0215f, rc = rb * float(CL::kCrown) / float(CL::kBevel), xCross = xBevel - 0.0060f - rc;
    {
        Sdf q(kMagnesium, kMachined);
        const float x0 = d.rearX - 0.0004f + 0.0040f;
        const auto body = [&](Sdf::Mode m, float in) {
            q.begin();
            q.prism(Sdf::Add, Xform{{0, 0, 1}, {0, 1, 0}, {-1, 0, 0}, {0.5f * (x0 + xIn), 0, 0}}, {{-0.0700f + in, -0.0600f + in}, {0.0700f - in, -0.0600f + in}, {0.1080f - in, 0.0100f}, {0.1000f - in, 0.1500f - in}, {-0.1000f + in, 0.1500f - in}, {-0.1080f + in, 0.0100f}}, 0.5f * (x0 - xIn) + (in > 0 ? -in : 0.0f), 0.014f);
            q.capsule(Sdf::Add, {xIn + 0.020f, 0.0380f, 0}, {xCross, 0.0420f, 0}, 0.1020f - in, 0.0840f - in, in > 0 ? 0.0f : 0.030f);
            q.capsule(Sdf::Add, {xIn, 0.0900f, 0}, {xCross, 0.0860f, 0}, 0.0760f - in, 0.0780f - in, in > 0 ? 0.0f : 0.020f);
            q.cyl(Sdf::Add, {xAxle, yAxle, -0.0900f + in}, {xAxle, yAxle, 0.0900f - in}, 0.1020f - in, 0.010f, in > 0 ? 0.0f : 0.030f);
            q.end(m);
        };
        body(Sdf::Add, 0);
        q.cyl(Sdf::Add, {xAxle, yAxle, -0.1180f}, {xAxle, yAxle, 0.1180f}, 0.0560f, 0.004f, 0.012f);
        q.cyl(Sdf::Add, {xCross, up.y, -0.0980f}, {xCross, up.y, 0.0980f}, 0.0380f, 0.004f, 0.010f);
        // Pick-up points of the wishbones, the crash structure's seat behind, ribs between
        for (int e = -1; e < 2; e += 2) for (const Vec3& p : {Vec3{xIn - 0.030f, 0.1280f, 0.0820f}, Vec3{xIn - 0.030f, -0.0350f, 0.0800f}, Vec3{xAxle + 0.040f, 0.1180f, 0.0760f}, Vec3{xAxle + 0.050f, -0.0600f, 0.0720f}}) q.box(Sdf::Add, translate(p.x, p.y, float(e) * p.z), {0.0190f, 0.0120f, 0.0200f}, 0.004f, 0.010f);
        q.cyl(Sdf::Add, {xAxle - 0.0800f, 0.0400f, 0}, {xAxle - 0.1240f, 0.0400f, 0}, 0.0640f, 0.003f, 0.020f);
        for (int k = 0; k < 5; ++k) q.torus(Sdf::Add, alignY({mixf(xIn - 0.010f, xCross + 0.030f, float(k) / 4), 0.0400f, 0}, {1, 0, 0}), mixf(0.1000f, 0.0880f, float(k) / 4), 0.0040f, 0.006f);
        q.half(Sdf::And, {1, 0, 0}, x0);
        body(Sdf::Sub, 0.0050f); q.finish(kCastAlu);
        q.box(Sdf::Add, translate(xIn + 0.0030f, 0.0400f, 0), {0.0040f, 0.0980f, 0.0930f}, 0.001f, 0.003f);       // wall between clutch and gears
        q.box(Sdf::Add, translate(xBevel + 0.0230f, 0.0400f, 0), {0.0040f, 0.1000f, 0.0880f}, 0.001f, 0.003f);
        for (const Vec3& p : {Vec3{}, up}) q.cyl(Sdf::Sub, {xBevel - 0.02f, p.y, p.z}, {xIn + 0.05f, p.y, p.z}, 0.0160f);
        q.cyl(Sdf::Sub, {xAxle, yAxle, -0.2f}, {xAxle, yAxle, 0.2f}, 0.0400f);
        q.half(Sdf::And, {1, 0, 0}, x0);
        Mesh m = meshSdf(q, {0.0025f, 0.00014f}); flatten(m);
        for (int e = -1; e < 2; e += 2) for (const Vec3& p : {Vec3{0, 0.0160f, 0.1120f}}) m.append(nut(0.0090f).paint(kSteel), alignY({x0 - 0.0120f, p.y, float(e) * p.z}, {-1, 0, 0}));
        on("gearbox casing", std::move(m), gDrive, kClip | kCasing, cAlu, {-0.30f, 0, 0});
    }
    const Vec3 low{-0.30f, -0.20f, 0};
    const float dist = length(up); const Vec2 A = yz({}), B = yz(up);
    Mesh in = cylinder(0.0110f, (l.xClutch0 - 0.0100f) - (xBevel + 0.0200f), 28, 0.0008f).paint(kSteel).transformed(alignY({xBevel + 0.0200f, 0, 0}, {1, 0, 0}));
    for (int g = 0; g < 7; ++g) {                           // first gear at the back, where the bearings are closest
        const float x = g0 - pitchG * float(6 - g), mod = 2 * dist / float(CL::kGearIn[g] + CL::kGearOut[g]), pa = std::atan2(B.y - A.y, B.x - A.x);
        in.append(extrude(spur(CL::kGearIn[g], mod, pa), 2 * wG, 0.0005f, {circle(0.0109f, 28)}).paint(kSteel), translate(x - wG, 0, 0) * kAlongX);
        std::vector<std::vector<Vec2>> h = {circle(0.0125f, 32)};
        for (int k = 0; k < 6; ++k) { const float q = 2 * kPiF * float(k) / 6; h.push_back(circle(0.0052f, 18, {0.0235f * std::cos(q), 0.0235f * std::sin(q)})); }
        Mesh m = extrude(spur(CL::kGearOut[g], mod, meshPhase(CL::kGearIn[g], pa, CL::kGearOut[g], A, B)), 2 * wG, 0.0005f, h).paint(kDarkSteel).transformed(translate(x - wG, 0, 0) * kAlongX);
        m.bind(kFieldLump, channel(lump::kOilGallery));
        Part& q = on("gearbox gear", std::move(m), gDrive, kClipCross, cSteel, low); q.anim = Anim::ClutchHub; q.ratio = float(CL::kGearIn[g]) / float(CL::kGearOut[g]); q.rest = translate(up);
        if (g % 2 == 0 && g < 6) {                          // dog rings between each two gears: with one on either side of a gear, the next is in before the last is out
            Mesh ring0 = tube(0.0300f, 0.0128f, 0.0070f, 40, 0.0006f).paint(kMachined).transformed(alignY({x + 0.5f * pitchG - 0.0035f, 0, 0}, {1, 0, 0}));
            for (int k = 0; k < 6; ++k) { const float w = 2 * kPiF * float(k) / 6 + 0.3f; ring0.append(box({0.0062f, 0.0032f, 0.0045f}, 0.0008f).paint(kMachined), rotX(w) * translate(x + 0.5f * pitchG, 0.0235f, 0)); }
            Part& r = on("gearbox gear", std::move(ring0), gDrive, kClipCross, cSteel, low); r.anim = Anim::Output; r.ratio = 1; r.rest = translate(up);
        }
    }
    in.bind(kFieldLump, channel(lump::kOilGallery));
    { Part& q = on("gearbox input shaft", std::move(in), gDrive, kClipCross, cSteel, low); q.anim = Anim::ClutchHub; q.ratio = -1; }
    {   // Output shaft with the bevel pinion; crown wheel and the last pinion on the cross shaft; the big gear on the axle
        const auto bevel = [&](float r, float face, float len, int teeth) {      // truncated cone with teeth, axis +Y, its wide end at y = 0
            Mesh m = lathe({{0.0100f, -0.0050f}, {r - 0.0030f, -0.0050f}, {r - 0.0018f, 0.0f}, {r - 0.0018f - face, len}, {0.0100f, len}}, 56).paint(kSteel);
            for (int k = 0; k < teeth; ++k) { const float g = 2 * kPiF * float(k) / float(teeth); const Vec3 p{(r - 0.0010f) * std::cos(g), 0, (r - 0.0010f) * std::sin(g)}, q{(r - 0.0010f - face) * std::cos(g), len, (r - 0.0010f - face) * std::sin(g)}, t = normalize(q - p), n = normalize(cross(t, cross(Vec3{std::cos(g), 0, std::sin(g)}, t))); m.append(box({0.55f * kPiF * r / float(teeth) * 0.75f, 0.5f * length(q - p), 0.0020f}, 0.0004f).paint(kSteel), Xform{cross(t, n), t, n, (p + q) * 0.5f}); }
            return m;
        };
        Mesh m = cylinder(0.0120f, (xIn - 0.0060f) - xBevel, 28, 0.0008f).paint(kSteel).transformed(alignY({xBevel, 0, 0}, {1, 0, 0}));
        m.append(bevel(rb, 0.0060f, 0.0140f, CL::kBevel), alignY({xBevel + 0.0060f, 0, 0}, {-1, 0, 0}));
        Part& o = on("gearbox output shaft", std::move(m), gDrive, kClipCross, cSteel, low); o.anim = Anim::Output; o.ratio = 1; o.rest = translate(up);
        const float md = 2 * std::sqrt(CL::sqr(xCross - xAxle) + CL::sqr(up.y - yAxle)) / float(CL::kDrop + CL::kAxle);
        const Xform toZ{{1, 0, 0}, {0, 0, 1}, {0, -1, 0}, {}};      // local Y onto Z
        const auto cog = [&](int teeth, float phase, float w, std::vector<std::vector<Vec2>> h) { return extrude(spur(teeth, md, phase), 2 * w, 0.0006f, h).paint(kSteel).transformed(Xform{{1, 0, 0}, {0, 0, 1}, {0, 1, 0}, {0, -w, 0}}); };      // drawn in (x, z) of a frame whose Y is its axis
        const Vec2 P{xCross, -up.y}, Q{xAxle, -yAxle};
        const float pd = std::atan2(Q.y - P.y, Q.x - P.x);
        Mesh x = cylinder(0.0140f, 0.1560f, 28, 0.0008f).paint(kSteel).transformed(translate(0, -0.0780f, 0));
        x.append(bevel(rc, 0.0140f, 0.0060f, CL::kCrown), translate(0, -rb - 0.0060f, 0));
        x.append(cog(CL::kDrop, pd, 0.0100f, {circle(0.0139f, 32)}), translate(0, 0.0400f, 0));
        Part& r = on("bevel gears", std::move(x), gDrive, kClipCross, cSteel, low); r.anim = Anim::Propeller; r.ratio = float(CL::kBevel) / float(CL::kCrown); r.rest = Xform{toZ.X, toZ.Y, toZ.Z, {xCross, up.y, 0}};
        std::vector<std::vector<Vec2>> h = {circle(0.0300f, 48)}; for (int k = 0; k < 8; ++k) { const float g = 2 * kPiF * float(k) / 8; h.push_back(circle(0.0110f, 24, {0.0560f * std::cos(g), 0.0560f * std::sin(g)})); }
        Mesh w = cog(CL::kAxle, meshPhase(CL::kDrop, pd, CL::kAxle, P, Q), 0.0090f, h);
        w.append(lathe({{0.0200f, -0.0900f}, {0.0380f, -0.0900f}, {0.0420f, -0.0860f}, {0.0420f, 0.0060f}, {0.0301f, 0.0060f}, {0.0301f, 0.0100f}, {0.0200f, 0.0100f}}, 48).paint(kDarkSteel));      // the differential beside it
        Part& t = on("differential", w.transformed(translate(0, 0.0400f, 0)), gDrive, kClipCross, cSteel, low); t.anim = Anim::Propeller; t.ratio = -float(CL::kBevel * CL::kDrop) / float(CL::kCrown * CL::kAxle); t.rest = Xform{toZ.X, toZ.Y, toZ.Z, {xAxle, yAxle, 0}};
    }
    for (int e = 0; e < 2; ++e) {
        Mesh h = lathe({{0, 0}, {0.0370f, 0}, {0.0370f, 0.0180f}, {0.0420f, 0.0220f}, {0.0420f, 0.0420f}, {0.0340f, 0.0480f}, {0.0240f, 0.0560f}, {0.0150f, 0.0640f}, {0.0150f, 0.4100f}, {0.0240f, 0.4180f}, {0.0340f, 0.4260f}, {0.0400f, 0.4320f}, {0.0400f, 0.4640f}, {0.0200f, 0.4680f}, {0.0200f, 0.5000f}, {0, 0.5000f}}, 40).paint(kTitanium);
        for (int k = 0; k < 6; ++k) { const float g = 2 * kPiF * float(k) / 6; h.append(capScrew(0.0055f).paint(kSteel), translate(0.0330f * std::cos(g), 0.0415f, 0.0330f * std::sin(g))); }
        Part& p = a.part("half shaft", std::move(h), gDrive, 0); p.anim = Anim::HalfShaft; p.idx = e; p.rest = alignY({xAxle, yAxle, e ? -0.1190f : 0.1190f}, {0, 0, e ? -1.0f : 1.0f}); p.explode = {-0.30f, 0, e ? -0.20f : 0.20f};
        st.post(xAxle, (e ? -1.0f : 1.0f) * 0.6050f, yAxle - 0.0300f); st.m.append(tube(0.0290f, 0.0210f, 0.0260f, 36).paint(kRubber), alignY({xAxle, yAxle, (e ? -1.0f : 1.0f) * 0.5920f}, {0, 0, e ? -1.0f : 1.0f}));
    }

    // --- Loom along both covers, and the stand: it holds the engine where the chassis would ---
    Mesh loom;
    for (int b = 0; b < 2; ++b) {
        const float y = d.valve(0).cam.y + 0.0300f, side = b ? -1.0f : 1.0f;
        std::vector<Vec3> trunk{d.cyl(b).point({b ? -0.0600f : 0.0600f, y - 0.0040f, 0.0300f})};
        for (int t = 0; t < d.throws; ++t) {
            const Xform q = d.cyl(2 * t + b);
            const Vec3 e = q.point({0, y - 0.0005f, 0.0220f}), k = q.point({0, y - 0.0020f, 0.0340f}) + Vec3{-0.0200f, 0, 0};
            trunk.push_back(k);
            loom.append(sweep(spline({e, lerp(e, k, 0.5f) + q.dir({0, 0.002f, 0.002f}), k + Vec3{-0.010f, 0, 0}}, 0.004f), [](float) { return 0.0026f; }, 0, 8).paint(kPlastic));
        }
        trunk.erase(trunk.begin());
        trunk.push_back(trunk.back() + Vec3{-0.0500f, -0.0040f, 0}); trunk.push_back(trunk.back() + Vec3{-0.0500f, -0.0500f, -side * 0.0100f});
        loom.append(sweep(spline(trunk, 0.006f), [](float) { return 0.0048f; }, 0, 12).paint(kPlastic));
    }
    a.part("ignition harness", std::move(loom), gCovers, kClipCross).explode = {0, 0.40f, 0};
    for (float x : {d.half - 0.0300f, -d.half + 0.0300f}) {
        const float by = -CL::kFloor - 0.0420f;
        for (int k = -1; k < 2; k += 2) { st.post(x, float(k) * 0.2300f, by); st.m.append(cylinder(0.0170f, 0.0280f, 28, 0.003f).paint(kRubber), translate(x, by + 0.0125f, float(k) * 0.0460f)); }
        st.beam({x, by, -0.2400f}, {x, by, 0.2400f}, 0.0125f);
    }
    a.part("display stand", std::move(st.m), gStand, 0);
    a.part("radiator stands", std::move(wet.m), gCooling, 0);
    a.part("oil system stands", std::move(oily.m), gOil, 0);
    floorPart(c);
}

}  // namespace geo
