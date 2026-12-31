// Around the BMW's engine: wet clutch, gearbox shafts with the real numbers of teeth, the chain to the rear sprocket, radiator with
// its fans, oil cooler, water pump, starter, and the stand that carries it all.
#include "fittings.h"
#include "rotating.h"
#include "s1000rr.h"
#include "../render/renderer.h"

namespace geo {

using gfx::kCasing;
using gfx::kClip;
using gfx::kClipCross;

void buildS1000rrSystems(BuildContext& c) {
    const Datums& d = c.d;
    const v10::EngineSpec& s = c.s;
    const v10::Layout& L = c.lay;
    const S1000rrLines l(d);
    Assembly& a = c.a;
    const auto oil = channel(lump::kOilGallery);

    // --- Wet clutch, geared straight to the crank and so turning against it ---
    const float ph = std::atan2(l.clutch.z, l.clutch.y), len = l.xBasket1 - l.xBasket0, rb = 0.0640f;
    {   // Gear and basket with nine friction plates
        std::vector<std::vector<Vec2>> h = {circle(0.0200f, 36)};
        for (int k = 0; k < 6; ++k) { const float g = 2 * kPiF * float(k) / 6 + 0.2f; h.push_back(circle(0.0085f, 24, {0.0460f * std::cos(g), 0.0460f * std::sin(g)})); }
        Mesh m = extrude(spur(S1000rrLines::kClutch, l.module, meshPhase(S1000rrLines::kPinion, ph, S1000rrLines::kClutch, {}, yz(l.clutch))), 2 * l.gearW, 0.0006f, h).paint(kSteel).transformed(translate(l.xPinion - l.gearW, 0, 0) * kAlongX);
        m.append(tube(0.0240f, 0.0162f, l.xBasket0 - l.xPinion + 0.0120f, 40).paint(kSteel), alignY({l.xPinion - 0.0070f, 0, 0}, {1, 0, 0}));
        m.append(lathe({{0.0164f, 0}, {rb + 0.0060f, 0}, {rb + 0.0065f, 0.0010f}, {rb + 0.0065f, 0.0050f}, {0.0300f, 0.0050f}, {0.0164f, 0.0040f}}, 72).paint(kMachined), alignY({l.xBasket0, 0, 0}, {1, 0, 0}));
        for (int k = 0; k < 24; ++k) { const float g = 2 * kPiF * float(k) / 24; m.append(box({0.5f * len - 0.0030f, 0.0028f, 0.0052f}, 0.0008f).paint(kMachined), rotX(g) * translate(l.xBasket0 + 0.5f * len + 0.0015f, rb + 0.0034f, 0)); }
        for (int k = 0; k < 9; ++k) m.append(clutchPlate(rb - 0.0012f, 0.0480f, 0.0026f, 24, true).paint(kBrass), translate(l.xBasket0 + 0.0070f + 0.0043f * float(k), 0, 0) * kAlongX);
        m.bind(kFieldLump, oil);
        Part& p = a.part("wet clutch, basket", std::move(m), gDrive, kClipCross, cSteel);
        p.anim = Anim::Accessory; p.ratio = -1.0f / float(s.primaryGear); p.rest = translate(l.clutch); p.onEngine = true; p.explode = {0.17f, 0, 0};
    }
    const auto hubPart = [&](const char* n, Mesh m, Vec3 at, float r, Vec3 ex) -> Part& { Part& p = a.part(n, std::move(m), gDrive, kClipCross, cSteel); p.anim = Anim::ClutchHub; p.ratio = r; p.rest = translate(at); p.explode = ex; p.onEngine = true; return p; };
    {   // Hub with its steel plates, pressure plate and springs: they turn with the gearbox
        Mesh m = tube(0.0460f, 0.0165f, 0.0400f, 64, 0.0010f).paint(kMachined).transformed(alignY({l.xBasket0 + 0.0060f, 0, 0}, {1, 0, 0}));
        for (int k = 0; k < 9; ++k) m.append(clutchPlate(0.0590f, 0.0480f, 0.0014f, 24, false).paint(kSteel), translate(l.xBasket0 + 0.0097f + 0.0043f * float(k), 0, 0) * kAlongX);
        const float xp = l.xBasket0 + 0.0470f;
        m.append(lathe({{0.0100f, 0}, {0.0600f, 0}, {0.0605f, 0.0010f}, {0.0605f, 0.0035f}, {0.0560f, 0.0050f}, {0.0100f, 0.0050f}}, 72).paint(kMachined), alignY({xp, 0, 0}, {1, 0, 0}));
        for (int k = 0; k < 5; ++k) {
            const float g = 2 * kPiF * float(k) / 5 + 0.13f; const Vec3 at{xp + 0.0010f, 0.0330f * std::cos(g), 0.0330f * std::sin(g)};
            m.append(helix(0.0080f, 0.0010f, 0.0080f, 3.6f, 7, 18).paint(kSpring), alignY(at + Vec3{0.0040f, 0, 0}, {1, 0, 0}));
            m.append(hexBolt(0.0050f).paint(kSteel), alignY(at + Vec3{0.0110f, 0, 0}, {1, 0, 0}));
        }
        hubPart("wet clutch, hub", std::move(m), l.clutch, 1, {0.24f, 0, 0});
    }

    // --- Gearbox ---
    {
        static constexpr int in[6] = {17, 22, 22, 22, 25, 23}, out[6] = {45, 46, 38, 33, 34, 29};       // [P]
        static constexpr int place[6] = {0, 4, 2, 3, 1, 5};      // which gear sits where, from the left
        const float x0 = -d.half + 0.0260f, x1 = l.xPinion - 0.0360f;
        Mesh shaft = cylinder(0.0105f, l.xBasket1 - 0.0080f + d.half - 0.0120f, 28).paint(kSteel).transformed(alignY({-d.half + 0.0120f, 0, 0}, {1, 0, 0}));
        gearPairs(c, shaft, in, out, place, l.clutch, l.out, x0, x1 - x0, -1, {0, -0.06f, 0.16f});
        shaft.bind(kFieldLump, oil);
        hubPart("gearbox input shaft", std::move(shaft), l.clutch, 1, {0, 0.04f, 0.14f});
        Mesh m = cylinder(0.0115f, x1 + 0.0200f - (l.xSprocket - 0.0140f), 28).paint(kSteel).transformed(alignY({l.xSprocket - 0.0140f, 0, 0}, {1, 0, 0}));
        float r0;
        m.append(extrude(driveSprocket(S1000rrLines::kDrivePitch, S1000rrLines::kSmall, r0), 0.0058f, 0.0008f, {circle(0.0114f, 28)}).paint(kSteel), translate(l.xSprocket + 0.0029f, 0, 0) * kToCrank);
        m.append(nut(0.0180f).paint(kDarkSteel), alignY({l.xSprocket - 0.0030f, 0, 0}, {-1, 0, 0}));
        Part& q = a.part("gearbox output shaft", std::move(m), gDrive, kClipCross, cSteel); q.anim = Anim::Output; q.ratio = -1; q.rest = translate(l.out); q.onEngine = true; q.explode = {0, -0.06f, 0.16f};
        finalDrive(c, l.out, l.rear, l.xSprocket, S1000rrLines::kDrivePitch, S1000rrLines::kSmall, S1000rrLines::kBig, -1, -1);
    }

    // --- Water radiator with two fans behind it, oil cooler below ---
    Mesh hoses, clamps;
    const auto along = [](int base, float whole, float f0, float f1) { return [=](const Vertex& v) { return float(base) + mixf(f0, f1, clampf(v.u / whole, 0, 1)) * 23.0f; }; };
    const float W = float(s.radWidth), H = float(s.radHeight), T = float(s.radDepth);
    const Xform about = rotY(kPiF), f = translate(v3(L.radiator[0])) * about * rotX(0.16f), g = translate(v3(L.oilCooler)) * about * rotX(0.42f);      // local z faces the wind, local x points left
    const Vec3 inlet{-W * 0.5f - 0.0140f, H * 0.5f - 0.040f, -T * 0.5f - 0.0400f}, outlet{W * 0.5f + 0.0140f, -H * 0.5f + 0.045f, -T * 0.5f - 0.0400f};
    bikeRadiator(c, f, g, inlet, outlet, {0, 0, -1});
    {
        Mesh lines;
        for (int e = -1; e < 2; e += 2) {
            const Vec3 p = g.point({float(e) * 0.1350f, 0.0350f, -0.0420f}), q{-float(e) * 0.1420f, l.sumpTop - 0.0300f, -0.0300f};
            braided(lines, {p, p + Vec3{0, 0.004f, 0.040f}, lerp(p, q, 0.55f) + Vec3{-float(e) * 0.030f, 0, 0}, q + Vec3{-float(e) * 0.030f, 0, -0.040f}, q}, 0.0080f, e > 0 ? lump::kOilReturn : lump::kOilTank);
        }
        a.part("oil lines", std::move(lines), gOil, 0).explode = {0, -0.06f, -0.10f};
    }
    {   // Pump low on the left, for oil and water alike; thermostat at the back of the head, on the right
        const Vec3 pump{l.xL - 0.0020f, -0.0420f, 0.0640f};
        Sdf q(kCastAlu, kMachined);
        q.cyl(Sdf::Add, pump, pump + Vec3{-0.0220f, 0, 0}, 0.0290f, 0.003f);
        q.torus(Sdf::Add, alignY(pump + Vec3{-0.0130f, 0, 0}, {1, 0, 0}), 0.0225f, 0.0098f, 0.006f);
        q.cyl(Sdf::Add, pump + Vec3{-0.0200f, 0, 0}, pump + Vec3{-0.0480f, -0.0040f, -0.0060f}, 0.0130f, 0.001f, 0.006f);
        q.capsule(Sdf::Add, pump + Vec3{-0.0130f, 0.0150f, 0.0150f}, pump + Vec3{0.0020f, 0.0480f, 0.0060f}, 0.0105f, 0.0100f, 0.006f);
        Mesh m = meshSdf(q, {0.0017f, 0.0001f}); m.bind(kFieldLump, channel(lump::kPumpIn));
        for (int k = 0; k < 5; ++k) { const float w = 2 * kPiF * float(k) / 5; m.append(hexBolt(0.0042f).paint(kSteel), alignY(pump + Vec3{-0.0218f, 0.0225f * std::cos(w), 0.0225f * std::sin(w)}, {-1, 0, 0})); }
        Part& p = a.part("water pump", std::move(m), gCooling, kClipCross); p.onEngine = true; p.explode = {-0.18f, -0.04f, 0};
        const Vec3 c0 = f.point(outlet), c1 = pump + Vec3{-0.0480f, -0.0040f, -0.0060f};
        const Path cp = spline({c0, c0 + Vec3{-0.004f, 0.002f, 0.040f}, lerp(c0, c1, 0.5f) + Vec3{-0.045f, -0.010f, 0.020f}, c1 + Vec3{-0.040f, -0.004f, -0.016f}, c1});
        hose(hoses, clamps, cp, 0.0135f, along(lump::kCold, cp.len, 0, 1));
        const Xform k = d.bankMirror(0);
        const Vec3 h0 = k.point({d.half - 0.0300f, d.deck + 0.040f, d.inFlange.z + 0.0060f}), h1 = f.point(inlet), ax = normalize(Vec3{0.55f, 0.25f, 0.80f});
        Mesh th = lathe({{0, 0}, {0.0190f, 0}, {0.0200f, 0.002f}, {0.0200f, 0.0220f}, {0.0150f, 0.0290f}, {0.0130f, 0.0300f}, {0.0130f, 0.0420f}, {0, 0.0420f}}, 32).paint(kCastAlu);
        th.bind(kFieldLump, channel(lump::kMix));
        Part& t = a.part("thermostat", th.transformed(alignY(h0, ax)), gCooling, kClipCross); t.onEngine = true; t.explode = {0.08f, 0.06f, 0.08f};
        const Vec3 h2 = h0 + ax * 0.0400f;
        const Path hp = spline({h2, h2 + ax * 0.030f, {l.xTunnel + 0.0450f, h2.y + 0.004f, h2.z - 0.040f}, {l.xTunnel + 0.0420f, 0.5f * (h1.y + h2.y) + 0.020f, -0.2000f}, h1 + Vec3{0, 0.004f, 0.045f}, h1});
        hose(hoses, clamps, hp, 0.0135f, along(lump::kHot, hp.len, 0, 1));
    }
    {   // Expansion bottle ahead on the right
        const Vec3 et = v3(L.vent) + Vec3{0, -0.070f, 0};
        Mesh m = lathe({{0, -0.0450f}, {0.0270f, -0.0450f}, {0.0300f, -0.0400f}, {0.0300f, 0.0400f}, {0.0260f, 0.0470f}, {0.0150f, 0.0490f}, {0.0150f, 0.0560f}, {0, 0.0560f}}, 40).paint(kPlastic);
        m.bind(kFieldLump, channel(lump::kMix));
        a.part("expansion bottle", std::move(m), gCooling, 0).rest = translate(et); a.parts.back().explode = {0.10f, 0.10f, -0.10f};
        const Vec3 cap = f.point({-W * 0.5f - 0.0140f, H * 0.5f + 0.0150f, -0.0130f});
        hose(hoses, clamps, spline({et + Vec3{0.010f, 0.030f, -0.022f}, et + Vec3{0.020f, 0.044f, -0.046f}, lerp(et, cap, 0.7f) + Vec3{0.015f, 0.040f, 0}, cap + Vec3{0, 0.010f, 0.030f}, cap}), 0.0050f, channel(lump::kMix));
    }
    a.part("coolant hoses", std::move(hoses), gCooling, 0).explode = {0, 0, -0.12f};
    a.part("coolant clamps", std::move(clamps), gCooling, 0).explode = {0, 0, -0.12f};
    {   // Starter behind the cylinders, on top of the gearbox; oil filter ahead of the sump; stator inside the alternator cover
        Mesh m = lathe({{0, 0}, {0.0230f, 0}, {0.0260f, 0.004f}, {0.0260f, 0.0900f}, {0.0220f, 0.0980f}, {0.0090f, 0.1000f}, {0.0090f, 0.1160f}, {0, 0.1160f}}, 36).paint(kDarkSteel).transformed(alignY({-0.1150f, 0.1240f, 0.0800f}, {1, 0, 0}));
        m.append(cylinder(0.0036f, 0.012f, 12).paint(kCopper), alignY({-0.095f, 0.1460f, 0.0880f}, {0, 0.9f, 0.4f}));
        Part& p = a.part("starter motor", std::move(m), gDrive, 0); p.onEngine = true; p.explode = {0, 0.05f, 0.16f};
        Mesh o = lathe({{0, 0}, {0.0300f, 0}, {0.0315f, 0.0020f}, {0.0315f, 0.0480f}, {0.0285f, 0.0560f}, {0.0170f, 0.0590f}, {0, 0.0595f}}, 14).paint(kDarkSteel);
        o.bind(kFieldLump, channel(lump::kOilTank));
        Part& q = a.part("oil filter", o.transformed(alignY({-0.075f, l.sumpBottom + 0.052f, -0.0562f}, {0, 0, -1})), gOil, kClipCross, cSteel); q.onEngine = true; q.explode = {0, -0.29f, -0.10f};
        Mesh st = tube(0.0230f, 0.0160f, 0.0220f, 48).paint(kSteel).transformed(alignY({l.xRotor0 - 0.0030f, 0, 0}, {-1, 0, 0}));
        for (int k = 0; k < 12; ++k) { const float w = 2 * kPiF * float(k) / 12; st.append(box({0.0100f, 0.0085f, 0.0042f}, 0.002f).paint(kCopper), rotX(w) * translate(l.xRotor0 - 0.0140f, 0.0325f, 0)); }
        a.part("alternator stator", std::move(st), gFront, kClipCross, cSteel).explode = {-0.12f, 0, 0};
    }

    // --- Stand: four posts under the rails of the crankcase, others for what the rest of the bike would hold ---
    Stand st{{}, float(L.floorY)}, sil{{}, float(L.floorY)};      // sil: under the silencers, and gone with them
    for (int k = -1; k < 2; k += 2) for (float z : {-0.0480f, 0.1080f}) { const float x = float(k) * (d.half - 0.0040f); st.post(x, z, l.sumpTop - 0.0120f); st.m.append(cylinder(0.0120f, 0.0110f, 20, 0.002f).paint(kRubber), translate(x, l.sumpTop - 0.0120f, z)); }
    for (int k = -1; k < 2; k += 2) {
        const Vec3 q = f.point({float(k) * W * 0.40f, -H * 0.5f - 0.006f, 0});
        st.post(q.x, q.z, q.y - 0.010f); st.m.append(cylinder(0.014f, 0.012f, 20, 0.002f).paint(kRubber), translate(q + Vec3{0, -0.0120f, 0}));
        const Vec3 u{float(k) * 0.36f * float(s.mufflerWidth), float(L.muffler.y - 0.5 * L.mufflerHeight) - 0.004f, float(L.muffler.z)};
        sil.post(u.x, u.z, u.y - 0.008f); sil.m.append(cylinder(0.014f, 0.012f, 20, 0.002f).paint(kRubber), translate(u + Vec3{0, -0.0110f, 0}));
    }
    {   // The silencer on the right hangs from a gallows
        const Vec3 way = v3(L.out), up = normalize(Vec3{0, 1, 0} - way * way.y), mid = v3(L.tip[0]) - way * float(s.tipLen - s.mufStart - 0.60 * s.mufLen);
        const float R = std::sqrt(float(s.mufVol / (s.mufLen * v10::kPi)) + 0.25f * float(s.tipDia * s.tipDia));
        const Vec3 at = mid + up * (1.16f * R + 0.0500f);
        sil.post(at.x + 0.1150f, at.z, at.y + 0.0100f); sil.beam({at.x + 0.0060f, at.y, at.z}, {at.x + 0.1200f, at.y, at.z}, 0.0085f);
    }
    const Vec3 et = v3(L.vent);
    st.post(et.x, et.z, et.y - 0.1160f);
    st.post(l.xSprocket + 0.0700f, l.rear.z, l.rear.y); st.m.append(cylinder(0.0148f, 0.0800f, 28, 0.001f).paint(kSteel), alignY({l.xSprocket + 0.0780f, l.rear.y, l.rear.z}, {-1, 0, 0}));
    a.part("display stand", std::move(st.m), gStand, 0);
    a.part("silencer stand", std::move(sil.m), gStand, 0).fit = Fit::Stock;
    floorPart(c);
}

}  // namespace geo
