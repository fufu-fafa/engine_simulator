// Around the Panigale's engine: idler and dry clutch, gearbox shafts with the real numbers of teeth, the chain to the rear
// sprocket, radiator with its fans, oil cooler, water pump in the vee, starter, and the stand that carries it all.
#include "fittings.h"
#include "rotating.h"
#include "v4r.h"
#include "../render/renderer.h"

namespace geo {

using gfx::kCasing;
using gfx::kClip;
using gfx::kClipCross;

namespace {

Vec2 yz(Vec3 p) { return {p.y, p.z}; }

// Friction or steel plate of the clutch: ring with tabs outside or teeth inside
Mesh plate(float ro, float ri, float t, int tabs, bool outside) {
    std::vector<Vec2> o, i;
    const int n = tabs * 4;
    for (int k = 0; k < n; ++k) { const float g = 2 * kPiF * float(k) / float(n), tab = (k / 2) % 2 ? 0.0f : 0.0045f; o.push_back({(ro + (outside ? tab : 0)) * std::cos(g), (ro + (outside ? tab : 0)) * std::sin(g)}); i.push_back({(ri - (outside ? 0 : tab)) * std::cos(g), (ri - (outside ? 0 : tab)) * std::sin(g)}); }
    return extrude(o, t, 0.0002f, {i});
}

}  // namespace

void buildV4rSystems(BuildContext& c) {
    const Datums& d = c.d;
    const v10::EngineSpec& s = c.s;
    const v10::Layout& L = c.lay;
    const V4rLines l(d);
    Assembly& a = c.a;
    const auto oil = channel(lump::kOilGallery);

    // --- Primary drive: the idler turns against the crank, the clutch with it at 1 / 1.80 ---
    const float m0 = V4rLines::kModule, ph1 = std::atan2(l.idler.z, l.idler.y);
    const float ph2 = meshPhase(V4rLines::kPinion, ph1, V4rLines::kIdler, {}, yz(l.idler)), ph3 = meshPhase(V4rLines::kIdler, ph2, V4rLines::kClutch, yz(l.idler), yz(l.clutch));
    const auto spin = [&](const char* n, Mesh m, Vec3 at, float ratio, int group, Vec3 ex, int cap = cSteel) -> Part& { Part& p = a.part(n, std::move(m), group, kClipCross, cap); p.anim = Anim::Accessory; p.ratio = ratio; p.rest = translate(at); p.explode = ex; return p; };
    const auto wheelGear = [&](int teeth, float phase, float w, float hole, float ring0) {
        std::vector<std::vector<Vec2>> h = {circle(hole, 36)};
        if (ring0 > 0) for (int k = 0; k < 6; ++k) { const float g = 2 * kPiF * float(k) / 6 + 0.2f; h.push_back(circle(0.20f * ring0, 24, {ring0 * std::cos(g), ring0 * std::sin(g)})); }
        return extrude(spur(teeth, m0, phase), 2 * w, 0.0006f, h).paint(kSteel).transformed(translate(l.xPinion - w, 0, 0) * kAlongX);
    };
    {
        Mesh m = wheelGear(V4rLines::kIdler, ph2, l.gearW, 0.0120f, 0);
        m.append(tube(0.0119f, 0.0060f, 0.0420f, 32).paint(kSteel), alignY({l.xPinion - 0.0130f, 0, 0}, {1, 0, 0}));
        m.bind(kFieldLump, oil);
        spin("primary idler", std::move(m), l.idler, -float(V4rLines::kPinion) / V4rLines::kIdler, gFront, {-0.20f, 0, 0});
    }
    const float ratio = 1.0f / float(s.primaryGear), rb = 0.0730f;
    {   // Clutch gear, damper hub and the basket with its 48 slots
        Mesh m = wheelGear(V4rLines::kClutch, ph3, l.gearW, 0.0200f, 0.0420f);
        m.append(tube(0.0240f, 0.0162f, l.xPinion - l.xBasket0 + 0.0060f, 40).paint(kSteel), alignY({l.xBasket0, 0, 0}, {1, 0, 0}));
        const float len = l.xBasket0 - l.xBasket1;
        m.append(lathe({{0.0164f, 0}, {rb + 0.0065f, 0}, {rb + 0.0070f, 0.0010f}, {rb + 0.0070f, 0.0060f}, {0.0300f, 0.0060f}, {0.0164f, 0.0045f}}, 72).paint(kMachined), alignY({l.xBasket0, 0, 0}, {-1, 0, 0}));
        for (int k = 0; k < 48; ++k) { const float g = 2 * kPiF * float(k) / 48; m.append(box({0.5f * len - 0.0030f, 0.0032f, 0.0024f}, 0.0008f).paint(kMachined), rotX(g) * translate(l.xBasket0 - 0.5f * len - 0.0025f, rb + 0.0036f, 0)); }
        m.append(ring(rb + 0.0062f, 0.0016f, 96, 8).paint(kMachined), alignY({l.xBasket1 + 0.0012f, 0, 0}, {1, 0, 0}));
        for (int k = 0; k < 9; ++k) m.append(plate(rb - 0.0010f, 0.0530f, 0.0026f, 48, true).paint(kDarkSteel), translate(l.xBasket0 - 0.0105f - 0.0048f * float(k), 0, 0) * kAlongX);      // nine driving plates, 138 mm and tabs
        spin("dry clutch, basket", std::move(m), l.clutch, ratio, gDrive, {-0.34f, 0, 0});
    }
    const auto hubPart = [&](const char* n, Mesh m, Vec3 at, float r, Vec3 ex) -> Part& { Part& p = a.part(n, std::move(m), gDrive, kClipCross, cSteel); p.anim = Anim::ClutchHub; p.ratio = r; p.rest = translate(at); p.explode = ex; p.onEngine = true; return p; };
    {   // Hub with nine driven plates, pressure plate and its springs: they turn with the gearbox
        Mesh m = tube(0.0510f, 0.0165f, 0.0460f, 64, 0.0010f).paint(kMachined).transformed(alignY({l.xBasket0 - 0.0080f, 0, 0}, {-1, 0, 0}));
        for (int k = 0; k < 9; ++k) m.append(plate(0.0670f, 0.0530f, 0.0016f, 36, false).paint(kSteel), translate(l.xBasket0 - 0.0078f - 0.0048f * float(k), 0, 0) * kAlongX);
        const float xp = l.xBasket0 - 0.0535f;
        Sdf f(kRedPaint, kRedPaint);
        f.cyl(Sdf::Add, {xp - 0.0060f, 0, 0}, {xp, 0, 0}, 0.0695f, 0.0012f);
        for (int k = 0; k < 6; ++k) { const float g = 2 * kPiF * (float(k) + 0.5f) / 6 + 0.13f; f.cyl(Sdf::Sub, {xp - 0.02f, 0.0530f * std::cos(g), 0.0530f * std::sin(g)}, {xp + 0.02f, 0.0530f * std::cos(g), 0.0530f * std::sin(g)}, 0.0105f, 0, 0.0008f); }
        m.append(meshSdf(f, {0.0014f, 0.00006f}));
        for (int k = 0; k < 6; ++k) {
            const float g = 2 * kPiF * float(k) / 6 + 0.13f; const Vec3 at{xp - 0.0055f, 0.0345f * std::cos(g), 0.0345f * std::sin(g)};
            m.append(lathe({{0, 0}, {0.0092f, 0}, {0.0092f, 0.0030f}, {0.0075f, 0.0040f}, {0.0075f, 0.0120f}, {0.0060f, 0.0130f}, {0, 0.0130f}}, 26).paint(kMachined), alignY(at, {-1, 0, 0}));
            m.append(helix(0.0082f, 0.0009f, 0.0090f, 4.0f, 7, 18).paint(kSpring), alignY(at + Vec3{-0.0030f, 0, 0}, {-1, 0, 0}));
            m.append(hexBolt(0.0050f).paint(kSteel), alignY(at + Vec3{-0.0130f, 0, 0}, {-1, 0, 0}));
        }
        m.append(cylinder(0.0140f, 0.0040f, 32, 0.0010f).paint(kSteel), alignY({xp - 0.0055f, 0, 0}, {-1, 0, 0}));
        hubPart("dry clutch, hub", std::move(m), l.clutch, -1, {-0.42f, 0, 0});
    }
    {   // What little there is of a cover: a ring on six posts, open in the middle, as they come from the accessories list
        Mesh m; const float x = l.xBasket1 - 0.0100f;
        std::vector<Vec2> o = circle(0.0900f, 96), i = circle(0.0600f, 72);
        m.append(extrude(o, 0.0030f, 0.0008f, {i}).paint(kCarbon), translate(x - 0.0030f, 0, 0) * kAlongX);
        const float foot = d.rearX - 0.0470f;
        for (int k = 0; k < 6; ++k) { const float g = 2 * kPiF * float(k) / 6 + 0.35f; const Vec3 at{x, 0.0855f * std::cos(g), 0.0855f * std::sin(g)}; m.append(cylinder(0.0042f, foot - x, 18, 0.0005f).paint(kMachined), alignY(at, {1, 0, 0})); m.append(capScrew(0.0048f).paint(kSteel), alignY(at + Vec3{-0.0030f, 0, 0}, {-1, 0, 0})); }
        Part& p = a.part("clutch cover", std::move(m), gDrive, kClipCross, cResin); p.rest = translate(l.clutch); p.onEngine = true; p.explode = {-0.50f, 0, 0};
    }

    // --- Gearbox. The gears on the clutch shaft are fixed to it here; each of their partners runs free at its own speed ---
    {
        static constexpr int in[6] = {14, 17, 19, 21, 22, 24}, out[6] = {38, 36, 33, 32, 30, 30};
        static constexpr int place[6] = {0, 4, 2, 3, 1, 5};      // which gear sits where, from the right
        const float dist = length(l.out - l.clutch), w = 0.0068f, span = 2 * d.half - 0.052f;
        Mesh shaft = cylinder(0.0105f, l.xL - 0.012f - l.xBasket1 - 0.030f, 28).paint(kSteel).transformed(alignY({l.xBasket1 + 0.030f, 0, 0}, {1, 0, 0}));
        const Vec2 A = yz(l.clutch), B = yz(l.out);
        for (int p = 0; p < 6; ++p) {
            const int g = place[p];
            const float x = -0.5f * span + span * float(p) / 5, mod = 2 * dist / float(in[g] + out[g]), pa = std::atan2(B.y - A.y, B.x - A.x);
            shaft.append(extrude(spur(in[g], mod, pa), 2 * w, 0.0005f, {circle(0.0104f, 28)}).paint(kSteel), translate(x - w, 0, 0) * kAlongX);
            std::vector<std::vector<Vec2>> h = {circle(0.0118f, 32)};
            const float rr = 0.5f * mod * float(out[g]);
            if (rr > 0.030f) for (int k = 0; k < 6; ++k) { const float q = 2 * kPiF * float(k) / 6; h.push_back(circle(0.0044f, 18, {0.0205f * std::cos(q), 0.0205f * std::sin(q)})); }
            Mesh m = extrude(spur(out[g], mod, meshPhase(in[g], pa, out[g], A, B)), 2 * w, 0.0005f, h).paint(kDarkSteel).transformed(translate(x - w, 0, 0) * kAlongX);
            m.bind(kFieldLump, oil);
            hubPart("gearbox gear", std::move(m), l.out, float(in[g]) / float(out[g]), {0, -0.06f, -0.16f});
        }
        shaft.bind(kFieldLump, oil);
        hubPart("gearbox input shaft", std::move(shaft), l.clutch, -1, {0, 0.04f, -0.14f});
        const float ps = V4rLines::kDrivePitch; float r0;
        const auto teeth = sprocket(ps, V4rLines::kSmall, r0);
        Mesh m = cylinder(0.0115f, l.xSprocket + 0.014f - (-d.half + 0.010f), 28).paint(kSteel).transformed(alignY({-d.half + 0.010f, 0, 0}, {1, 0, 0}));
        std::vector<Vec2> t = teeth; for (Vec2& q : t) { const float r = length(q); q = q * ((r0 + (r - r0) * 1.9f) / r); }
        m.append(extrude(t, 0.0058f, 0.0008f, {circle(0.0114f, 28)}).paint(kSteel), translate(l.xSprocket + 0.0029f, 0, 0) * kToCrank);
        m.append(nut(0.0180f).paint(kDarkSteel), alignY({l.xSprocket + 0.0030f, 0, 0}, {1, 0, 0}));
        Part& q = a.part("gearbox output shaft", std::move(m), gDrive, kClipCross, cSteel); q.anim = Anim::Output; q.ratio = 1; q.rest = translate(l.out); q.onEngine = true; q.explode = {0, -0.06f, -0.16f};

        // --- Final drive: 15 to 42 teeth on a 520 chain ---
        float r1;
        std::vector<Vec2> big = sprocket(ps, V4rLines::kBig, r1); for (Vec2& v : big) { const float r = length(v); v = v * ((r1 + (r - r1) * 1.9f) / r); }
        std::vector<std::vector<Vec2>> h = {circle(0.0400f, 60)};
        for (int k = 0; k < 6; ++k) { const float g = 2 * kPiF * float(k) / 6; h.push_back(circle(0.0190f, 36, {0.0720f * std::cos(g), 0.0720f * std::sin(g)})); }
        Mesh rear = extrude(big, 0.0058f, 0.0008f, h).paint(kMachined).transformed(translate(l.xSprocket + 0.0029f, 0, 0) * kToCrank);
        rear.append(lathe({{0.0150f, 0}, {0.0300f, 0}, {0.0480f, 0.0230f}, {0.0480f, 0.0290f}, {0.0150f, 0.0290f}}, 56).paint(kRedPaint), alignY({l.xSprocket - 0.0320f, 0, 0}, {1, 0, 0}));
        for (int k = 0; k < 6; ++k) { const float g = 2 * kPiF * (float(k) + 0.5f) / 6; rear.append(nut(0.0075f).paint(kSteel), alignY({l.xSprocket + 0.0029f, 0.0440f * std::cos(g), 0.0440f * std::sin(g)}, {1, 0, 0})); }
        Part& rs = a.part("rear sprocket", std::move(rear), gDrive, 0); rs.anim = Anim::Output; rs.ratio = float(V4rLines::kSmall) / V4rLines::kBig; rs.rest = translate(l.rear);
        const Path run = beltRun({{{l.out.z, l.out.y}, r0}, {{l.rear.z, l.rear.y}, r1}}, l.xSprocket);
        ChainLoop loop;
        std::vector<Vec3> pts = run.p; loop.path = makePath(pts, 0.004f);
        loop.links = int(std::lround(loop.path.len / ps)); loop.links -= loop.links % 2; loop.pitch = loop.path.len / float(loop.links); loop.teeth = 0;
        for (int o = 0; o < 2; ++o) {
            std::vector<Vec2> pl;
            for (int e = 0; e < 2; ++e) for (int j = 0; j < 9; ++j) { const float g = (e ? 0.5f : -0.5f) * kPiF + kPiF * float(j) / 8; pl.push_back({(e ? -0.5f : 0.5f) * loop.pitch + 0.0072f * std::cos(g), 0.0072f * std::sin(g)}); }
            Mesh k; const float off = o ? 0.0066f : 0.0046f;
            for (int q2 = -1; q2 < 2; q2 += 2) k.append(extrude(pl, 0.0018f, 0.0003f).paint(o ? kBrass : kChain), translate(0, 0, float(q2) * off - 0.0009f));
            if (!o) for (int q2 = -1; q2 < 2; q2 += 2) { k.append(cylinder(0.0051f, 0.0070f, 18, 0.0003f).paint(kSteel), translate(float(q2) * loop.pitch * 0.5f, 0, 0) * alignY({0, 0, -0.0035f}, {0, 0, 1})); k.append(cylinder(0.0025f, 0.0172f, 12, 0.0002f).paint(kSteel), translate(float(q2) * loop.pitch * 0.5f, 0, 0) * alignY({0, 0, -0.0086f}, {0, 0, 1})); }
            Part& p = a.part(o ? "drive chain outer links" : "drive chain inner links", std::move(k), gDrive, gfx::kNoShadow);
            p.anim = Anim::Chain; p.idx = 0; p.sub = o; p.count = loop.links / 2;
        }
        a.chains.push_back(std::move(loop));
    }

    // --- Water radiator with two fans behind it, oil cooler below ---
    Mesh hoses, clamps;
    const auto along = [](int base, float len, float f0, float f1) { return [=](const Vertex& v) { return float(base) + mixf(f0, f1, clampf(v.u / len, 0, 1)) * 23.0f; }; };
    const float W = float(s.radWidth), H = float(s.radHeight), T = float(s.radDepth);
    const Xform f = translate(v3(L.radiator[0])) * rotX(0.16f);          // local z faces the wind; the bottom is tucked in behind the front wheel
    const Vec3 inlet{-W * 0.5f - 0.0140f, H * 0.5f - 0.040f, -T * 0.5f - 0.0400f}, outlet{W * 0.5f + 0.0140f, -H * 0.5f + 0.045f, -T * 0.5f - 0.0400f};
    {
        Part& p = a.part("radiator core", coreMesh(W, H, T), gCooling, 0);
        p.rest = f; p.idx = 1; p.explode = {0, 0, 0.24f};
        Sdf q(kMachined, kMachined);
        for (int e = -1; e < 2; e += 2) { q.box(Sdf::Add, translate(float(e) * (W * 0.5f + 0.0140f), 0, 0), {0.0150f, H * 0.5f + 0.0050f, T * 0.5f + 0.0050f}, 0.010f); q.box(Sdf::Add, translate(0, float(e) * (H * 0.5f + 0.0030f), 0), {W * 0.5f, 0.0030f, T * 0.5f + 0.0020f}, 0.001f); }
        for (const Vec3& e : {inlet, outlet}) q.cyl(Sdf::Add, {e.x, e.y, 0}, e, 0.0130f, 0.001f, 0.005f);
        q.cyl(Sdf::Add, {-W * 0.5f - 0.0140f, H * 0.5f, 0}, {-W * 0.5f - 0.0140f, H * 0.5f + 0.0200f, 0}, 0.0140f, 0.001f, 0.004f);
        Mesh tk = meshSdf(q, {0.0021f, 0.00012f}); tk.bind(kFieldLump, channel(lump::kRadOut));
        tk.append(lathe({{0, 0}, {0.0210f, 0}, {0.0220f, 0.002f}, {0.0220f, 0.0090f}, {0.0170f, 0.0125f}, {0, 0.0130f}}, 32).paint(kStainless), translate(-W * 0.5f - 0.0140f, H * 0.5f + 0.0190f, 0));
        a.part("radiator tanks", std::move(tk), gCooling, 0).rest = f; a.parts.back().explode = {0, 0, 0.24f};
        const float fr = std::min(0.0880f, H * 0.5f - 0.028f);
        for (int e = -1; e < 2; e += 2) {
            const float x0 = float(e) * W * 0.25f;
            Sdf sh(kPlastic, kPlastic);
            sh.cyl(Sdf::Add, {x0, 0, -T * 0.5f - 0.0360f}, {x0, 0, -T * 0.5f - 0.0015f}, fr + 0.0070f, 0.002f);
            sh.cyl(Sdf::Sub, {x0, 0, -T * 0.5f - 0.06f}, {x0, 0, -T * 0.5f + 0.02f}, fr + 0.0035f);
            for (int j = 0; j < 4; ++j) { const float g = kPiF / 2 * float(j) + 0.4f; sh.capsule(Sdf::Add, {x0 + 0.02f * std::cos(g), 0.02f * std::sin(g), -T * 0.5f - 0.0330f}, {x0 + (fr + 0.005f) * std::cos(g + 0.2f), (fr + 0.005f) * std::sin(g + 0.2f), -T * 0.5f - 0.0330f}, 0.0034f, 0.0030f, 0.004f); }
            sh.cyl(Sdf::Add, {x0, 0, -T * 0.5f - 0.0460f}, {x0, 0, -T * 0.5f - 0.0290f}, 0.0280f, 0.003f, 0.004f);
            a.part("fan shroud", meshSdf(sh, {0.0020f, 0.00013f, 28, 0.0009f, false}), gCooling, 0).rest = f; a.parts.back().explode = {0, 0, 0.16f};
            Part& fn = a.part("cooling fan", fanMesh(0.10f), gCooling, 0);
            for (auto& v : a.meshes.back().v) v.p = v.p * (fr / 0.1015f);
            fn.anim = Anim::Fan; fn.idx = 0; fn.rest = f * translate(x0, 0, -T * 0.5f - 0.0170f) * Xform{{1, 0, 0}, {0, 0, -1}, {0, 1, 0}, {}}; fn.explode = {0, 0, 0.10f};
        }
        const Xform g = translate(v3(L.oilCooler)) * rotX(0.42f);
        Part& o = a.part("oil cooler core", coreMesh(0.250f, 0.105f, 0.030f), gOil, 0);
        o.rest = g; o.idx = 3; o.explode = {0, -0.06f, 0.24f};
        Mesh t;
        for (int e = -1; e < 2; e += 2) { t.append(box({0.0110f, 0.0570f, 0.0180f}, 0.006f).paint(kMachined), translate(float(e) * 0.1350f, 0, 0)); t.append(cylinder(0.0085f, 0.0260f, 24, 0.001f).paint(kMachined), alignY({float(e) * 0.1350f, 0.0350f, -0.0160f}, {0, 0, -1})); }
        t.bind(kFieldLump, channel(lump::kOilReturn));
        a.part("oil cooler tanks", std::move(t), gOil, 0).rest = g; a.parts.back().explode = {0, -0.06f, 0.24f};
        Mesh lines;
        for (int e = -1; e < 2; e += 2) {
            const Vec3 p = g.point({float(e) * 0.1350f, 0.0350f, -0.0420f}), q{float(e) * 0.0800f, l.sumpTop - 0.0300f, 0.0550f};
            braided(lines, {p, p + Vec3{0, 0.004f, -0.040f}, lerp(p, q, 0.55f) + Vec3{float(e) * 0.050f, 0.0f, 0}, q + Vec3{float(e) * 0.030f, 0, 0.040f}, q}, 0.0080f, e > 0 ? lump::kOilReturn : lump::kOilTank);
        }
        a.part("oil lines", std::move(lines), gOil, 0).explode = {0, -0.06f, 0.10f};
    }
    {   // Water pump in the vee, its outlets to both banks, thermostat at the front
        const Vec3 pump{0.0480f, 0.1330f, 0.0f};
        Sdf q(kCastAlu, kMachined);
        q.cyl(Sdf::Add, pump + Vec3{-0.0160f, 0, 0}, pump + Vec3{0.0150f, 0, 0}, 0.0270f, 0.003f);
        q.torus(Sdf::Add, alignY(pump + Vec3{-0.0040f, 0, 0}, {1, 0, 0}), 0.0225f, 0.0098f, 0.006f);
        q.cyl(Sdf::Add, pump + Vec3{0.0100f, 0, 0}, pump + Vec3{0.0560f, -0.0060f, 0}, 0.0130f, 0.001f, 0.006f);
        for (int b = -1; b < 2; b += 2) q.capsule(Sdf::Add, pump + Vec3{-0.0100f, 0, float(b) * 0.0150f}, {-0.0100f, 0.1350f, float(b) * 0.0480f}, 0.0100f, 0.0095f, 0.006f);
        Mesh m = meshSdf(q, {0.0017f, 0.0001f}); m.bind(kFieldLump, channel(lump::kPumpIn));
        for (int k = 0; k < 5; ++k) { const float g = 2 * kPiF * float(k) / 5; m.append(hexBolt(0.0042f).paint(kSteel), alignY(pump + Vec3{0.0148f, 0.0215f * std::cos(g), 0.0215f * std::sin(g)}, {1, 0, 0})); }
        Part& p = a.part("water pump", std::move(m), gCooling, kClipCross); p.onEngine = true; p.explode = {0, 0.20f, 0};
        const Vec3 c0 = f.point(outlet), c1 = pump + Vec3{0.0560f, -0.0060f, 0};
        const Path cp = spline({c0, c0 + Vec3{0.004f, 0.002f, -0.040f}, {0.200f, 0.060f, 0.230f}, {0.190f, 0.105f, 0.060f}, c1 + Vec3{0.045f, -0.002f, 0.004f}, c1});
        hose(hoses, clamps, cp, 0.0135f, along(lump::kCold, cp.len, 0, 1));
        const Xform k = d.bankMirror(0);                      // out of the front head on the right, through the thermostat
        const Vec3 h0 = k.point({-0.030f, d.deck + 0.052f, d.exFlange.z - 0.0080f}), h1 = f.point(inlet);
        Mesh th = lathe({{0, 0}, {0.0190f, 0}, {0.0200f, 0.002f}, {0.0200f, 0.0220f}, {0.0150f, 0.0290f}, {0.0130f, 0.0300f}, {0.0130f, 0.0420f}, {0, 0.0420f}}, 32).paint(kCastAlu);
        th.bind(kFieldLump, channel(lump::kMix));
        const Vec3 ax = normalize(Vec3{-0.62f, 0.30f, 0.72f});
        Part& t = a.part("thermostat", th.transformed(alignY(h0, ax)), gCooling, kClipCross); t.onEngine = true; t.explode = {-0.05f, 0.06f, 0.10f};
        const Vec3 h2 = h0 + ax * 0.0400f;
        const Path hp = spline({h2, h2 + ax * 0.035f, lerp(h2, h1, 0.6f) + Vec3{-0.045f, 0.020f, 0}, h1 + Vec3{0, 0.004f, -0.045f}, h1});
        hose(hoses, clamps, hp, 0.0135f, along(lump::kHot, hp.len, 0, 1));
    }
    {   // Expansion bottle on the right
        const Vec3 et = v3(L.vent) + Vec3{0, -0.070f, 0};
        Mesh m = lathe({{0, -0.0450f}, {0.0270f, -0.0450f}, {0.0300f, -0.0400f}, {0.0300f, 0.0400f}, {0.0260f, 0.0470f}, {0.0150f, 0.0490f}, {0.0150f, 0.0560f}, {0, 0.0560f}}, 40).paint(kPlastic);
        m.bind(kFieldLump, channel(lump::kMix));
        a.part("expansion bottle", std::move(m), gCooling, 0).rest = translate(et); a.parts.back().explode = {-0.10f, 0.10f, 0.10f};
        const Vec3 cap = f.point({-W * 0.5f - 0.0140f, H * 0.5f + 0.0150f, -0.0130f});
        hose(hoses, clamps, spline({et + Vec3{-0.022f, 0.030f, 0.010f}, et + Vec3{-0.050f, 0.036f, 0.030f}, lerp(et, cap, 0.7f) + Vec3{-0.030f, 0.040f, 0}, cap + Vec3{0, 0.010f, -0.030f}, cap}), 0.0050f, channel(lump::kMix));
    }
    a.part("coolant hoses", std::move(hoses), gCooling, 0).explode = {0, 0, 0.12f};
    a.part("coolant clamps", std::move(clamps), gCooling, 0).explode = {0, 0, 0.12f};
    {   // Starter below the front cylinders; oil filter ahead of the sump; stator inside the alternator cover
        Mesh m = lathe({{0, 0}, {0.0230f, 0}, {0.0260f, 0.004f}, {0.0260f, 0.0900f}, {0.0220f, 0.0980f}, {0.0090f, 0.1000f}, {0.0090f, 0.1160f}, {0, 0.1160f}}, 36).paint(kDarkSteel).transformed(alignY({-0.0500f, -0.0050f, 0.1050f}, {1, 0, 0}));
        m.append(cylinder(0.0036f, 0.012f, 12).paint(kCopper), alignY({-0.030f, 0.0180f, 0.1150f}, {0, 0.9f, 0.4f}));
        Part& p = a.part("starter motor", std::move(m), gDrive, 0); p.onEngine = true; p.explode = {0, -0.03f, 0.18f};
        Mesh o = lathe({{0, 0}, {0.0300f, 0}, {0.0315f, 0.0020f}, {0.0315f, 0.0480f}, {0.0285f, 0.0560f}, {0.0170f, 0.0590f}, {0, 0.0595f}}, 14).paint(kDarkSteel);
        o.bind(kFieldLump, channel(lump::kOilTank));
        Part& q = a.part("oil filter", o.transformed(alignY({-0.040f, l.sumpBottom + 0.046f, 0.0562f}, {0, 0, 1})), gOil, kClipCross, cSteel); q.onEngine = true; q.explode = {0, -0.29f, 0.10f};
        Mesh st = tube(0.0230f, 0.0150f, 0.0260f, 48).paint(kSteel).transformed(alignY({l.xRotor0 + 0.0040f, 0, 0}, {1, 0, 0}));
        for (int k = 0; k < 12; ++k) { const float g = 2 * kPiF * float(k) / 12; st.append(box({0.0120f, 0.0085f, 0.0042f}, 0.002f).paint(kCopper), rotX(g) * translate(l.xRotor0 + 0.0170f, 0.0325f, 0)); }
        a.part("alternator stator", std::move(st), gFront, kClipCross, cSteel).explode = {0.12f, 0, 0};
    }

    // --- Stand: four posts under the rails of the crankcase, others for what the rest of the bike would hold ---
    Stand st{{}, float(L.floorY)}, sil{{}, float(L.floorY)};      // sil: under the silencer, and gone with it
    for (int k = -1; k < 2; k += 2) for (float z : {0.0440f, -0.1120f}) { const float x = float(k) * (d.half - 0.0020f); st.post(x, z, l.sumpTop - 0.0120f); st.m.append(cylinder(0.0120f, 0.0110f, 20, 0.002f).paint(kRubber), translate(x, l.sumpTop - 0.0120f, z)); }
    for (int k = -1; k < 2; k += 2) {
        const Vec3 q = f.point({float(k) * W * 0.40f, -H * 0.5f - 0.006f, 0});
        st.post(q.x, q.z, q.y - 0.010f); st.m.append(cylinder(0.014f, 0.012f, 20, 0.002f).paint(kRubber), translate(q + Vec3{0, -0.0120f, 0}));
        const Vec3 u{float(k) * 0.36f * float(s.mufflerWidth), float(L.muffler.y - 0.5 * L.mufflerHeight) - 0.004f, float(L.muffler.z)};
        sil.post(u.x, u.z, u.y - 0.008f); sil.m.append(cylinder(0.014f, 0.012f, 20, 0.002f).paint(kRubber), translate(u + Vec3{0, -0.0110f, 0}));
    }
    const Vec3 et = v3(L.vent);
    st.post(et.x, et.z, et.y - 0.1160f);
    st.post(l.xSprocket - 0.0700f, l.rear.z, l.rear.y); st.m.append(cylinder(0.0148f, 0.0800f, 28, 0.001f).paint(kSteel), alignY({l.xSprocket - 0.0780f, l.rear.y, l.rear.z}, {1, 0, 0}));
    a.part("display stand", std::move(st.m), gStand, 0);
    a.part("silencer stand", std::move(sil.m), gStand, 0).fit = Fit::Stock;
    floorPart(c);
}

}  // namespace geo
