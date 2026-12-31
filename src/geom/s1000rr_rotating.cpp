// The BMW's crank train and valve gear: flat crank with the primary gear on one of its webs, steel rods, pistons, titanium valves
// with small finger levers, and ShiftCam: an intake camshaft of a splined shaft and two sleeves that slide along it, each
// with a mild and a sharp lobe side by side for every valve of two cylinders.
#include "rotating.h"
#include "s1000rr.h"
#include "../render/renderer.h"

namespace geo {

using gfx::kClip;
using gfx::kClipCross;

namespace {

Mesh crankMesh(const Datums& d, const EngineSpec& s, const S1000rrLines& l) {      // drawn at theta = 0
    Sdf f(kDarkSteel, kSteel);
    const float rm = 0.5f * float(s.mainDia), rp = 0.5f * float(s.pinDia), R = d.R, web = l.web, main = 0.5f * d.pitch - l.pinHalf - web;
    for (int j = 0; j <= d.throws; ++j) f.cyl(Sdf::Add, {d.mainX(j) - main, 0, 0}, {d.mainX(j) + main, 0, 0}, rm, 0.001f, 0.002f).finish(kSteel);
    for (int t = 0; t < d.throws; ++t) {
        const float x = d.throwX(t);
        const Vec3 u = pinDir(float(v10::pinAngle0(s, t))), w = cross(Vec3{1, 0, 0}, u);
        f.cyl(Sdf::Add, Vec3{x - l.pinHalf, 0, 0} + u * R, Vec3{x + l.pinHalf, 0, 0} + u * R, rp, 0.001f, 0.002f).finish(kSteel);
        for (int q = -1; q < 2; q += 2) {
            const float xc = x + float(q) * (l.pinHalf + 0.5f * web);
            if (!t && q > 0) { f.cyl(Sdf::Add, {xc - 0.5f * web, 0, 0}, {xc + 0.5f * web, 0, 0}, 0.5f * l.module * S1000rrLines::kPinion - 1.9f * l.module, 0.0006f, 0.002f).finish(kSteel); continue; }      // carries the primary gear
            std::vector<Vec2> o;
            const float cw = 0.0520f, half = 1.10f;
            for (int k = 0; k <= 18; ++k) { const float g = -half + 2 * half * float(k) / 18; o.push_back({-cw * std::cos(g), -cw * std::sin(g)}); }
            for (int k = 0; k <= 12; ++k) { const float g = -1.30f + 2.6f * float(k) / 12; o.push_back({R + 0.0225f * std::cos(g), 0.0225f * std::sin(g)}); }
            f.prism(Sdf::Add, Xform{u, w, cross(u, w), {xc, 0, 0}}, o, 0.5f * web - 0.0004f, 0.0020f, 0.0025f);
        }
        f.cyl(Sdf::Sub, Vec3{x, 0, 0} + u * R, Vec3{x, 0, 0} + u * (R + 0.03f), 0.0018f);                                     // oil hole
    }
    f.cyl(Sdf::Add, {d.mainX(0), 0, 0}, {l.xTunnel + 0.0060f, 0, 0}, 0.0140f, 0.001f, 0.003f).finish(kSteel);                // right: the chain's sprocket
    f.cyl(Sdf::Add, {l.xRotor1 - 0.0060f, 0, 0}, {d.mainX(d.throws), 0, 0}, 0.0150f, 0.001f, 0.003f).finish(kSteel);        // left: alternator
    Mesh m = meshSdf(f, {0.0016f, 0.00007f});
    const float bore = 0.5f * l.module * S1000rrLines::kPinion - 2.0f * l.module;
    m.append(extrude(spur(S1000rrLines::kPinion, l.module, std::atan2(l.clutch.z, l.clutch.y)), 2 * l.gearW, 0.0005f, {circle(bore, 72)}).paint(kSteel), translate(l.xPinion - l.gearW, 0, 0) * kAlongX);
    m.append(hexBolt(0.0100f).paint(kDarkSteel), alignY({l.xTunnel + 0.0050f, 0, 0}, {1, 0, 0}));
    return m;
}

Mesh fingerMesh(const Datums& d) {              // pivot at the origin, valve tip along +Z; the pad is as wide as one lobe
    Sdf f(kDarkSteel, kGold);
    const float l = d.finger, w = 0.0029f;
    f.capsule(Sdf::Add, {0, 0, 0}, {0, 0.0010f, l}, 0.0056f, 0.0040f);
    f.box(Sdf::Add, translate(0, 0.0010f, 0.5f * l), {0.0036f, 0.0028f, 0.46f * l}, 0.0014f, 0.0025f);
    f.cyl(Sdf::Add, {-w, -0.0252f, l - d.padOff}, {w, -0.0252f, l - d.padOff}, 0.0302f, 0.0004f, 0.0012f).finish(kGold);
    f.half(Sdf::And, {0, -1, 0}, 0.0050f).finish(kDarkSteel);
    f.half(Sdf::And, {0, 0, 1}, l + 0.0036f).half(Sdf::And, {0, 0, -1}, 0.0054f);
    f.capsule(Sdf::Sub, {0, -0.0060f, 0}, {0, -0.0061f, 0}, 0.0040f, 0.0040f);
    return meshSdf(f, {0.0007f, 0.00004f});
}

// Drum on a sleeve with two grooves, one leading there and one back, each over a third of a turn. In them runs whichever
// pin its actuator has let down, and shoves the sleeve along. Axis +X
Mesh gateMesh(float slide, float width) {
    Sdf f(kSteel, kDarkSteel);
    const float r = 0.0158f;
    f.cyl(Sdf::Add, {-0.5f * width, 0, 0}, {0.5f * width, 0, 0}, r, 0.0006f);
    f.cyl(Sdf::Sub, {-width, 0, 0}, {width, 0, 0}, 0.0086f);
    for (int q = -1; q < 2; q += 2) {
        std::vector<Vec3> pts; std::vector<float> rr;
        for (int k = 0; k <= 48; ++k) {
            const float g = 2 * kPiF * float(k) / 48, x = float(q) * (0.0040f - 0.5f * slide + slide * smoothf(0.33f, 0.67f, float(k) / 48) * 0.5f);
            pts.push_back({x, (r + 0.0004f) * std::cos(g), (r + 0.0004f) * std::sin(g)}); rr.push_back(0.0019f);
        }
        f.duct(Sdf::Sub, pts, rr);
    }
    return meshSdf(f, {0.0008f, 0.00004f});
}

}  // namespace

void buildS1000rrRotating(BuildContext& c) {
    const Datums& d = c.d;
    const EngineSpec& s = c.s;
    const S1000rrLines l(d);
    Assembly& a = c.a;
    const auto oil = [](const Vertex&) { return float(lump::kOilGallery); };

    // --- Crank, rods, pistons ---
    const float cp = 0.00635f;                              // silent chain
    float rCrank, rCam;
    const auto sc = sprocket(cp, S1000rrLines::kChainTeeth, rCrank), sk = sprocket(cp, 2 * S1000rrLines::kChainTeeth, rCam);
    Mesh crank = crankMesh(d, s, l);
    crank.append(extrude(sc, 0.0064f, 0.0005f, {circle(0.0138f, 32)}).paint(kDarkSteel), translate(l.xChain + 0.0032f, 0, 0) * kToCrank);
    {   // Alternator rotor: a steel cup with its magnets, on the left end
        const float w = l.xRotor0 - l.xRotor1;
        crank.append(lathe({{0.0148f, w - 0.0070f}, {0.0440f, w - 0.0070f}, {0.0440f, 0.0f}, {0.0495f, 0.0f}, {0.0505f, 0.0010f}, {0.0505f, w - 0.0010f}, {0.0490f, w}, {0.0148f, w}}, 64).paint(kSteel), alignY({l.xRotor0, 0, 0}, {-1, 0, 0}));
        crank.append(hexBolt(0.0110f).paint(kDarkSteel), alignY({l.xRotor1 - 0.0050f, 0, 0}, {-1, 0, 0}));
    }
    crank.bind(kFieldLump, oil);
    a.part("crankshaft", std::move(crank), gRotating, kClipCross, cSteel).anim = Anim::Crank;
    a.parts.back().explode = {0, -0.10f, 0};
    Part& pr = a.part("connecting rod", rodMesh(d, s), gRotating, 0);
    pr.anim = Anim::Rod; pr.count = d.cylinders;
    Mesh piston = pistonMesh(d, s);
    piston.bind(kFieldLump, [](const Vertex&) { return float(lump::kPiston); });
    Part& pp = a.part("piston", std::move(piston), gRotating, 0);
    pp.anim = Anim::Piston; pp.count = d.cylinders;

    // --- Valves, springs, levers ---
    for (int e = 0; e < 2; ++e) {
        const v10::ValveSpec& v = e ? s.exhaust : s.intake;
        const float L = d.stemLen;
        Mesh m = valveMesh(float(v.dia), float(v.stem), L);
        m.append(lathe({{0.0026f, 0}, {0.0060f, 0}, {0.0064f, 0.0020f}, {0.0110f, 0.0024f}, {0.0114f, 0.0040f}, {0.0056f, 0.0048f}, {0.0046f, 0.0062f}, {0.0026f, 0.0062f}}, 28).paint(kTitanium), translate(0, L - 0.0112f, 0));
        if (e) m.bind(kFieldLump, [](const Vertex&) { return float(lump::kExValve); });
        Part& p = a.part(e ? "exhaust valve" : "intake valve", std::move(m), gValvetrain, 0);
        p.anim = Anim::Valve; p.sub = e; p.count = 2 * d.cylinders;
        Part& q = a.part(e ? "exhaust spring" : "intake spring", helix(0.0096f, 0.0016f, d.springLen - 0.0002f, 6.4f, 9, 22).paint(kSpring), gValvetrain, 0);
        q.anim = Anim::Spring; q.sub = e; q.count = 2 * d.cylinders;
        Part& r = a.part(e ? "exhaust finger" : "intake finger", fingerMesh(d), gValvetrain, 0);
        r.anim = Anim::Finger; r.sub = e; r.count = 2 * d.cylinders;
    }
    Mesh posts;
    for (int i = 0; i < d.cylinders; ++i) for (int k = 0; k < 4; ++k) { const auto v = d.valve(k); posts.append(lathe({{0, -0.015f}, {0.0046f, -0.015f}, {0.0046f, -0.0065f}, {0.0035f, -0.0045f}, {0.0035f, -0.0028f}, {0, -0.0021f}}, 16).paint(kSteel), d.cyl(i) * alignY(v.pivot, v.axis)); }
    a.part("follower pivots", std::move(posts), gValvetrain, kClipCross);

    // --- Camshafts, in a frame whose axis is x and whose origin is the cam centre ---
    const Xform k = d.bankMirror(0);
    const Vec3 up = k.Y * 0.25f;
    const auto lobeAt = [&](const std::vector<Vec2>& o, int t, bool ex, float x, float width) {      // one lobe of throw t, as it stands at theta = 0
        const double centre = s.camCentre(ex);
        const float at = float((v10::fireAngle(s, t) + 2 * v10::kPi + (ex ? -centre : centre) * v10::kDeg) * 0.5);
        const Vec3 nose = rotX(at).dir(-k.dir(d.valve(ex ? 2 : 0).axis)), side = cross(nose, Vec3{1, 0, 0});
        return extrude(o, width, 0.0004f).paint(kSteel).transformed(Xform{nose, side, cross(nose, side), {x, 0, 0}} * translate(0, 0, -0.5f * width));
    };
    const auto wheel = [&](Mesh& m) {                       // sprocket with its hub, at the right end
        std::vector<std::vector<Vec2>> holes = {circle(0.0086f, 32)};
        for (int h = 0; h < 5; ++h) { const float g = 2 * kPiF * float(h) / 5; holes.push_back(circle(0.0070f, 22, {0.0225f * std::cos(g), 0.0225f * std::sin(g)})); }
        m.append(extrude(sk, 0.0064f, 0.0005f, holes).paint(kDarkSteel), translate(l.xChain + 0.0032f, 0, 0) * kToCrank);
        m.append(hexBolt(0.0085f).paint(kDarkSteel), alignY({l.xChain + 0.0062f, 0, 0}, {1, 0, 0}));
    };
    const auto bearing = [&](int j) { return clampf(d.mainX(j), -d.half + d.camEnd, d.half - d.camEnd); };
    for (int e = 0; e < 2; ++e) {
        const Vec3 cam = k.point(d.valve(e ? 2 : 0).cam);
        const auto lobe = lobeOutline(v10::CamProfile(e ? s.exhaust : s.intake), d);
        const float x0 = -d.half + 0.006f, x1 = l.xChain + 0.0060f;
        Mesh m = tube(e ? 0.0092f : 0.0082f, 0.0048f, x1 - x0, 28).paint(kSteel).transformed(alignY({x0, 0, 0}, {1, 0, 0}));
        for (int j = 0; j <= d.throws; ++j) if (e || j % 2 == 0) m.append(cylinder(0.0112f, 0.0140f, 36).paint(kMachined), alignY({bearing(j) - 0.0070f, 0, 0}, {1, 0, 0}));
        if (e) for (int t = 0; t < d.throws; ++t) for (int q = 0; q < 2; ++q) m.append(lobeAt(lobe, t, true, d.cyl(t).point(d.valve(2 + q).seat).x, 0.0092f));
        else for (int g = 0; g < 12; ++g) {                 // splines
            const float w = 2 * kPiF * float(g) / 12;
            m.append(box({0.5f * (x1 - x0) - 0.020f, 0.0006f, 0.0011f}, 0.0002f).paint(kSteel), rotX(w) * translate(0.5f * (x0 + x1) - 0.008f, 0.0084f, 0));
        }
        wheel(m);
        m.bind(kFieldLump, oil);
        Part& p = a.part(e ? "exhaust camshaft" : "intake camshaft", std::move(m), gValvetrain, kClipCross, cSteel);
        p.anim = Anim::Cam; p.sub = e; p.rest = translate(cam); p.explode = up;
        if (e) continue;
        // The sleeves as they are at low revs: the mild lobe over the valve, the sharp one beside it on the right. Between
        // two cylinders a sleeve runs in a bearing itself; the gate sits in the middle of the inner cylinder
        const auto low = lobeOutline(v10::CamProfile(s.intakeLow), d);
        const float w = 0.0066f, off = d.slide;
        for (int g = 0; g < d.throws / 2; ++g) {
            const int t0 = 2 * g, gate = g ? t0 : t0 + 1;
            const float r1 = 0.0108f, hi = d.throwX(t0) + 0.0275f, lo = d.throwX(t0 + 1) - 0.0215f;
            Mesh v = tube(r1, 0.0087f, hi - lo, 40).paint(kMachined).transformed(alignY({lo, 0, 0}, {1, 0, 0}));
            v.append(tube(0.0112f, 0.0100f, 0.0140f + off, 40, 0.0002f).paint(kMachined), alignY({bearing(t0 + 1) - 0.0070f, 0, 0}, {1, 0, 0}));
            for (int t = t0; t < t0 + 2; ++t) for (int q = 0; q < 2; ++q) {
                const float x = d.cyl(t).point(d.valve(q).seat).x;
                v.append(lobeAt(low, t, false, x, w)); v.append(lobeAt(lobe, t, false, x + off, w));
            }
            v.append(gateMesh(off, 0.0170f), translate(d.throwX(gate) + 0.5f * off, 0, 0));
            v.bind(kFieldLump, oil);
            Part& z = a.part("shift sleeves", std::move(v), gValvetrain, kClipCross, cSteel);
            z.anim = Anim::Sleeve; z.idx = g; z.rest = translate(cam); z.explode = up;
        }
    }
    timingChain(c, 0, l.xChain, cp, rCrank, rCam, float(S1000rrLines::kChainTeeth));
}

}  // namespace geo
