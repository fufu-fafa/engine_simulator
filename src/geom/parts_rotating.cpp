// Reciprocating and rotating parts: crankshaft, rods, pistons, valve gear, camshafts, timing chains.
#include "assembly.h"
#include "../core/kinematics.h"
#include "../render/renderer.h"

namespace geo {

using gfx::kClip;
using gfx::kClipCross;

// Direction at crank angle phi from vertical, in the direction of rotation (clockwise seen from the front).
static Vec3 pinDir(float phi) { return {0, std::cos(phi), -std::sin(phi)}; }

static Mesh crankMesh(const Datums& d, const EngineSpec& s) {   // drawn at theta = 0
    Sdf f(kDarkSteel, kSteel);
    const float rm = float(s.mainDia) * 0.5f, rp = float(s.pinDia) * 0.5f, R = d.R, P = d.pitch;
    const bool vee = d.banks > 1;                 // two rods to a pin, so the webs between are thin and the pins hollow
    const float pinHalf = 0.5f * float(d.banks) * d.rodW + 0.0006f, web = vee ? 0.0165f : 0.0205f, main = vee ? 0.0125f : 0.5f * P - pinHalf - web;
    for (int j = 0; j <= d.throws; ++j) {
        const float x = d.mainX(j);
        f.cyl(Sdf::Add, {x - main, 0, 0}, {x + main, 0, 0}, rm, 0.001f, 0.0025f).finish(kSteel);
    }
    for (int t = 0; t < d.throws; ++t) {
        const float x = d.throwX(t);
        const Vec3 u = pinDir(float(v10::pinAngle0(s, t))), w = cross(Vec3{1, 0, 0}, u);
        f.cyl(Sdf::Add, Vec3{x - pinHalf, 0, 0} + u * R, Vec3{x + pinHalf, 0, 0} + u * R, rp, 0.001f, 0.0025f).finish(kSteel);
        for (int q = -1; q < 2; q += 2) {
            const float xc = x + float(q) * (pinHalf + 0.5f * web);
            // Web cheek with a fan-shaped counterweight opposite the pin
            std::vector<Vec2> o;
            const float cw = vee ? 0.0745f : 0.0780f, half = 1.08f;
            for (int k = 0; k <= 18; ++k) { const float g = -half + 2 * half * float(k) / 18; o.push_back({-cw * std::cos(g), -cw * std::sin(g)}); }   // counterweight arc
            for (int k = 0; k <= 12; ++k) { const float g = -1.25f + 2.5f * float(k) / 12; o.push_back({R + 0.0325f * std::cos(g), 0.0325f * std::sin(g)}); }                        // pin end
            // local x -> u (towards the pin), local y -> w, local z -> crank axis
            const Xform m{u, w, cross(u, w), {xc, 0, 0}};
            f.prism(Sdf::Add, m, o, 0.5f * web - 0.0004f, 0.0022f, 0.003f);
            // Chamfer the shoulders and lighten the pin side
            f.cyl(Sdf::Sub, Vec3{xc - web, 0, 0} + u * (R * 0.36f), Vec3{xc + web, 0, 0} + u * (R * 0.36f), 0.0055f, 0, 0.002f);
        }
        if (vee) f.cyl(Sdf::Sub, Vec3{x - 0.045f, 0, 0} + u * (R + 0.002f), Vec3{x + 0.045f, 0, 0} + u * (R + 0.002f), 0.0085f, 0, 0.0015f).finish(kDarkSteel);   // hollow pin
        for (int q = -1; q < (vee ? 2 : 0); q += 2) f.cyl(Sdf::Sub, Vec3{x + float(q) * 0.5f * d.stag, 0, 0} + u * (R), Vec3{x + float(q) * 0.5f * d.stag, 0, 0} + u * (R + 0.03f), 0.0024f);   // oil holes
    }
    // Nose and rear flange
    f.cyl(Sdf::Add, {d.mainX(0), 0, 0}, {d.frontX + 0.086f, 0, 0}, 0.0205f, 0.001f, 0.003f).finish(kSteel);
    f.cyl(Sdf::Add, {d.rearX - 0.006f, 0, 0}, {d.mainX(d.throws), 0, 0}, 0.040f, 0.0015f, 0.004f).finish(kSteel);
    for (int k = 0; k < 8; ++k) { const float g = 2 * kPiF * float(k) / 8; f.cyl(Sdf::Sub, {d.rearX - 0.02f, 0.030f * std::cos(g), 0.030f * std::sin(g)}, {d.rearX + 0.012f, 0.030f * std::cos(g), 0.030f * std::sin(g)}, 0.0048f); }
    return meshSdf(f, {0.0019f, 0.00009f});
}

static Mesh rodMesh(const Datums& d, const EngineSpec& s) {   // big end at the origin, small end at +Y, crank axis along x
    const Mat metal = s.machine == Machine::Civic ? kDarkSteel : kTitanium;
    Sdf f(metal, kMachined);
    const float rb = float(s.pinDia) * 0.5f, rs = float(s.wristDia) * 0.5f, L = d.L, w = 0.5f * d.rodW - 0.0003f;
    f.cyl(Sdf::Add, {-w, 0, 0}, {w, 0, 0}, rb + 0.0088f, 0.0015f);
    for (int q = -1; q < 2; q += 2) f.capsule(Sdf::Add, {0, -0.021f, float(q) * (rb + 0.0075f)}, {0, 0.018f, float(q) * (rb + 0.0072f)}, 0.0083f, 0.0080f, 0.006f);
    f.cyl(Sdf::Add, {-w, L, 0}, {w, L, 0}, rs + 0.0060f, 0.0015f);
    // Tapered I-section shank
    std::vector<Vec2> o = {{-0.0155f, 0.018f}, {0.0155f, 0.018f}, {0.0098f, L - 0.012f}, {-0.0098f, L - 0.012f}};
    const Xform m{{0, 0, 1}, {0, 1, 0}, {-1, 0, 0}, {}};      // polygon x -> world z
    f.prism(Sdf::Add, m, o, 0.0082f, 0.0012f, 0.010f);
    std::vector<Vec2> pk = {{-0.0088f, 0.044f}, {0.0088f, 0.044f}, {0.0048f, L - 0.028f}, {-0.0048f, L - 0.028f}};
    for (int q = -1; q < 2; q += 2) { Xform p = m; p.T.x = float(q) * 0.0082f; f.prism(Sdf::Sub, p, pk, 0.0055f, 0.0028f, 0.002f).finish(metal); }
    f.cyl(Sdf::Sub, {-0.03f, 0, 0}, {0.03f, 0, 0}, rb + 0.0004f);
    f.cyl(Sdf::Sub, {-0.03f, L, 0}, {0.03f, L, 0}, rs + 0.0002f);
    f.half(Sdf::And, {1, 0, 0}, w).half(Sdf::And, {-1, 0, 0}, w);
    f.box(Sdf::Sub, translate(0, 0, rb + 0.02f), {0.02f, 0.00025f, 0.02f}).box(Sdf::Sub, translate(0, 0, -rb - 0.02f), {0.02f, 0.00025f, 0.02f});   // cap joint
    Mesh b = meshSdf(f, {0.0011f, 0.00005f});
    for (int q = -1; q < 2; q += 2) b.append(capScrew(0.0075f).paint(kDarkSteel), alignY({0, -0.0275f, float(q) * (rb + 0.0072f)}, {0, -1, 0}));
    b.append(tube(rb + 0.0004f, rb + 0.0001f, 2 * w, 48, 0.00005f).paint(kCopper), alignY({-w, 0, 0}, {1, 0, 0}));   // bearing shell
    return b;
}

static Mesh pistonMesh(const Datums& d, const EngineSpec& s) {   // wrist pin at the origin, crown at +Y
    Sdf f(kPiston, kMachined);
    const float r = 0.5f * d.B - 0.00012f, h = float(s.compHeight), rs = float(s.wristDia) * 0.5f, q88 = d.B / 0.088f;
    f.cyl(Sdf::Add, {0, h - 0.0245f, 0}, {0, h, 0}, r, 0.0006f).finish(kMachined);
    // Slipper skirts on the thrust sides, box-shaped pin panels between them
    f.begin();
    f.cyl(Sdf::Add, {0, -0.0190f, 0}, {0, h - 0.012f, 0}, r - 0.0002f, 0.001f);
    f.cyl(Sdf::Sub, {0, -0.05f, 0}, {0, h - 0.0085f, 0}, r - 0.0036f, 0.004f).finish(kPiston);
    f.box(Sdf::And, {}, {0.0245f * q88, 0.06f, 0.06f * q88}, 0.004f, 0.004f).finish(kPiston);
    f.end(Sdf::Add, 0.004f);
    for (int q = -1; q < 2; q += 2) {
        f.box(Sdf::Add, translate(float(q) * 0.0225f * q88, 0.004f, 0), {0.0022f, 0.0185f, 0.034f * q88}, 0.0015f, 0.005f);
        f.cyl(Sdf::Add, {float(q) * 0.0125f * q88, 0, 0}, {float(q) * 0.030f * q88, 0, 0}, rs + 0.0050f, 0.0015f, 0.004f);
        f.box(Sdf::Add, translate(float(q) * 0.0205f * q88, h - 0.014f, 0), {0.0045f, 0.010f, 0.010f}, 0.002f, 0.005f);
    }
    f.box(Sdf::Sub, translate(0, h - 0.018f, 0), {0.0195f * q88, 0.0112f, 0.030f * q88}, 0.005f, 0.004f).finish(kPiston);   // under-crown
    f.cyl(Sdf::Sub, {-0.05f, 0, 0}, {0.05f, 0, 0}, rs + 0.0001f);
    // Low dome with four valve reliefs
    const Datums::Valve I = d.valve(0), E = d.valve(2);
    f.capsule(Sdf::Add, {0, h - 0.130f, 0.002f}, {0, h - 0.1301f, 0.002f}, 0.1335f, 0.1335f, 0.002f).finish(kMachined);
    f.cyl(Sdf::And, {0, -0.05f, 0}, {0, h + 0.02f, 0}, r);
    const float top = d.R + d.L;                    // pin height at TDC
    for (int k = 0; k < 4; ++k) {
        const Datums::Valve v = d.valve(k);
        const Vec3 c = v.seat - Vec3{0, top, 0} - v.axis * (d.rockers ? 0.0150f : 0.0085f);      // room for the lift it has around dead centre
        f.cyl(Sdf::Sub, c, c + v.axis * 0.03f, float(k < 2 ? s.intake.dia : s.exhaust.dia) * 0.5f + 0.0014f, 0.0008f, 0.0008f);
    }
    (void)I; (void)E;
    // Ring grooves
    const float gy[3] = {h - 0.0052f, h - 0.0100f, h - 0.0154f}, gw[3] = {0.0006f, 0.0006f, 0.0011f};
    for (int k = 0; k < 3; ++k) {
        f.begin();
        f.cyl(Sdf::Add, {0, gy[k] - gw[k], 0}, {0, gy[k] + gw[k], 0}, r + 0.01f);
        f.cyl(Sdf::Sub, {0, gy[k] - 0.01f, 0}, {0, gy[k] + 0.01f, 0}, r - 0.0034f);
        f.end(Sdf::Sub);
    }
    Mesh m = meshSdf(f, {0.0010f, 0.00005f});
    for (int k = 0; k < 3; ++k) m.append(tube(r + 0.0001f, r - 0.0030f, 2 * gw[k] - 0.0002f, 72, 0.0001f).paint(k == 2 ? kGold : kDarkSteel), translate(0, gy[k] - gw[k] + 0.0001f, 0));
    m.append(tube(rs, rs - 0.0048f, 0.058f * q88, 32, 0.0006f).paint(kSteel), alignY({-0.029f * q88, 0, 0}, {1, 0, 0}));
    return m;
}

static Mesh valveMesh(float dia, float stem, float len) {   // face at y = 0, stem towards +Y
    const float r = dia * 0.5f, q = stem * 0.5f;
    std::vector<Vec2> p = {{0, 0.0006f}, {r * 0.55f, 0.0003f}, {r * 0.92f, 0}, {r, 0.0004f}, {r, 0.0013f}, {r * 0.90f, 0.0027f}};
    for (int k = 1; k <= 12; ++k) { const float t = float(k) / 12; p.push_back({mixf(r * 0.90f, q, 1 - std::pow(1 - t, 2.6f)), 0.0027f + 0.024f * std::pow(t, 1.5f)}); }
    for (const Vec2& w : {Vec2{q, len - 0.0062f}, Vec2{q * 0.80f, len - 0.0056f}, Vec2{q * 0.80f, len - 0.0040f}, Vec2{q, len - 0.0034f}, Vec2{q, len - 0.0003f}, Vec2{q * 0.86f, len}, Vec2{0, len}}) p.push_back(w);
    return lathe(p, 26).paint(kTitanium);
}

// Lobe outline whose lift over the base circle is the valve lift divided by the finger ratio.
static std::vector<Vec2> lobeOutline(const v10::CamProfile& cam, const Datums& d) {
    std::vector<Vec2> o;
    for (int k = 0; k < 120; ++k) {
        const double b = 2 * v10::kPi * k / 120.0;                               // cam angle from the nose
        double y, dy;
        cam.eval(2.0 * v10::wrapSym(b, 2 * v10::kPi), y, dy);                    // cam turns at half crank speed
        const double l = y / d.ratio, dl = dy * 2.0 / d.ratio, r = d.camR + l;   // flat pad contact: support function
        o.push_back({float(r * std::cos(b) - dl * std::sin(b)), float(r * std::sin(b) + dl * std::cos(b))});
    }
    return o;
}

static std::vector<Vec2> sprocket(float pitch, int teeth, float& pr) {
    pr = pitch / (2 * std::sin(kPiF / float(teeth)));
    std::vector<Vec2> o;
    for (int k = 0; k < teeth; ++k)
        for (const Vec2& q : {Vec2{-0.26f, -0.0030f}, Vec2{-0.12f, 0.0016f}, Vec2{0.0f, 0.0024f}, Vec2{0.12f, 0.0016f}, Vec2{0.26f, -0.0030f}, Vec2{0.42f, -0.0040f}}) {
            const float g = 2 * kPiF * (float(k) + 0.5f + q.x) / float(teeth);
            o.push_back({(pr + q.y) * std::cos(g), (pr + q.y) * std::sin(g)});
        }
    return o;
}
static std::vector<Vec2> circle(float r, int n, Vec2 c = {}) { std::vector<Vec2> o; for (int k = 0; k < n; ++k) { const float g = 2 * kPiF * float(k) / float(n); o.push_back({c.x + r * std::cos(g), c.y + r * std::sin(g)}); } return o; }
// Extrusion axis (+Z) turned onto the crank axis (+X); outline x -> up, y -> -z (direction of rotation).
static const Xform kToCrank{{0, 1, 0}, {0, 0, -1}, {-1, 0, 0}, {}};

constexpr float kShaftR = 0.0085f;       // rocker shaft

// VTEC rocker: turns about its shaft at the origin, the valve along +Z, the cam above its roller. Two of them carry a
// screw that presses on a valve; the one between follows the tall lobe and works both once the pins slide across.
static Mesh rockerMesh(const Datums& d, bool valve) {
    Sdf f(kDarkSteel, kSteel);
    const Datums::Valve v = d.valve(0);
    const float l = d.finger, zr = l - d.padOff, tip = dot(v.tip - v.pivot, v.axis), rr = 0.0085f, yr = tip + d.padH - rr, w = valve ? 0.0044f : 0.0052f;
    f.cyl(Sdf::Add, {-w - 0.0015f, 0, 0}, {w + 0.0015f, 0, 0}, kShaftR + 0.0036f, 0.0008f);
    for (int q = -1; q < 2; q += 2) f.capsule(Sdf::Add, {float(q) * w, 0.0010f, 0.0040f}, {float(q) * w, yr, zr}, 0.0026f, 0.0032f, 0.003f);       // cheeks on both sides of the roller
    f.cyl(Sdf::Add, {-w - 0.0028f, yr, zr}, {w + 0.0028f, yr, zr}, 0.0040f, 0.0006f, 0.001f).finish(kSteel);
    if (valve) {
        f.box(Sdf::Add, translate(0, 0.5f * (yr + tip + 0.0070f), 0.5f * (zr + l) + 0.0052f), {w, 0.0042f, 0.5f * (l - zr) - 0.0042f}, 0.0016f, 0.003f);
        f.cyl(Sdf::Add, {0, tip + 0.0022f, l}, {0, tip + 0.0125f, l}, 0.0062f, 0.0010f, 0.002f);
    }
    f.cyl(Sdf::Sub, {-0.02f, 0, 0}, {0.02f, 0, 0}, kShaftR + 0.0001f).finish(kSteel);
    f.cyl(Sdf::Sub, {-w + 0.0012f, yr, zr}, {w - 0.0012f, yr, zr}, rr + 0.0012f).finish(kDarkSteel);
    Mesh m = meshSdf(f, {0.0008f, 0.00004f});
    m.append(cylinder(rr, 2 * w - 0.0030f, 32, 0.0005f).paint(kSteel), alignY({-w + 0.0015f, yr, zr}, {1, 0, 0}));
    if (valve) {       // adjusting screw with its lock nut
        m.append(cylinder(0.0031f, 0.0180f, 18, 0.0004f).paint(kSteel), translate(0, tip, l));
        m.append(nut(0.0062f).paint(kMachined), translate(0, tip + 0.0126f, l));
    }
    return m;
}

// Bridges that hold the rocker shafts below and both camshafts above
static Mesh holderMesh(const Datums& d) {
    Sdf f(kCastAlu, kMachined);
    const Vec3 I = d.valve(0).cam, E = d.valve(2).cam, pi = d.valve(0).pivot, pe = d.valve(2).pivot;
    const float y0 = d.deck + 0.064f, top = I.y + 0.0265f;
    for (int j = 0; j <= d.throws; ++j) {
        const float x = clampf(d.mainX(j), -d.half + d.camEnd, d.half - d.camEnd), w = 0.0080f;
        f.box(Sdf::Add, translate(x, 0.5f * (y0 + I.y) + 0.004f, 0.5f * (pi.z + pe.z)), {w, 0.5f * (I.y - y0) + 0.004f, 0.5f * (pe.z - pi.z) + 0.013f}, 0.002f, 0.004f);
        for (const Vec3& cam : {I, E}) {
            f.cyl(Sdf::Add, {x - w, cam.y, cam.z}, {x + w, cam.y, cam.z}, 0.0225f, 0.0015f, 0.005f);
            const float side = cam.z < 0 ? -1.0f : 1.0f;
            for (float z : {cam.z - side * 0.0225f, cam.z + side * 0.0185f}) f.cyl(Sdf::Add, {x, y0 + 0.004f, z}, {x, top - 0.006f, z}, 0.0072f, 0.001f, 0.004f);
        }
        f.box(Sdf::Add, translate(x, I.y + 0.0150f, 0.5f * (I.z + E.z)), {w - 0.001f, 0.0060f, 0.5f * (E.z - I.z)}, 0.002f, 0.006f);
    }
    for (const Vec3& cam : {I, E}) f.cyl(Sdf::Sub, {-d.half - 0.02f, cam.y, cam.z}, {d.half + 0.02f, cam.y, cam.z}, 0.0140f);
    for (const Vec3& q : {pi, pe}) f.cyl(Sdf::Sub, {-d.half - 0.02f, q.y, q.z}, {d.half + 0.02f, q.y, q.z}, kShaftR + 0.0001f);
    Mesh m = meshSdf(f, {0.0018f, 0.00010f});
    for (int j = 0; j <= d.throws; ++j) for (const Vec3& cam : {I, E}) {
        const float x = clampf(d.mainX(j), -d.half + d.camEnd, d.half - d.camEnd), side = cam.z < 0 ? -1.0f : 1.0f;
        for (float z : {cam.z - side * 0.0225f, cam.z + side * 0.0185f}) m.append(hexBolt(0.0070f).paint(kSteel), translate(x, top - 0.0062f, z));
    }
    return m;
}

void buildRotating(BuildContext& c) {
    const Datums& d = c.d;
    const EngineSpec& s = c.s;
    Assembly& a = c.a;
    Mesh crank, rod, piston;
    crank = crankMesh(d, s); rod = rodMesh(d, s); piston = pistonMesh(d, s);
    crank.bind(kFieldLump, [](const Vertex&) { return float(lump::kOilGallery); });
    // Timing sprockets on the nose: one row per bank
    const float cp = d.rockers ? 0.0064f : 0.0080f;
    float rCrank, rCam;
    const auto sc = sprocket(cp, 23, rCrank), sk = sprocket(cp, 46, rCam);
    const float xRow[2] = {d.frontX + 0.0115f, d.frontX + 0.0245f};
    for (int b = 0; b < d.banks; ++b) crank.append(extrude(sc, 0.0052f, 0.0005f, {circle(d.rockers ? 0.0150f : 0.0195f, 32)}).paint(kDarkSteel), translate(xRow[b] + 0.0026f, 0, 0) * kToCrank);
    a.part("crankshaft", std::move(crank), gRotating, kClipCross, cSteel).anim = Anim::Crank;
    a.parts.back().explode = {0, -0.14f, 0};

    Part& pr = a.part("connecting rod", std::move(rod), gRotating, 0);
    pr.anim = Anim::Rod; pr.count = d.cylinders;
    piston.bind(kFieldLump, [](const Vertex&) { return float(lump::kPiston); });
    Part& pp = a.part("piston", std::move(piston), gRotating, 0);
    pp.anim = Anim::Piston; pp.count = d.cylinders;

    // Valves with spring retainers; one mesh per side, two instances for every cylinder
    for (int e = 0; e < 2; ++e) {
        const v10::ValveSpec& v = e ? s.exhaust : s.intake;
        Mesh m = valveMesh(float(v.dia), float(v.stem), d.stemLen);
        m.append(lathe({{0.0030f, 0}, {0.0070f, 0}, {0.0075f, 0.0022f}, {0.0128f, 0.0026f}, {0.0132f, 0.0044f}, {0.0066f, 0.0052f}, {0.0052f, 0.0066f}, {0.0030f, 0.0066f}}, 28).paint(kTitanium), translate(0, d.stemLen - 0.0112f, 0));
        if (e) m.bind(kFieldLump, [](const Vertex&) { return float(lump::kExValve); });
        Part& p = a.part(e ? "exhaust valve" : "intake valve", std::move(m), gValvetrain, 0);
        p.anim = Anim::Valve; p.sub = e; p.count = 2 * d.cylinders;
        Part& q = a.part(e ? "exhaust spring" : "intake spring", helix(0.0112f, 0.00185f, 0.0345f, 6.6f, 9, 22).paint(kSpring), gValvetrain, 0);
        q.anim = Anim::Spring; q.sub = e; q.count = 2 * d.cylinders;
        if (d.rockers) {
            Part& r = a.part(e ? "exhaust rocker" : "intake rocker", rockerMesh(d, true), gValvetrain, 0);
            r.anim = Anim::Finger; r.sub = e; r.count = 2 * d.cylinders;
            Part& h = a.part(e ? "VTEC exhaust rocker" : "VTEC intake rocker", rockerMesh(d, false), gValvetrain, 0);
            h.anim = Anim::HighRocker; h.sub = e; h.count = d.cylinders;
            continue;
        }
        // Solid finger follower with a coated pad: pivot at the origin, valve tip along +Z
        Sdf f(kDarkSteel, kGold);
        const float l = d.finger;
        f.capsule(Sdf::Add, {0, 0, 0}, {0, 0.001f, l}, 0.0062f, 0.0048f);
        f.box(Sdf::Add, translate(0, 0.0012f, 0.5f * l), {0.0046f, 0.0034f, 0.46f * l}, 0.0016f, 0.003f);
        f.cyl(Sdf::Add, {-0.0066f, -0.0310f, l - d.padOff}, {0.0066f, -0.0310f, l - d.padOff}, 0.0365f, 0.0005f, 0.0015f).finish(kGold);
        f.half(Sdf::And, {0, -1, 0}, 0.0052f).finish(kDarkSteel);
        f.half(Sdf::And, {0, 0, 1}, l + 0.004f).half(Sdf::And, {0, 0, -1}, 0.0058f);
        f.capsule(Sdf::Sub, {0, -0.0068f, 0}, {0, -0.0069f, 0}, 0.0046f, 0.0046f);
        Mesh g = meshSdf(f, {0.0007f, 0.00004f});
        Part& r = a.part(e ? "exhaust finger" : "intake finger", std::move(g), gValvetrain, 0);
        r.anim = Anim::Finger; r.sub = e; r.count = 2 * d.cylinders;
    }
    // Pivot posts; or shafts for the rockers, in the holders that carry both camshafts
    Mesh posts;
    if (d.rockers) {
        const Datums::Valve I = d.valve(0), E = d.valve(2);
        for (const auto& v : {I, E}) posts.append(cylinder(kShaftR, 2 * d.half - 0.020f, 28, 0.0008f).paint(kSteel), alignY({-d.half + 0.010f, v.pivot.y, v.pivot.z}, {1, 0, 0}));
        a.part("rocker shafts", std::move(posts), gValvetrain, kClipCross, cSteel).explode = {0, 0.225f, 0};
        a.part("cam holders", holderMesh(d), gValvetrain, kClipCross, cAlu).explode = {0, 0.30f, 0};
    } else {
        for (int i = 0; i < d.cylinders; ++i) for (int k = 0; k < 4; ++k) { const auto v = d.valve(k); posts.append(lathe({{0, -0.016f}, {0.0052f, -0.016f}, {0.0052f, -0.007f}, {0.0040f, -0.005f}, {0.0040f, -0.003f}, {0, -0.0022f}}, 16).paint(kSteel), d.cyl(i) * alignY(v.pivot, v.axis)); }
        a.part("follower pivots", std::move(posts), gValvetrain, kClipCross);
    }

    // Camshafts, in a frame whose axis is x and whose origin is the cam centre
    for (int b = 0; b < d.banks; ++b) for (int e = 0; e < 2; ++e) {
        const v10::ValveSpec& v = e ? s.exhaust : s.intake;
        const Xform k = d.bankMirror(b);
        const Vec3 cam = d.valve(e ? 2 : 0).cam, axis = d.valve(e ? 2 : 0).axis;
        const Vec3 down = -k.dir(axis);                                    // from the cam towards the follower pad
        const auto lobe = lobeOutline(v10::CamProfile(v), d);
        Mesh m = lathe({{0.0055f, -d.half + 0.006f}, {0.0115f, -d.half + 0.006f}, {0.0115f, d.half + 0.010f}, {0.0055f, d.half + 0.010f}}, 28).paint(kSteel).transformed(alignY({0, 0, 0}, {1, 0, 0}));
        for (int j = 0; j <= d.throws; ++j) { const float x = clampf(d.mainX(j) + (b ? -0.5f : 0.5f) * d.stag, -d.half + d.camEnd, d.half - d.camEnd); m.append(cylinder(0.0138f, 0.0162f, 36).paint(kMachined), alignY({x - 0.0081f, 0, 0}, {1, 0, 0})); }
        const double centre = s.camCentre(e);
        for (int t = 0; t < d.throws; ++t) {
            const int i = d.banks * t + b;
            const float at = float((v10::fireAngle(s, i) + 2 * v10::kPi + (e ? -centre : centre) * v10::kDeg) * 0.5);   // cam angle when this lobe points at its follower
            // Nose direction at theta = 0 is the follower direction turned back against the rotation
            const Vec3 nose = rotX(at).dir(down), side = cross(nose, Vec3{1, 0, 0});
            if (d.rockers) {           // a mild lobe over each valve, the tall one for high revs between them
                const auto low = lobeOutline(v10::CamProfile(e ? s.exhaustLow : s.intakeLow), d);
                const Xform turn{nose, side, cross(nose, side), {d.cylX(i), 0, 0}};
                for (int q = 0; q < 2; ++q) { Xform w = turn; w.T.x += d.valve(e ? 2 + q : q).seat.x; m.append(extrude(low, 0.0090f, 0.0005f).paint(kSteel), w * translate(0, 0, -0.0045f)); }
                m.append(extrude(lobe, 0.0110f, 0.0005f).paint(kSteel), turn * translate(0, 0, -0.0055f));
                continue;
            }
            for (int q = 0; q < 2; ++q) {
                const float x = d.cyl(i).point(d.valve(e ? 2 + q : q).seat).x;
                m.append(extrude(lobe, 0.0125f, 0.0005f).paint(kSteel), Xform{nose, side, cross(nose, side), {x, 0, 0}} * translate(0, 0, -0.00625f));
            }
        }
        if (d.rockers && e) {           // plain sprocket: only the intake camshaft can be turned against the chain
            Mesh ph = extrude(sk, 0.0052f, 0.0005f, {circle(0.0330f, 40)}).paint(kDarkSteel).transformed(translate(xRow[b] + 0.0026f, 0, 0) * kToCrank);
            ph.append(lathe({{0, 0}, {0.0200f, 0}, {0.0350f, 0.0010f}, {0.0350f, 0.0040f}, {0.0200f, 0.0060f}, {0.0160f, 0.0085f}, {0, 0.0085f}}, 48).paint(kDarkSteel), alignY({xRow[b] - 0.0024f, 0, 0}, {1, 0, 0}));
            ph.append(hexBolt(0.0110f).paint(kSteel), alignY({xRow[b] + 0.0060f, 0, 0}, {1, 0, 0}));
            m.append(ph);
        } else {
            // Phaser: sprocket ring, housing and vane cover
            Mesh ph = extrude(sk, 0.0052f, 0.0005f, {circle(0.020f, 40)}).paint(kDarkSteel).transformed(translate(xRow[b] + 0.0026f, 0, 0) * kToCrank);
            ph.append(lathe({{0, 0}, {0.0395f, 0}, {0.0415f, 0.002f}, {0.0415f, 0.0135f}, {0.0395f, 0.0155f}, {0.018f, 0.0165f}, {0.016f, 0.0205f}, {0, 0.0205f}}, 48).paint(kMachined), alignY({xRow[b] + 0.0028f, 0, 0}, {1, 0, 0}));
            for (int j = 0; j < 5; ++j) { const float g = 2 * kPiF * float(j) / 5; ph.append(capScrew(0.0045f).paint(kDarkSteel), alignY({xRow[b] + 0.0180f, 0.030f * std::cos(g), 0.030f * std::sin(g)}, {1, 0, 0})); }
            ph.append(hexBolt(0.0095f).paint(kDarkSteel), alignY({xRow[b] + 0.0225f, 0, 0}, {1, 0, 0}));
            m.append(ph);
        }
        m.bind(kFieldLump, [](const Vertex&) { return float(lump::kOilGallery); });
        const char* name = d.banks < 2 ? (e ? "exhaust camshaft" : "intake camshaft") : b ? (e ? "left exhaust camshaft" : "left intake camshaft") : (e ? "right exhaust camshaft" : "right intake camshaft");
        Part& p = a.part(name, std::move(m), gValvetrain, kClipCross, cSteel);
        p.anim = Anim::Cam; p.idx = b; p.sub = e; p.rest = translate(k.point(cam)); p.explode = k.Y * 0.27f;
    }

    // Timing chain per bank: tangent run over crank, exhaust and intake sprockets, with a slightly bowed slack side
    for (int b = 0; b < d.banks; ++b) {
        const Xform k = d.bankMirror(b);
        struct W { Vec2 c; float r; };
        const Vec3 pi = k.point(d.valve(0).cam), pe = k.point(d.valve(2).cam);
        std::vector<W> w = {{{0, 0}, rCrank}, {{pi.z, pi.y}, rCam}, {{pe.z, pe.y}, rCam}};
        if (cross(w[1].c - w[0].c, w[2].c - w[0].c) < 0) std::swap(w[1], w[2]);     // counter-clockwise order in (z, y)
        std::vector<Vec3> pts;
        const float x = xRow[b];
        for (size_t q = 0; q < 3; ++q) {
            const W &A = w[q], &B = w[(q + 1) % 3], &Z = w[(q + 2) % 3];
            auto outer = [](const W& m, const W& n) {      // normal of the right-hand outer tangent m -> n
                const Vec2 e = n.c - m.c; const float l = length(e), th = std::atan2(e.y, e.x) - std::acos(clampf((m.r - n.r) / l, -1, 1));
                return th;
            };
            const float g0 = outer(Z, A);
            float g1 = outer(A, B);
            while (g1 < g0) g1 += 2 * kPiF;
            const int n = std::max(3, int((g1 - g0) * A.r / 0.003f));
            for (int j = 0; j <= n; ++j) { const float g = mixf(g0, g1, float(j) / float(n)); pts.push_back({x, A.c.y + A.r * std::sin(g), A.c.x + A.r * std::cos(g)}); }
        }
        pts.push_back(pts.front());
        ChainLoop loop;
        loop.path = makePath(pts, 0.002f);
        loop.links = std::max(4, int(std::lround(loop.path.len / cp)));
        loop.links -= loop.links % 2;
        loop.pitch = loop.path.len / float(loop.links);
        // Alternating inner and outer links as two instanced meshes
        for (int o = 0; o < 2; ++o) {
            std::vector<Vec2> pl;
            const float plate = 0.0033f * cp / 0.0080f, pin = 0.0025f * cp / 0.0080f;
            for (int j = 0; j < 9; ++j) { const float g = -kPiF / 2 + kPiF * float(j) / 8; pl.push_back({loop.pitch * 0.5f + plate * std::cos(g), plate * std::sin(g)}); }
            for (int j = 0; j < 9; ++j) { const float g = kPiF / 2 + kPiF * float(j) / 8; pl.push_back({-loop.pitch * 0.5f + plate * std::cos(g), plate * std::sin(g)}); }
            Mesh m;
            const float off = o ? 0.0042f : 0.0028f;
            for (int q = -1; q < 2; q += 2) m.append(extrude(pl, 0.0011f, 0.0002f).paint(kChain), translate(0, 0, float(q) * off - 0.00055f));
            if (!o) for (int q = -1; q < 2; q += 2) m.append(cylinder(pin, 0.0056f, 12, 0.0002f).paint(kSteel), translate(float(q) * loop.pitch * 0.5f, 0, 0) * alignY({0, 0, -0.0028f}, {0, 0, 1}));
            Part& p = a.part(o ? "chain outer links" : "chain inner links", std::move(m), gFront, gfx::kNoShadow | kClipCross);
            p.anim = Anim::Chain; p.idx = b; p.sub = o; p.count = loop.links / 2; p.explode = {0.17f, 0, 0};
        }
        a.chains.push_back(std::move(loop));
        // Guides: a fixed rail and a tensioned one, following the chain runs from outside
        const ChainLoop& L = a.chains.back();
        const float lens[3] = {length(w[1].c - w[0].c), length(w[2].c - w[1].c), length(w[0].c - w[2].c)};
        (void)lens;
        for (int r = 0; r < 2; ++r) {
            // Straight run r starts after the wrap on sprocket r (0: crank -> next, 2: last -> crank)
            float best = 0, s0 = 0; float run = 0, st = 0;
            const float skip = r ? L.path.len * 0.5f : 0;
            for (float q = skip; q < skip + L.path.len * 0.5f; q += 0.004f) {
                const Vec3 t0 = L.path.frame(std::fmod(q, L.path.len)).Y, t1 = L.path.frame(std::fmod(q + 0.012f, L.path.len)).Y;
                if (dot(t0, t1) > 0.99985f) { if (run == 0) st = q; run += 0.004f; if (run > best) { best = run; s0 = st; } } else run = 0;
            }
            std::vector<Vec3> g;
            for (int j = 0; j <= 14; ++j) { const float q = std::fmod(s0 + best * (0.06f + 0.88f * float(j) / 14), L.path.len); const Xform fr = L.path.frame(q); Vec3 n = cross(fr.Y, Vec3{1, 0, 0}); const Vec3 cen{x, 0.5f * (w[1].c.y + w[2].c.y) * 0.6f, 0.5f * (w[1].c.x + w[2].c.x) * 0.6f}; if (dot(n, fr.T - cen) < 0) n = -n; g.push_back(fr.T + n * (0.0068f)); }
            const Path gp = makePath(g, 0.006f);
            Mesh m;
            for (size_t j = 0; j + 1 < gp.p.size(); ++j) { const Vec3 p0 = gp.p[j], p1 = gp.p[j + 1], t = normalize(p1 - p0); m.append(box({0.0052f, 0.52f * length(p1 - p0), 0.0030f}, 0.0004f).paint(r ? kPlastic : kPlastic), Xform{{1, 0, 0}, t, cross(Vec3{1, 0, 0}, t), (p0 + p1) * 0.5f}); }
            a.part("chain guide", std::move(m), gFront, kClipCross).explode = {0.17f, 0, 0};
        }
    }

    // Flywheel, ring gear and clutch pack
    Mesh fw = lathe({{0.022f, 0}, {0.118f, 0}, {0.121f, 0.003f}, {0.121f, 0.013f}, {0.050f, 0.016f}, {0.044f, 0.012f}, {0.022f, 0.012f}}, 80).paint(kSteel);
    std::vector<Vec2> rg; const int teeth = 118;
    for (int k = 0; k < teeth; ++k) for (const Vec2& q : {Vec2{-0.25f, 0.1235f}, Vec2{-0.12f, 0.1285f}, Vec2{0.12f, 0.1285f}, Vec2{0.25f, 0.1235f}}) { const float g = 2 * kPiF * (float(k) + q.x) / float(teeth); rg.push_back({q.y * std::cos(g), q.y * std::sin(g)}); }
    fw.append(extrude(rg, 0.0105f, 0.0004f, {circle(0.1205f, 96)}).paint(kDarkSteel), translate(0, 0.0125f, 0) * rotX(kPiF / 2));
    fw.append(lathe({{0.040f, 0.016f}, {0.088f, 0.016f}, {0.090f, 0.018f}, {0.090f, 0.038f}, {0.082f, 0.044f}, {0.046f, 0.047f}, {0.040f, 0.044f}}, 64).paint(kMachined));
    for (int k = 0; k < 8; ++k) { const float g = 2 * kPiF * float(k) / 8; fw.append(hexBolt(0.0085f).paint(kDarkSteel), translate(0.0315f * std::cos(g), 0.012f, 0.0315f * std::sin(g))); fw.append(capScrew(0.0065f).paint(kDarkSteel), translate(0.0845f * std::cos(g + 0.2f), 0.0415f, 0.0845f * std::sin(g + 0.2f))); }
    a.part("flywheel and clutch", fw.transformed(alignY({d.rearX - 0.006f, 0, 0}, {-1, 0, 0})), gRotating, 0).anim = Anim::Crank;
    a.parts.back().explode = {-0.16f, 0, 0};
}

}  // namespace geo
