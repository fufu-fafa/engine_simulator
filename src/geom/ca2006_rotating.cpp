// The Cosworth's moving parts: a flat crank with bolted-on weights of tungsten alloy, titanium rods two to a pin, pistons that are hardly more than
// a crown, valves pushed shut by gas instead of springs, finger levers, camshafts, and the train of gears that drives them.
#include "ca2006.h"
#include "rotating.h"
#include "../render/renderer.h"

namespace geo {

using gfx::kClipCross;

namespace {

using L = Ca2006Lines;

Mesh crankMesh(const Datums& d, const EngineSpec& s, const L& l) {      // drawn at theta = 0
    Sdf f(kSteel, kMachined);
    const float rm = 0.5f * float(s.mainDia), rp = 0.5f * float(s.pinDia), R = d.R, pinHalf = d.rodW + 0.0006f, web = 0.0160f, main = 0.5f * d.pitch - pinHalf - web;
    constexpr float kWeight = 0.0495f, kSeat = 0.0365f, kSpan = 0.62f;       // the weights reach out so far, begin here, and span this angle either way
    const auto sector = [](float r0, float r1, float half) { std::vector<Vec2> o; for (int k = 0; k <= 14; ++k) { const float g = -half + 2 * half * float(k) / 14; o.push_back({-r1 * std::cos(g), -r1 * std::sin(g)}); } for (int k = 14; k >= 0; --k) { const float g = -half + 2 * half * float(k) / 14; o.push_back({-r0 * std::cos(g), -r0 * std::sin(g)}); } return o; };
    for (int j = 0; j <= d.throws; ++j) f.cyl(Sdf::Add, {d.mainX(j) - main, 0, 0}, {d.mainX(j) + main, 0, 0}, rm, 0.001f, 0.002f).finish(kMachined);
    Mesh weights;
    for (int t = 0; t < d.throws; ++t) {
        const float x = d.throwX(t);
        const Vec3 u = pinDir(float(v10::pinAngle0(s, t))), w = cross(Vec3{1, 0, 0}, u);
        f.cyl(Sdf::Add, Vec3{x - pinHalf, 0, 0} + u * R, Vec3{x + pinHalf, 0, 0} + u * R, rp, 0.001f, 0.002f).finish(kMachined);
        for (int q = -1; q < 2; q += 2) {
            const float xc = x + float(q) * (pinHalf + 0.5f * web);
            const Xform m{u, w, cross(u, w), {xc, 0, 0}};
            std::vector<Vec2> o;
            for (int k = 0; k <= 20; ++k) { const float g = -1.05f + 2.10f * float(k) / 20; o.push_back({-kWeight * std::cos(g), -kWeight * std::sin(g)}); }
            for (int k = 0; k <= 14; ++k) { const float g = -1.35f + 2.70f * float(k) / 14; o.push_back({R + 0.0245f * std::cos(g), 0.0245f * std::sin(g)}); }
            f.prism(Sdf::Add, m, o, 0.5f * web - 0.0004f, 0.0018f, 0.0022f);
            f.prism(Sdf::Sub, m, sector(kSeat, 0.0600f, kSpan), web, 0, 0.0005f);
            weights.append(extrude(sector(kSeat + 0.0002f, kWeight, kSpan - 0.004f), web - 0.0012f, 0.0007f).paint(kDarkSteel), m * translate(0, 0, -0.5f * web + 0.0006f));
            for (int k = -1; k < 2; k += 2) for (int e = -1; e < 2; e += 2) weights.append(cylinder(0.0034f, 0.0010f, 6, 0.0002f).paint(kMachined), m * translate(-0.0435f * std::cos(0.33f * float(k)), -0.0435f * std::sin(0.33f * float(k)), float(e) * (0.5f * web - 0.0009f)) * (e > 0 ? rotX(kPiF / 2) : rotX(-kPiF / 2)));
        }
        f.cyl(Sdf::Sub, Vec3{x - 0.050f, 0, 0} + u * (R + 0.0010f), Vec3{x + 0.050f, 0, 0} + u * (R + 0.0010f), 0.0080f, 0, 0.0012f).finish(kSteel);       // hollow pin
        for (int q = -1; q < 2; q += 2) f.cyl(Sdf::Sub, Vec3{x + float(q) * 0.5f * d.stag, 0, 0} + u * R, Vec3{x + float(q) * 0.5f * d.stag, 0, 0} + u * (R + 0.03f), 0.0018f);      // oil holes
    }
    f.cyl(Sdf::Add, {d.mainX(0), 0, 0}, {l.xBig + 0.0065f, 0, 0}, 0.0180f, 0.001f, 0.003f).finish(kMachined);
    f.cyl(Sdf::Add, {l.xBig, 0, 0}, {l.xPump + 0.0065f, 0, 0}, 0.0140f, 0.001f, 0.002f).finish(kMachined);
    f.cyl(Sdf::Add, {l.xClutch0 + 0.0002f, 0, 0}, {d.mainX(d.throws), 0, 0}, 0.0290f, 0.0012f, 0.003f).finish(kMachined);        // flange for the clutch
    for (int k = 0; k < 8; ++k) { const float g = 2 * kPiF * float(k) / 8; f.cyl(Sdf::Sub, {d.rearX - 0.03f, 0.0215f * std::cos(g), 0.0215f * std::sin(g)}, {d.rearX + 0.006f, 0.0215f * std::cos(g), 0.0215f * std::sin(g)}, 0.0031f); }
    f.cyl(Sdf::Sub, {d.rearX - 0.05f, 0, 0}, {d.rearX + 0.030f, 0, 0}, 0.0090f);
    Mesh m = meshSdf(f, {0.0015f, 0.00007f});
    m.append(weights);
    // The first of the timing gears and the smaller one for the pumps
    const float p0 = std::atan2(l.pair[0].z, l.pair[0].y), p1 = std::atan2(l.pumpIdler[0].z, l.pumpIdler[0].y);
    m.append(extrude(spur(L::kCrank, l.module, p0), 2 * L::kFace, 0.0005f, {circle(0.0178f, 40)}).paint(kDarkSteel), translate(l.xBig - L::kFace, 0, 0) * kAlongX);
    m.append(extrude(spur(L::kNose, l.module, p1), 2 * L::kFace - 0.0015f, 0.0005f, {circle(0.0138f, 40)}).paint(kDarkSteel), translate(l.xPump - L::kFace, 0, 0) * kAlongX);
    m.append(nut(0.0150f).paint(kDarkSteel), alignY({l.xPump + 0.0040f, 0, 0}, {1, 0, 0}));
    return m;
}

Mesh longRodMesh(const Datums& d, const EngineSpec& s) {        // big end at the origin, small end at +Y; 146 mm long over all [P]
    Sdf f(kTitanium, kMachined);
    const float rb = 0.5f * float(s.pinDia), rs = 0.5f * float(s.wristDia), L0 = d.L, w = 0.5f * d.rodW - 0.0003f, bolt = rb + 0.0060f;
    f.cyl(Sdf::Add, {-w, 0, 0}, {w, 0, 0}, rb + 0.0066f, 0.0012f);
    for (int q = -1; q < 2; q += 2) f.capsule(Sdf::Add, {0, -0.0165f, float(q) * bolt}, {0, 0.0170f, float(q) * bolt}, 0.0070f, 0.0066f, 0.005f);
    f.cyl(Sdf::Add, {-w + 0.0010f, L0, 0}, {w - 0.0010f, L0, 0}, rs + 0.0056f, 0.0012f);
    const Xform m{{0, 0, 1}, {0, 1, 0}, {-1, 0, 0}, {}};    // polygon x -> world z
    f.prism(Sdf::Add, m, {{-0.0165f, 0.014f}, {0.0165f, 0.014f}, {0.0105f, L0 - 0.010f}, {-0.0105f, L0 - 0.010f}}, 0.0072f, 0.0010f, 0.009f);
    for (int q = -1; q < 2; q += 2) { Xform p = m; p.T.x = float(q) * 0.0072f; f.prism(Sdf::Sub, p, {{-0.0098f, 0.036f}, {0.0098f, 0.036f}, {0.0058f, L0 - 0.022f}, {-0.0058f, L0 - 0.022f}}, 0.0050f, 0.0026f, 0.002f).finish(kTitanium); }
    f.cyl(Sdf::Sub, {-0.03f, 0, 0}, {0.03f, 0, 0}, rb + 0.0004f).cyl(Sdf::Sub, {-0.03f, L0, 0}, {0.03f, L0, 0}, rs + 0.0002f);
    f.half(Sdf::And, {1, 0, 0}, w).half(Sdf::And, {-1, 0, 0}, w).half(Sdf::And, {0, -1, 0}, 0.0262f);
    f.box(Sdf::Sub, translate(0, 0, rb + 0.02f), {0.02f, 0.0002f, 0.02f}).box(Sdf::Sub, translate(0, 0, -rb - 0.02f), {0.02f, 0.0002f, 0.02f});      // cap joint
    Mesh b = meshSdf(f, {0.0010f, 0.00005f});
    for (int q = -1; q < 2; q += 2) b.append(capScrew(0.0058f).paint(kDarkSteel), alignY({0, -0.0205f, float(q) * bolt}, {0, -1, 0}));
    b.append(tube(rb + 0.0004f, rb + 0.0001f, 2 * w, 48, 0.00005f).paint(kCopper), alignY({-w, 0, 0}, {1, 0, 0}));       // shells
    b.append(tube(rs + 0.0002f, rs + 0.00005f, 2 * w - 0.0020f, 40, 0.00004f).paint(kBrass), alignY({-w + 0.0010f, L0, 0}, {1, 0, 0}));
    return b;
}

Mesh shortPistonMesh(const Datums& d, const EngineSpec& s) {     // wrist pin at the origin, crown at +Y; 40 mm high [P], one compression ring and one for the oil [P]
    Sdf f(kPiston, kMachined);
    const float r = 0.5f * d.B - 0.00014f, h = float(s.compHeight), rs = 0.5f * float(s.wristDia), foot = h - 0.0400f, k98 = d.B / 0.098f;
    f.begin();                                              // crown: almost flat, a millimetre higher in the middle
    f.cyl(Sdf::Add, {0, h - 0.0142f, 0}, {0, h + 0.0040f, 0}, r, 0.0005f).finish(kMachined);
    f.capsule(Sdf::And, {0, h - 0.9000f, 0.002f}, {0, h - 0.9001f, 0.002f}, 0.9012f, 0.9012f, 0.0005f).finish(kMachined);
    f.end(Sdf::Add).finish(kMachined);
    // Two narrow skirts, coated black, held by a box of thin walls around the pin
    f.begin();
    f.cyl(Sdf::Add, {0, foot, 0}, {0, h - 0.0100f, 0}, r - 0.0002f, 0.001f).finish(kDarkSteel);
    f.cyl(Sdf::Sub, {0, foot - 0.05f, 0}, {0, h - 0.0080f, 0}, r - 0.0028f, 0.003f).finish(kPiston);
    f.box(Sdf::And, {}, {0.0205f * k98, 0.08f, 0.08f}, 0.004f, 0.003f).finish(kPiston);
    f.end(Sdf::Add, 0.003f);
    for (int q = -1; q < 2; q += 2) {
        const float x = float(q);
        f.cyl(Sdf::Add, {x * 0.0112f, 0, 0}, {x * 0.0270f, 0, 0}, rs + 0.0044f, 0.0012f, 0.003f);
        f.box(Sdf::Add, translate(x * 0.0190f, 0.0010f, 0), {0.0014f, 0.0110f, 0.0450f * k98}, 0.001f, 0.004f);
        f.box(Sdf::Add, translate(x * 0.0190f, h - 0.0140f, 0), {0.0060f, 0.0080f, 0.0085f}, 0.002f, 0.005f);
        for (int z = -1; z < 2; z += 2) f.capsule(Sdf::Add, {x * 0.0240f, 0.0020f, float(z) * 0.0070f}, {x * 0.0380f * k98, h - 0.0140f, float(z) * 0.0180f}, 0.0014f, 0.0018f, 0.004f);      // buttresses
    }
    f.box(Sdf::Sub, translate(0, h - 0.0165f, 0), {0.0100f, 0.0120f, 0.0330f * k98}, 0.004f, 0.003f).finish(kPiston);       // open under the crown
    for (int q = -1; q < 2; q += 2) f.cyl(Sdf::Sub, {float(q) * 0.0340f * k98, h - 0.0400f, 0}, {float(q) * 0.0340f * k98, h - 0.0058f, 0}, 0.0100f, 0.002f, 0.002f).finish(kPiston);
    f.cyl(Sdf::Sub, {-0.05f, 0, 0}, {0.05f, 0, 0}, rs + 0.0001f);
    // A shallow pocket for each valve: at dead centre between exhaust and intake they stand over 3 mm open
    for (int k = 0; k < 4; ++k) {
        const Datums::Valve v = d.valve(k);
        const Vec3 c = v.seat - Vec3{0, d.R + d.L, 0} - v.axis * 0.0052f;
        f.cyl(Sdf::Sub, c, c + v.axis * 0.03f, float(k < 2 ? s.intake.dia : s.exhaust.dia) * 0.5f + 0.0010f, 0.0008f, 0.0008f);
    }
    const float gy[2] = {h - 0.0048f, h - 0.0098f}, gw[2] = {0.0005f, 0.0009f};
    for (int k = 0; k < 2; ++k) f.begin().cyl(Sdf::Add, {0, gy[k] - gw[k], 0}, {0, gy[k] + gw[k], 0}, r + 0.01f).cyl(Sdf::Sub, {0, gy[k] - 0.01f, 0}, {0, gy[k] + 0.01f, 0}, r - 0.0030f).end(Sdf::Sub);
    Mesh m = meshSdf(f, {0.0010f, 0.00005f});
    for (int k = 0; k < 2; ++k) m.append(tube(r + 0.0001f, r - 0.0026f, 2 * gw[k] - 0.0002f, 72, 0.0001f).paint(k ? kGold : kDarkSteel), translate(0, gy[k] - gw[k] + 0.0001f, 0));
    m.append(tube(rs, rs - 0.0033f, 0.0520f, 32, 0.0006f).paint(kDarkSteel), alignY({-0.0260f, 0, 0}, {1, 0, 0}));
    return m;
}

constexpr float kCup0 = 0.0498f, kCup1 = 0.0838f;           // the cylinders of the gas springs, from here to there along the stem
constexpr float kGasR = 0.0150f;                            // of their pistons

Mesh fingerMesh(const Datums& d) {                          // pivot at the origin, valve tip along +Z, the pad black with carbon
    Sdf f(kSteel, kDarkSteel);
    const float l = d.finger, w = 0.0055f;
    f.cyl(Sdf::Add, {-w, 0, 0}, {w, 0, 0}, 0.0070f, 0.0006f);
    f.capsule(Sdf::Add, {0, 0.0002f, 0.002f}, {0, 0.0010f, l}, 0.0044f, 0.0036f, 0.002f);
    f.box(Sdf::Add, translate(0, 0.0004f, 0.5f * l), {w, 0.0030f, 0.44f * l}, 0.0012f, 0.003f);
    f.cyl(Sdf::Add, {-w, -0.0300f, l - d.padOff}, {w, -0.0300f, l - d.padOff}, 0.0345f, 0.0004f, 0.0012f).finish(kDarkSteel);
    f.half(Sdf::And, {0, -1, 0}, 0.0070f).finish(kSteel);
    f.half(Sdf::And, {0, 0, 1}, l + 0.0038f).half(Sdf::And, {0, 0, -1}, 0.0072f);
    f.cyl(Sdf::Sub, {-0.02f, 0, 0}, {0.02f, 0, 0}, 0.0043f).finish(kSteel);
    for (int q = -1; q < 2; q += 2) f.box(Sdf::Sub, translate(float(q) * w, -0.0004f, 0.40f * l), {0.0026f, 0.0014f, 0.0058f}, 0.001f).finish(kSteel);
    return meshSdf(f, {0.0007f, 0.00004f});
}

std::vector<std::vector<Vec2>> wheelHoles(float bore, float R, float r, int n, float at) {      // a gear's bore and what is drilled out of its web
    std::vector<std::vector<Vec2>> h = {circle(bore, 36)};
    for (int k = 0; k < n; ++k) { const float g = at + 2 * kPiF * float(k) / float(n); h.push_back(circle(r, 24, {R * std::cos(g), R * std::sin(g)})); }
    return h;
}

}  // namespace

void buildCa2006Rotating(BuildContext& c) {
    const Datums& d = c.d;
    const EngineSpec& s = c.s;
    const L l(d);
    Assembly& a = c.a;
    const auto oil = [](const Vertex&) { return float(lump::kOilGallery); };

    // --- Crank, rods, pistons ---
    Mesh crank = crankMesh(d, s, l);
    crank.bind(kFieldLump, oil);
    a.part("crankshaft", std::move(crank), gRotating, kClipCross, cSteel).anim = Anim::Crank;
    a.parts.back().explode = {0, -0.15f, 0};
    Part& pr = a.part("connecting rod", longRodMesh(d, s), gRotating, 0);
    pr.anim = Anim::Rod; pr.count = d.cylinders;
    Mesh piston = shortPistonMesh(d, s);
    piston.bind(kFieldLump, [](const Vertex&) { return float(lump::kPiston); });
    Part& pp = a.part("piston", std::move(piston), gRotating, 0);
    pp.anim = Anim::Piston; pp.count = d.cylinders;

    // --- Valves, each with a gas-tight piston on its stem, and finger levers ---
    for (int e = 0; e < 2; ++e) {
        const v10::ValveSpec& v = e ? s.exhaust : s.intake;
        const float q = 0.5f * float(v.stem);
        Mesh m = valveMesh(float(v.dia), float(v.stem), d.stemLen);
        m.append(lathe({{q, 0.0738f}, {0.0056f, 0.0738f}, {0.0105f, 0.0756f}, {kGasR - 0.0002f, 0.0760f}, {kGasR - 0.0002f, 0.0774f}, {kGasR - 0.0007f, 0.0779f}, {kGasR - 0.0002f, 0.0784f}, {kGasR - 0.0002f, 0.0800f}, {0.0105f, 0.0804f}, {0.0056f, 0.0814f}, {0.0046f, 0.0840f}, {q, 0.0840f}}, 32).paint(kMachined));
        if (e) m.bind(kFieldLump, [](const Vertex&) { return float(lump::kExValve); });
        Part& p = a.part(e ? "exhaust valve" : "intake valve", std::move(m), gValvetrain, 0);
        p.anim = Anim::Valve; p.sub = e; p.count = 2 * d.cylinders;
        Part& r = a.part(e ? "exhaust finger" : "intake finger", fingerMesh(d), gValvetrain, 0);
        r.anim = Anim::Finger; r.sub = e; r.count = 2 * d.cylinders;
    }
    for (int b = 0; b < 2; ++b) {                           // the cylinders those pistons run in, and the shafts the levers turn on
        const Vec3 up = d.bankMirror(b).Y;
        Mesh cups, shafts;
        for (int t = 0; t < d.throws; ++t) for (int k = 0; k < 4; ++k) {
            const Datums::Valve v = d.valve(k);
            cups.append(lathe({{0.0031f, kCup0}, {kGasR + 0.0018f, kCup0}, {kGasR + 0.0020f, kCup0 + 0.0002f}, {kGasR + 0.0020f, kCup1 - 0.0030f}, {kGasR + 0.0032f, kCup1 - 0.0028f}, {kGasR + 0.0032f, kCup1}, {kGasR + 0.0002f, kCup1}, {kGasR, kCup1 - 0.0004f}, {kGasR, kCup0 + 0.0024f}, {0.0056f, kCup0 + 0.0024f}, {0.0052f, kCup0 + 0.0052f}, {0.0031f, kCup0 + 0.0052f}}, 40).paint(kBrass), d.cyl(2 * t + b) * alignY(v.seat, v.axis));
        }
        for (int e = 0; e < 2; ++e) { const Vec3 p = d.bankMirror(b).point(d.valve(e ? 2 : 0).pivot); shafts.append(cylinder(0.0042f, 2 * d.half - 0.0180f, 24, 0.0005f).paint(kSteel), alignY({-d.half + 0.0090f, p.y, p.z}, {1, 0, 0})); }
        a.part("air springs", std::move(cups), gValvetrain, kClipCross, cSteel).explode = up * 0.195f;
        a.part("follower shafts", std::move(shafts), gValvetrain, kClipCross, cSteel).explode = up * 0.225f;
    }

    // --- Timing gears. A tooth of the crank's points at the right bank's pair, and everything else falls into mesh from there ---
    const Vec2 o{};
    const float m0 = l.module, ph0 = std::atan2(l.pair[0].z, l.pair[0].y), phN = std::atan2(l.pumpIdler[0].z, l.pumpIdler[0].y);
    const auto gear = [&](const char* n, Mesh m, Vec3 at, float ratio, float out) { m.bind(kFieldLump, oil); Part& p = a.part(n, std::move(m), gFront, kClipCross, cSteel); p.anim = Anim::Accessory; p.ratio = ratio; p.rest = translate(at); p.explode = {out, 0, 0}; };
    const float rPair = -float(L::kCrank) / L::kBig, rIdler = -rPair * float(L::kSmall) / L::kIdler, rPump = float(L::kNose) / L::kPump;
    for (int b = 0; b < 2; ++b) {
        const Vec2 P = yz(l.pair[b]), I = yz(l.idler[b]), J = yz(l.pumpIdler[b]), K = yz(l.pump[b]);
        const float phB = meshPhase(L::kCrank, ph0, L::kBig, o, P), phS = std::atan2(I.y - P.y, I.x - P.x), phI = meshPhase(L::kSmall, phS, L::kIdler, P, I);
        {   // The compliant pair: the crank turns the outer gear, and only through eight small springs does that turn the inner one, which takes the
            // sting out of the crank's own twisting before it gets to the valves
            std::vector<std::vector<Vec2>> h = {circle(0.0120f, 36)};
            const float R = 0.62f * 0.5f * m0 * L::kBig;
            for (int k = 0; k < 8; ++k) {
                const float g0 = 2 * kPiF * float(k) / 8; std::vector<Vec2> w;
                for (int j = 0; j <= 6; ++j) { const float g = g0 - 0.27f + 0.54f * float(j) / 6; w.push_back({(R + 0.0056f) * std::cos(g), (R + 0.0056f) * std::sin(g)}); }
                for (int j = 6; j >= 0; --j) { const float g = g0 - 0.27f + 0.54f * float(j) / 6; w.push_back({(R - 0.0056f) * std::cos(g), (R - 0.0056f) * std::sin(g)}); }
                h.push_back(w);
            }
            Mesh m = extrude(spur(L::kBig, m0, phB), 2 * L::kFace, 0.0005f, h).paint(kSteel).transformed(translate(l.xBig - L::kFace, 0, 0) * kAlongX);
            for (int k = 0; k < 8; ++k) { const float g = 2 * kPiF * float(k) / 8, len = 0.0160f; const Vec3 at{l.xBig, R * std::cos(g), R * std::sin(g)}, t{0, -std::sin(g), std::cos(g)}; m.append(helix(0.0040f, 0.0009f, len, 6.0f, 8, 20).paint(kSpring), alignY(at - t * (0.5f * len), t)); }
            m.append(extrude(spur(L::kSmall, m0, phS), 2 * L::kFace, 0.0005f, wheelHoles(0.0120f, 0.0215f, 0.0056f, 6, 0.3f)).paint(kSteel), translate(l.xSmall - L::kFace, 0, 0) * kAlongX);
            m.append(tube(0.0122f, 0.0075f, l.xSmall - l.xBig + 0.0140f, 36).paint(kMachined), alignY({l.xBig - 0.0070f, 0, 0}, {1, 0, 0}));
            gear("compliant gears", std::move(m), l.pair[b], rPair, 0.20f);
        }
        {
            Mesh m = extrude(spur(L::kIdler, m0, phI), 2 * L::kFace, 0.0005f, wheelHoles(0.0110f, 0.0310f, 0.0098f, 8, 0.1f)).paint(kSteel).transformed(translate(l.xSmall - L::kFace, 0, 0) * kAlongX);
            m.append(tube(0.0112f, 0.0070f, 0.0160f, 36).paint(kMachined), alignY({l.xSmall - 0.0080f, 0, 0}, {1, 0, 0}));
            gear("timing gears", std::move(m), l.idler[b], rIdler, 0.24f);
        }
        const float phJ = meshPhase(L::kNose, phN, L::kPumpIdler, o, J), phK = meshPhase(L::kPumpIdler, phJ, L::kPump, J, K);
        Mesh j = extrude(spur(L::kPumpIdler, m0, phJ), 2 * L::kFace - 0.0015f, 0.0005f, wheelHoles(0.0090f, 0.0255f, 0.0080f, 6, 0.2f)).paint(kSteel).transformed(translate(l.xPump - L::kFace, 0, 0) * kAlongX);
        j.append(tube(0.0092f, 0.0055f, 0.0130f, 32).paint(kMachined), alignY({l.xPump - 0.0068f, 0, 0}, {1, 0, 0}));
        gear("pump gears", std::move(j), l.pumpIdler[b], -float(L::kNose) / L::kPumpIdler, 0.28f);
        Mesh k = extrude(spur(L::kPump, m0, phK), 2 * L::kFace - 0.0015f, 0.0005f, {circle(0.0068f, 28)}).paint(kSteel).transformed(translate(l.xPump - L::kFace, 0, 0) * kAlongX);
        k.append(cylinder(0.0070f, l.xPump + 0.0060f - (d.frontX - 0.0300f), 24, 0.0006f).paint(kMachined), alignY({d.frontX - 0.0300f, 0, 0}, {1, 0, 0}));       // reaches back into the pumps
        gear("pump gears", std::move(k), l.pump[b], rPump, 0.28f);

        // --- Camshafts ---
        const Xform bank = d.bankMirror(b);
        for (int e = 0; e < 2; ++e) {
            const v10::ValveSpec& v = e ? s.exhaust : s.intake;
            const Datums::Valve w = d.valve(e ? 2 : 0);
            const Vec3 down = -bank.dir(normalize(Vec3{0, w.axis.y, w.axis.z}));
            const auto lobe = lobeOutline(v10::CamProfile(v), d);
            const float x0 = -d.half + 0.0060f, x1 = l.xSmall + L::kFace + 0.0030f;
            Mesh m = tube(0.0102f, 0.0064f, x1 - x0, 28).paint(kSteel).transformed(alignY({x0, 0, 0}, {1, 0, 0}));
            for (int j2 = 0; j2 <= d.throws; ++j2) { const float x = clampf(d.mainX(j2) + (b ? -0.5f : 0.5f) * d.stag, -d.half + d.camEnd, d.half - d.camEnd); m.append(cylinder(0.0124f, 0.0144f, 36).paint(kMachined), alignY({x - 0.0072f, 0, 0}, {1, 0, 0})); }
            const double centre = s.camCentre(e);
            for (int t = 0; t < d.throws; ++t) {
                const int i = 2 * t + b;
                const float at = float((v10::fireAngle(s, i) + 2 * v10::kPi + (e ? -centre : centre) * v10::kDeg) * 0.5);      // shaft angle when this lobe points at its follower
                const Vec3 nose = rotX(-at).dir(down), side = cross(nose, Vec3{1, 0, 0});                                       // it turns against the crank
                for (int q = 0; q < 2; ++q) m.append(extrude(lobe, 0.0112f, 0.0004f).paint(kDarkSteel), Xform{nose, side, cross(nose, side), {d.cyl(i).point(d.valve(e ? 2 + q : q).tip).x, 0, 0}} * translate(0, 0, -0.0056f));
            }
            const Vec2 C = yz(l.cam[b][e]);
            const float ph = meshPhase(L::kIdler, phI, L::kCam, I, C);
            m.append(extrude(spur(L::kCam, m0, ph), 2 * L::kFace, 0.0005f, wheelHoles(0.0101f, 0.0245f, 0.0072f, 6, ph)).paint(kSteel), translate(l.xSmall - L::kFace, 0, 0) * kAlongX);
            m.append(hexBolt(0.0090f).paint(kDarkSteel), alignY({x1, 0, 0}, {1, 0, 0}));
            m.bind(kFieldLump, oil);
            static const char* name[2][2] = {{"right intake camshaft", "right exhaust camshaft"}, {"left intake camshaft", "left exhaust camshaft"}};
            Part& p = a.part(name[b][e], std::move(m), gValvetrain, kClipCross, cSteel);
            p.anim = Anim::Cam; p.idx = b; p.sub = e; p.ratio = -1; p.rest = translate(l.cam[b][e]); p.explode = bank.Y * 0.27f;
        }
    }

    // --- Carbon clutch, hardly wider than a hand: its basket on the crank, its hub on the gearbox's input shaft ---
    {
        const float x0 = l.xClutch0, len = l.xClutch0 - l.xClutch1, R = 0.0560f;
        Mesh m = lathe({{0.0100f, 0}, {R - 0.004f, 0}, {R, 0.003f}, {R, 0.0080f}, {0.0320f, 0.0080f}, {0.0300f, 0.0060f}, {0.0100f, 0.0060f}}, 64).paint(kTitanium).transformed(alignY({x0, 0, 0}, {-1, 0, 0}));
        for (int k = 0; k < 12; ++k) { const float g = 2 * kPiF * float(k) / 12; m.append(box({0.5f * len - 0.0060f, 0.0030f, 0.0060f}, 0.0010f).paint(kTitanium), rotX(g) * translate(x0 - 0.5f * len, R - 0.0032f, 0)); }
        for (int k = 0; k < 4; ++k) m.append(clutchPlate(R - 0.0070f, 0.0250f, 0.0034f, 12, true).paint(kCarbon), translate(x0 - 0.0145f - 0.0072f * float(k), 0, 0) * kAlongX);
        m.append(lathe({{0.0300f, 0}, {R, 0}, {R, 0.0045f}, {R - 0.0060f, 0.0065f}, {0.0330f, 0.0100f}, {0.0300f, 0.0085f}}, 64).paint(kTitanium), alignY({x0 - len + 0.0090f, 0, 0}, {-1, 0, 0}));
        for (int k = 0; k < 12; ++k) { const float g = 2 * kPiF * (float(k) + 0.5f) / 12; m.append(box({0.0008f, 0.0125f, 0.0040f}, 0.0004f).paint(kSpring), rotX(g) * translate(x0 - len + 0.0020f, 0.0310f, 0)); }      // fingers of the spring
        for (int k = 0; k < 8; ++k) { const float g = 2 * kPiF * float(k) / 8; m.append(capScrew(0.0055f).paint(kDarkSteel), alignY({x0 - 0.0060f, 0.0215f * std::cos(g), 0.0215f * std::sin(g)}, {-1, 0, 0})); }
        Part& p = a.part("carbon clutch, basket", std::move(m), gRotating, kClipCross, cSteel);
        p.anim = Anim::Crank; p.explode = {-0.14f, 0, 0};
        Mesh h = tube(0.0240f, 0.0100f, 0.0320f, 48, 0.0008f).paint(kTitanium).transformed(alignY({x0 - 0.0105f, 0, 0}, {-1, 0, 0}));
        for (int k = 0; k < 3; ++k) h.append(clutchPlate(R - 0.0090f, 0.0250f, 0.0032f, 10, false).paint(kCarbon), translate(x0 - 0.0110f - 0.0072f * float(k), 0, 0) * kAlongX);
        Part& q = a.part("carbon clutch, hub", std::move(h), gRotating, kClipCross, cSteel);
        q.anim = Anim::ClutchHub; q.ratio = -1; q.explode = {-0.20f, 0, 0};
    }
}

}  // namespace geo
