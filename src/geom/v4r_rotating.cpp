// The Panigale's crank train and desmodromic valve gear: crankshaft with pins 70 degrees apart, titanium rods, pistons,
// valves with an opening and a closing rocker each, camshafts with two kinds of lobes, chains, gears, alternator rotor.
#include "rotating.h"
#include "v4r.h"
#include "../render/renderer.h"

namespace geo {

using gfx::kClip;
using gfx::kClipCross;

std::vector<Vec2> spur(int teeth, float m, float phase) {
    const float r = 0.5f * m * float(teeth), pitch = 2 * kPiF / float(teeth);
    std::vector<Vec2> o;
    for (int k = 0; k < teeth; ++k)
        for (const Vec2& q : {Vec2{-0.37f, -1.15f}, Vec2{-0.23f, 0.0f}, Vec2{-0.12f, 0.95f}, Vec2{0.12f, 0.95f}, Vec2{0.23f, 0.0f}, Vec2{0.37f, -1.15f}}) {
            const float g = phase + pitch * (float(k) + q.x), l = r + q.y * m;
            o.push_back({l * std::cos(g), l * std::sin(g)});
        }
    return o;
}

float meshPhase(int na, float pa, int nb, Vec2 a, Vec2 b) {
    const Vec2 ab = b - a;
    const float to = std::atan2(ab.y, ab.x), da = 2 * kPiF / float(na), db = 2 * kPiF / float(nb);
    const float g = (pa - to) / da, f = g - std::floor(g);             // how far past the line of centres the next tooth of A is
    return to + kPiF - (f + 0.5f) * db;
}

namespace {

Mesh crankMesh(const Datums& d, const EngineSpec& s, const V4rLines& l) {      // drawn at theta = 0
    Sdf f(kDarkSteel, kSteel);
    const float rm = 0.5f * float(s.mainDia), rp = 0.5f * float(s.pinDia), R = d.R, pinHalf = d.rodW + 0.0006f, web = 0.0130f, main = 0.5f * d.pitch - pinHalf - web;
    for (int j = 0; j <= d.throws; ++j) f.cyl(Sdf::Add, {d.mainX(j) - main, 0, 0}, {d.mainX(j) + main, 0, 0}, rm, 0.001f, 0.002f).finish(kSteel);
    for (int t = 0; t < d.throws; ++t) {
        const float x = d.throwX(t);
        const Vec3 u = pinDir(float(v10::pinAngle0(s, t))), w = cross(Vec3{1, 0, 0}, u);
        f.cyl(Sdf::Add, Vec3{x - pinHalf, 0, 0} + u * R, Vec3{x + pinHalf, 0, 0} + u * R, rp, 0.001f, 0.002f).finish(kSteel);
        for (int q = -1; q < 2; q += 2) {
            const float xc = x + float(q) * (pinHalf + 0.5f * web);
            std::vector<Vec2> o;
            const float cw = 0.0565f, half = 1.15f;
            for (int k = 0; k <= 18; ++k) { const float g = -half + 2 * half * float(k) / 18; o.push_back({-cw * std::cos(g), -cw * std::sin(g)}); }
            for (int k = 0; k <= 12; ++k) { const float g = -1.30f + 2.6f * float(k) / 12; o.push_back({R + 0.0225f * std::cos(g), 0.0225f * std::sin(g)}); }
            f.prism(Sdf::Add, Xform{u, w, cross(u, w), {xc, 0, 0}}, o, 0.5f * web - 0.0004f, 0.0020f, 0.0025f);
        }
        f.cyl(Sdf::Sub, Vec3{x - 0.040f, 0, 0} + u * (R + 0.0010f), Vec3{x + 0.040f, 0, 0} + u * (R + 0.0010f), 0.0070f, 0, 0.0012f).finish(kDarkSteel);        // hollow pin
        for (int q = -1; q < 2; q += 2) f.cyl(Sdf::Sub, Vec3{x + float(q) * 0.5f * d.stag, 0, 0} + u * R, Vec3{x + float(q) * 0.5f * d.stag, 0, 0} + u * (R + 0.03f), 0.0018f);       // oil holes
    }
    f.cyl(Sdf::Add, {d.mainX(0), 0, 0}, {l.xRotor1 + 0.0100f, 0, 0}, 0.0140f, 0.001f, 0.003f).finish(kSteel);              // left: chain sprocket, alternator
    f.cyl(Sdf::Add, {l.xPinion - l.gearW - 0.0090f, 0, 0}, {d.mainX(d.throws), 0, 0}, 0.0165f, 0.001f, 0.003f).finish(kSteel);      // right: chain sprocket, primary gear
    Mesh m = meshSdf(f, {0.0016f, 0.00007f});
    // The primary gear with its nut
    m.append(extrude(spur(V4rLines::kPinion, V4rLines::kModule, std::atan2(l.idler.z, l.idler.y)), 2 * l.gearW, 0.0006f, {circle(0.0163f, 40)}).paint(kSteel), translate(l.xPinion - l.gearW, 0, 0) * kAlongX);
    m.append(nut(0.0200f).paint(kDarkSteel), alignY({l.xPinion - l.gearW - 0.0010f, 0, 0}, {-1, 0, 0}));
    return m;
}

// Opening rocker: pivot at the origin, valve tip along +Z, the opening lobe on its hard-chromed pad
Mesh openerMesh(const Datums& d) {
    Sdf f(kSteel, kGold);
    const float l = d.finger, w = 0.0046f;
    f.cyl(Sdf::Add, {-w - 0.0008f, 0, 0}, {w + 0.0008f, 0, 0}, 0.0072f, 0.0008f);
    f.capsule(Sdf::Add, {0, 0.0004f, 0.002f}, {0, 0.0012f, l}, 0.0046f, 0.0036f, 0.002f);
    f.box(Sdf::Add, translate(0, 0.0008f, 0.5f * l), {w, 0.0030f, 0.46f * l}, 0.0014f, 0.003f);
    f.cyl(Sdf::Add, {-w, -0.0252f, l - d.padOff}, {w, -0.0252f, l - d.padOff}, 0.0302f, 0.0004f, 0.0012f).finish(kGold);
    f.half(Sdf::And, {0, -1, 0}, 0.0060f).finish(kSteel);
    f.half(Sdf::And, {0, 0, 1}, l + 0.0040f).half(Sdf::And, {0, 0, -1}, 0.0075f);
    f.cyl(Sdf::Sub, {-0.02f, 0, 0}, {0.02f, 0, 0}, 0.0042f).finish(kSteel);
    return meshSdf(f, {0.0007f, 0.00004f});
}

// Closing rocker: pivot at the origin, valve along +Z. Its fork reaches under the collar on the stem, two arms carry the
// pads that ride on the closing lobes, one on either side of the opening rocker
Mesh closerMesh(const Datums& d) {
    Sdf f(kDarkSteel, kGold);
    const Datums::Closer& c = d.closer;
    const float x = 0.0082f;
    f.cyl(Sdf::Add, {-0.0100f, 0, 0}, {0.0100f, 0, 0}, 0.0064f, 0.0008f);
    for (int q = -1; q < 2; q += 2) {
        const float s = float(q);
        f.capsule(Sdf::Add, {s * x, 0, 0.0010f}, {s * 0.0060f, c.armY - 0.0016f, c.armZ - 0.0070f}, 0.0030f, 0.0024f, 0.002f);
        f.capsule(Sdf::Add, {s * 0.0060f, c.armY - 0.0016f, c.armZ - 0.0070f}, {s * 0.0050f, c.armY - 0.0016f, c.armZ + 0.0040f}, 0.0024f, 0.0019f, 0.001f);
        f.capsule(Sdf::Add, {s * x, 0.0010f, 0}, {s * x, c.padY - 0.002f, c.padZ - 0.0012f}, 0.0030f, 0.0024f, 0.002f);
        f.cyl(Sdf::Add, {s * x - 0.0019f, c.padY, c.padZ}, {s * x + 0.0019f, c.padY, c.padZ}, c.padR, 0.0004f, 0.001f).finish(kGold);
    }
    f.cyl(Sdf::Sub, {-0.02f, 0, 0}, {0.02f, 0, 0}, 0.0038f).finish(kSteel);
    return meshSdf(f, {0.0007f, 0.00004f});
}

}  // namespace

std::vector<Vec2> closingOutline(const Datums& d, const v10::CamProfile& cam, bool exhaust, const Xform& bank, float at, float turn) {
    const Datums::Valve v = d.valve(exhaust ? 2 : 0);
    const Vec3 piv = d.closerPivot(v);
    // The pad's way round the lobe
    constexpr int kWay = 720, n = 240;
    std::vector<Vec2> way;
    for (int k = 0; k < kWay; ++k) {
        const float a = 2 * kPiF * float(k) / kWay;                           // how far the shaft has turned
        double y, dy;
        cam.eval(2.0 * v10::wrapSym(a - at, 2 * v10::kPi), y, dy);
        const float b = d.closerAngle(float(y)), cb = std::cos(b), sb = std::sin(b);
        const Vec3 pad = piv + v.axis * (d.closer.padY * cb - d.closer.padZ * sb) + v.out * (d.closer.padY * sb + d.closer.padZ * cb) - v.cam;
        const Vec3 p = rotX(turn * a).dir(bank.dir(pad));
        way.push_back({p.y, p.z});
    }
    // In every direction the lobe ends where the first pad position is in the way, with a tenth of a millimetre to spare
    const float R = d.closer.padR + 0.0001f;
    std::vector<Vec2> o;
    for (int k = 0; k < n; ++k) {
        const float g = 2 * kPiF * float(k) / float(n);
        const Vec2 u{std::cos(g), std::sin(g)};
        float r = 1;
        for (const Vec2& p : way) { const float along = dot(p, u), off = cross(u, p); if (along > 0 && std::fabs(off) < R) r = std::min(r, along - std::sqrt(R * R - off * off)); }
        o.push_back(u * r);
    }
    return o;
}

void buildV4rRotating(BuildContext& c) {
    const Datums& d = c.d;
    const EngineSpec& s = c.s;
    const V4rLines l(d);
    Assembly& a = c.a;
    const auto oil = [](const Vertex&) { return float(lump::kOilGallery); };

    // --- Crank, rods, pistons ---
    const float cp = 0.00635f;                              // silent chain
    const int nCrank = 21;
    float rCrank, rCam;
    const auto sc = sprocket(cp, nCrank, rCrank), sk = sprocket(cp, 2 * nCrank, rCam);
    const auto chainX = [&](int b) { return l.end(b) + l.away(b) * l.chainAt; };
    Mesh crank = crankMesh(d, s, l);
    for (int b = 0; b < 2; ++b) crank.append(extrude(sc, 0.0064f, 0.0005f, {circle(b ? 0.0138f : 0.0160f, 32)}).paint(kDarkSteel), translate(chainX(b) + 0.0032f, 0, 0) * kToCrank);
    {   // Alternator rotor: a steel cup with its magnets, on the left end
        const float w = l.xRotor1 - l.xRotor0;
        crank.append(lathe({{0.0138f, w - 0.0070f}, {0.0440f, w - 0.0070f}, {0.0440f, 0.0f}, {0.0495f, 0.0f}, {0.0505f, 0.0010f}, {0.0505f, w - 0.0010f}, {0.0490f, w}, {0.0138f, w}}, 64).paint(kSteel), alignY({l.xRotor0, 0, 0}, {1, 0, 0}));
        crank.append(hexBolt(0.0110f).paint(kDarkSteel), alignY({l.xRotor1 + 0.0090f, 0, 0}, {1, 0, 0}));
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

    // --- Valves with collar and shim, no springs; two rockers for each ---
    for (int e = 0; e < 2; ++e) {
        const v10::ValveSpec& v = e ? s.exhaust : s.intake;
        const float q = 0.5f * float(v.stem), L = d.stemLen, y = L + d.closer.armY - 0.0020f + 0.0010f;      // top face of the fork
        Mesh m = valveMesh(float(v.dia), float(v.stem), L);
        m.append(lathe({{q, y}, {0.0062f, y}, {0.0064f, y + 0.0006f}, {0.0064f, y + 0.0024f}, {0.0048f, y + 0.0042f}, {q, y + 0.0042f}}, 26).paint(kMachined));         // closing collar on its half rings
        m.append(lathe({{q, L - 0.0050f}, {0.0043f, L - 0.0050f}, {0.0043f, L - 0.0004f}, {0.0036f, L}, {q * 0.5f, L}, {q * 0.5f, L - 0.0010f}, {q, L - 0.0010f}}, 22).paint(kSteel));      // opening shim
        if (e) { for (auto& w : m.v) if (w.mat == kTitanium) w.mat = kSteel; m.bind(kFieldLump, [](const Vertex&) { return float(lump::kExValve); }); }      // steel on the hot side
        Part& p = a.part(e ? "exhaust valve" : "intake valve", std::move(m), gValvetrain, 0);
        p.anim = Anim::Valve; p.sub = e; p.count = 2 * d.cylinders;
        Part& o = a.part(e ? "opening rocker, exhaust" : "opening rocker, intake", openerMesh(d), gValvetrain, 0);
        o.anim = Anim::Finger; o.sub = e; o.count = 2 * d.cylinders;
        Part& k = a.part(e ? "closing rocker, exhaust" : "closing rocker, intake", closerMesh(d), gValvetrain, 0);
        k.anim = Anim::Closer; k.sub = e; k.count = 2 * d.cylinders;
    }
    Mesh pins;                                              // the shafts that the rockers turn on
    for (int i = 0; i < d.cylinders; ++i) for (int e = 0; e < 2; ++e) {
        const Datums::Valve v = d.valve(e ? 2 : 0);
        const Xform q = d.cyl(i);
        pins.append(cylinder(0.0041f, 0.0620f, 18, 0.0004f).paint(kSteel), q * alignY({-0.0310f, v.pivot.y, v.pivot.z}, {1, 0, 0}));
        const Vec3 cl = d.closerPivot(v);
        for (int k = 0; k < 2; ++k) { const float x = d.valve(e ? 2 + k : k).seat.x; pins.append(cylinder(0.0037f, 0.0230f, 18, 0.0004f).paint(kSteel), q * alignY({x - 0.0115f, cl.y, cl.z}, {1, 0, 0})); }
    }
    a.part("follower pivots", std::move(pins), gValvetrain, kClipCross);

    // --- Camshafts. The chain drives one of each bank; the other is geared to it and turns the other way ---
    for (int b = 0; b < 2; ++b) {
        const Xform k = d.bankMirror(b);
        const Vec3 pc[2] = {k.point(d.valve(0).cam), k.point(d.valve(2).cam)};
        const Vec2 at2[2] = {{pc[0].y, pc[0].z}, {pc[1].y, pc[1].z}};
        const int teeth = 44; const float mod = length(at2[1] - at2[0]) / float(teeth);
        const float ph0 = std::atan2(at2[1].y - at2[0].y, at2[1].x - at2[0].x), phase[2] = {ph0, meshPhase(teeth, ph0, teeth, at2[0], at2[1])};
        const float e0 = l.end(b), out = l.away(b);
        for (int e = 0; e < 2; ++e) {
            const v10::ValveSpec& v = e ? s.exhaust : s.intake;
            const Vec3 down = -k.dir(d.valve(e ? 2 : 0).axis);
            const bool driven = !V4rLines::chainDrives(b, e);
            const float turn = driven ? -1.0f : 1.0f;                          // against the chain-driven shaft
            const v10::CamProfile cam(v);
            const auto lobe = lobeOutline(cam, d);
            const float x0 = b ? -d.half + 0.006f : e0 - 0.0220f, x1 = b ? e0 + 0.0220f : d.half - 0.006f;
            Mesh m = tube(0.0092f, 0.0050f, x1 - x0, 28).paint(kSteel).transformed(alignY({x0, 0, 0}, {1, 0, 0}));
            for (int j = 0; j <= d.throws; ++j) { const float x = clampf(d.mainX(j) + (b ? -0.5f : 0.5f) * d.stag, -d.half + d.camEnd, d.half - d.camEnd); m.append(cylinder(0.0112f, 0.0140f, 36).paint(kMachined), alignY({x - 0.0070f, 0, 0}, {1, 0, 0})); }
            const double centre = s.camCentre(e);
            for (int t = 0; t < d.throws; ++t) {
                const int i = 2 * t + b;
                const float at = float((v10::fireAngle(s, i) + 2 * v10::kPi + (e ? -centre : centre) * v10::kDeg) * 0.5);      // shaft angle when this lobe points at its follower
                const Vec3 nose = rotX(turn * at).dir(down), side = cross(nose, Vec3{1, 0, 0});
                const auto closing = closingOutline(d, cam, e, k, at, turn);
                for (int q = 0; q < 2; ++q) {
                    const float x = d.cyl(i).point(d.valve(e ? 2 + q : q).seat).x;
                    m.append(extrude(lobe, 0.0092f, 0.0004f).paint(kSteel), Xform{nose, side, cross(nose, side), {x, 0, 0}} * translate(0, 0, -0.0046f));
                    for (int w = -1; w < 2; w += 2) m.append(extrude(closing, 0.0038f, 0.0003f).paint(kMachined), translate(x + float(w) * 0.0082f - 0.0019f, 0, 0) * kAlongX);
                }
            }
            // Gear, and beside it the chain's sprocket on the shaft that has one
            std::vector<std::vector<Vec2>> holes = {circle(0.0091f, 32)};
            for (int h = 0; h < 6; ++h) { const float g = 2 * kPiF * float(h) / 6 + phase[e]; holes.push_back(circle(0.0105f, 26, {0.0285f * std::cos(g), 0.0285f * std::sin(g)})); }
            m.append(extrude(spur(teeth, mod, phase[e]), 0.0070f, 0.0005f, holes).paint(kSteel), translate(e0 + out * l.camGear - 0.0035f, 0, 0) * kAlongX);
            if (!driven) m.append(extrude(sk, 0.0064f, 0.0005f, {circle(0.0091f, 32)}).paint(kDarkSteel), translate(chainX(b) + 0.0032f, 0, 0) * kToCrank);
            m.append(hexBolt(0.0085f).paint(kDarkSteel), alignY({b ? x1 : x0, 0, 0}, {out, 0, 0}));
            m.bind(kFieldLump, oil);
            static const char* name[2][2] = {{"front intake camshaft", "front exhaust camshaft"}, {"rear intake camshaft", "rear exhaust camshaft"}};
            Part& p = a.part(name[b][e], std::move(m), gValvetrain, kClipCross, cSteel);
            p.anim = Anim::Cam; p.idx = b; p.sub = e; p.ratio = turn; p.rest = translate(pc[e]); p.explode = k.Y * 0.25f;
        }

        // --- Timing chain: round the crank's sprocket and that of one camshaft ---
        const int drives = V4rLines::chainDrives(b, 1) ? 1 : 0;
        const Vec2 cc{0, 0}, ck{pc[drives].z, pc[drives].y};
        const float x = chainX(b), dist = length(ck), axis = std::atan2(ck.y, ck.x), open = std::acos((rCam - rCrank) / dist);
        std::vector<Vec3> pts;                             // counter-clockwise in (z, y), as the chain runs
        const auto arc = [&](Vec2 o, float r, float g0, float g1) { const int n = std::max(4, int((g1 - g0) * r / 0.003f)); for (int j = 0; j <= n; ++j) { const float g = mixf(g0, g1, float(j) / float(n)); pts.push_back({x, o.y + r * std::sin(g), o.x + r * std::cos(g)}); } };
        arc(ck, rCam, axis - (kPiF - open), axis + (kPiF - open));
        arc(cc, rCrank, axis + (kPiF - open), axis + 2 * kPiF - (kPiF - open));
        pts.push_back(pts.front());
        ChainLoop loop;
        loop.path = makePath(pts, 0.002f);
        loop.links = std::max(4, int(std::lround(loop.path.len / cp))); loop.links -= loop.links % 2;
        loop.pitch = loop.path.len / float(loop.links); loop.teeth = float(nCrank);
        for (int o = 0; o < 2; ++o) {
            std::vector<Vec2> pl;
            for (int j = 0; j < 9; ++j) { const float g = -kPiF / 2 + kPiF * float(j) / 8; pl.push_back({loop.pitch * 0.5f + 0.0027f * std::cos(g), 0.0027f * std::sin(g)}); }
            for (int j = 0; j < 9; ++j) { const float g = kPiF / 2 + kPiF * float(j) / 8; pl.push_back({-loop.pitch * 0.5f + 0.0027f * std::cos(g), 0.0027f * std::sin(g)}); }
            Mesh m;
            if (o) for (int q = -1; q < 2; q += 2) m.append(extrude(pl, 0.0012f, 0.0002f).paint(kChain), translate(0, 0, float(q) * 0.0034f - 0.0006f));
            else { m.append(extrude(pl, 0.0050f, 0.0002f).paint(kChain), translate(0, 0, -0.0025f)); for (int q = -1; q < 2; q += 2) m.append(cylinder(0.0014f, 0.0090f, 10, 0.0002f).paint(kSteel), translate(float(q) * loop.pitch * 0.5f, 0, 0) * alignY({0, 0, -0.0045f}, {0, 0, 1})); }
            Part& p = a.part(o ? "chain outer links" : "chain inner links", std::move(m), gFront, gfx::kNoShadow | kClipCross);
            p.anim = Anim::Chain; p.idx = b; p.sub = o; p.count = loop.links / 2; p.explode = {out * 0.17f, 0, 0};
        }
        a.chains.push_back(std::move(loop));
        for (int side = -1; side < 2; side += 2) {        // a guide on either straight run
            const float g = axis + float(side) * (kPiF - open);
            const Vec2 n{std::cos(g), std::sin(g)}, p0 = cc + n * (rCrank + 0.0060f), p1 = ck + n * (rCam + 0.0060f), t = p1 - p0;
            Mesh m = box({0.0050f, 0.5f * length(t) * 0.70f, 0.0028f}, 0.0012f).paint(kPlastic);
            const Vec3 ty = normalize(Vec3{0, t.y, t.x});
            a.part("chain guide", m.transformed(Xform{{1, 0, 0}, ty, cross(Vec3{1, 0, 0}, ty), {x, 0.5f * (p0.y + p1.y), 0.5f * (p0.x + p1.x)}}), gFront, kClipCross).explode = {out * 0.17f, 0, 0};
        }
    }
}

}  // namespace geo
