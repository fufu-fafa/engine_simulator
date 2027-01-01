// The Cosworth's air path: throttle bodies on the heads, a carbon trumpet bolted to each through the floor of the air box, an injector hanging
// above every mouth, a flat filter over them all, and the box itself, which reaches forward to the opening above the driver's head.
#include "ca2006.h"
#include "fittings.h"
#include <thread>
#include "../render/renderer.h"

namespace geo {

using gfx::kCasing;
using gfx::kClip;
using gfx::kClipCross;

namespace {

constexpr float kInHead = 0.0855f;              // of the port's length
struct Runner { Vec3 at, dir; float plate, mouth; Vec3 p(float s) const { return at + dir * s; } };      // straight up from the head; distances from its flange

Runner runner(const BuildContext& c, int i) {
    const Xform q = c.d.cyl(i);
    Runner r;
    r.at = q.point(c.d.inFlange); r.dir = q.dir(c.d.inDir);
    r.plate = std::max(0.0120f, float(c.s.portLen) - kInHead); r.mouth = r.plate + float(c.s.trumpetLen);
    return r;
}

Mesh bodyMesh(float ri, float below) {          // bore along +Y, plate shaft along X, plate at y = 0
    Sdf f(kMachined, kMachined);
    const float ro = ri + 0.0036f;
    f.cyl(Sdf::Add, {0, -below, 0}, {0, 0.0110f, 0}, ro, 0.0006f);
    f.box(Sdf::Add, translate(0, -below + 0.0024f, 0), {ri + 0.0095f, 0.0024f, ri + 0.0040f}, 0.0018f, 0.001f);
    f.cyl(Sdf::Add, {-ri - 0.0140f, 0, 0}, {ri + 0.0140f, 0, 0}, 0.0068f, 0.001f, 0.004f);
    f.cyl(Sdf::Sub, {0, -0.03f, 0}, {0, 0.03f, 0}, ri);
    f.cyl(Sdf::Sub, {-0.06f, 0, 0}, {0.06f, 0, 0}, 0.0036f);
    Mesh m = meshSdf(f, {0.0012f, 0.00006f});
    m.append(lathe({{ri, 0.0095f}, {ro + 0.0056f, 0.0095f}, {ro + 0.0062f, 0.0101f}, {ro + 0.0062f, 0.0129f}, {ro + 0.0056f, 0.0135f}, {ri, 0.0135f}}, 72).paint(kMachined));      // the rim that the trumpet's foot stands on
    return m;
}

struct Box { float floor, joint, top, x, z; };              // of the air box: heights; half length and width

Mesh boxMesh(const Box& b, bool lid, Vec3 mouth, float rMouth, float rIn, const std::vector<Runner>& run, float rHole) {
    Sdf f(kCarbon, kCarbon);
    const auto body = [&](Sdf::Mode m, float in) {
        f.begin();
        f.box(Sdf::Add, translate(0, 0.5f * (b.floor + b.top), 0), {b.x - in, 0.5f * (b.top - b.floor) - in, b.z - in}, 0.034f - in);
        // The way in: narrow at the roll hoop, wider and wider until the air has all but come to rest above the filter
        std::vector<Vec3> way; std::vector<float> wide;
        for (const Vec3& p : spline({{-0.150f, b.top - 0.080f, 0}, {0.020f, b.top - 0.052f, 0}, {0.190f, b.top - 0.012f, 0}, {0.350f, mixf(b.top, mouth.y, 0.62f), 0}, mouth + Vec3{-0.060f, -0.004f, 0}, mouth + Vec3{0.05f, 0.0f, 0}}, 0.050f).p) {
            const float u = clampf((mouth.x - p.x) / (mouth.x - 0.080f), 0, 1);
            way.push_back(p); wide.push_back((p.x > 0.02f ? mixf(rMouth, rIn + 0.012f, smoothf(0, 1, u)) : mixf(rIn + 0.012f, 0.084f, smoothf(0.02f, -0.15f, p.x))) + 0.0036f - in);
        }
        f.duct(Sdf::Add, way, wide, 0.045f);
        f.end(m).finish(kCarbon);
    };
    body(Sdf::Add, 0);
    if (lid) f.torus(Sdf::Add, alignY(mouth + Vec3{-0.0035f, 0, 0}, {1, 0, 0}), rMouth + 0.0050f, 0.0060f, 0.004f);
    f.box(Sdf::Add, translate(0, b.joint, 0), {b.x + 0.0070f, 0.0036f, b.z + 0.0070f}, 0.0026f, 0.002f);
    body(Sdf::Sub, 0.0036f);
    if (!lid) {
        for (const Runner& r : run) { const float s = (b.floor - r.at.y) / r.dir.y; f.cyl(Sdf::Sub, r.p(s - 0.02f), r.p(s + 0.02f), rHole); }
        f.half(Sdf::And, {0, 1, 0}, b.joint - 0.0003f);
    } else f.half(Sdf::And, {0, -1, 0}, -(b.joint + 0.0003f)).half(Sdf::And, {1, 0, 0}, mouth.x);
    Mesh m = meshSdf(f, {0.0020f, 0.00010f, 28, 0.0012f, false});
    flatten(m);
    return m;
}

}  // namespace

void buildCa2006Intake(BuildContext& c) {
    const Datums& d = c.d;
    const v10::EngineSpec& s = c.s;
    Assembly& a = c.a;
    const float rt = 0.5f * float(s.throttleDia), rp = 0.5f * float(s.portDia), rm = 0.5f * float(s.trumpetDia), up = 0.40f;
    std::vector<Runner> run;
    for (int i = 0; i < d.cylinders; ++i) run.push_back(runner(c, i));

    Mesh stubs, bodies, trumpets, bases, injectors, screws;
    const Mesh body = bodyMesh(rt, run[0].plate - 0.0004f);
    const float mouthY = run[0].p(run[0].mouth).y, hang = 0.0580f;      // how high above the trumpets the fuel rails hang
    for (int i = 0; i < d.cylinders; ++i) {
        const Runner& r = run[size_t(i)];
        const Vec3 y = r.dir, x{1, 0, 0};
        const Xform fr{x, y, cross(x, y), r.p(r.plate)};
        const Path all = makePath({r.p(-0.002f), r.p(r.mouth + 0.002f)}, 0.002f);
        bodies.append(body, fr);
        const float t0 = r.plate + 0.0138f;
        const auto wall = [&](float q) { const float u = clampf((q - 0.002f - t0) / (r.mouth - t0), 0, 1); return mixf(rt, rm, u) + 0.0018f + 0.0100f * std::pow(smoothf(0.55f, 1.0f, u), 2.0f); };
        // Aluminium foot with its two bolts, and the bell of carbon bonded to it
        bases.append(lathe({{rt, 0}, {rt + 0.0098f, 0}, {rt + 0.0098f, 0.0032f}, {rt + 0.0040f, 0.0044f}, {rt + 0.0032f, 0.0110f}, {rt + 0.0004f, 0.0110f}}, 48).paint(kMachined), Xform{fr.X, fr.Y, fr.Z, r.p(t0)});
        for (int k = -1; k < 2; k += 2) screws.append(capScrew(0.0036f).paint(kDarkSteel), Xform{fr.X, fr.Y, fr.Z, r.p(t0 + 0.0032f)} * translate(float(k) * (rt + 0.0064f), 0, 0));
        Mesh m = sweep(all, wall, 0.0018f, 52, t0 + 0.0060f, r.mouth + 0.002f).paint(kCarbon);
        m.append(ring(wall(r.mouth + 0.002f) - 0.0010f, 0.0017f, 52, 10).paint(kCarbon), all.frame(r.mouth + 0.002f));
        m.bind(kFieldGas, c.cells(c.e.iTrumpet[i], 0, 1, 0, 1));
        { const v10::Pipe& q = c.e.net.pipes[size_t(c.e.iTrumpet[i])]; for (auto& v : m.v) v.field = float(q.o) + clampf((1.0f - (dot(v.p - r.at, r.dir) - r.plate) / (r.mouth - r.plate)) * float(q.n) - 0.5f, 0.0f, float(q.n) - 1.001f); }
        trumpets.append(m);
        Mesh g = tube(rp + 0.0040f, rp + 0.0004f, 0.0016f, 44, 0.0003f).paint(kRubber); stubs.append(g, Xform{fr.X, fr.Y, fr.Z, r.p(-0.0006f)});      // seal under the throttle body
        Mesh pm = cylinder(rt - 0.0002f, 0.0014f, 44, 0.0003f).paint(kBrass).transformed(translate(0, -0.0007f, 0));
        pm.append(cylinder(0.0034f, 2 * rt + 0.0300f, 16, 0.0004f).paint(kSteel), alignY({-rt - 0.0150f, 0, 0}, {1, 0, 0}));
        for (int k = -1; k < 2; k += 2) pm.append(capScrew(0.0022f).paint(kDarkSteel), translate(float(k) * 0.0100f, 0.0027f, 0));
        Part& pl = a.part("throttle plate", std::move(pm), gIntake, kClipCross, cSteel);
        pl.anim = Anim::Plate; pl.rest = fr; pl.explode = {0, up - 0.05f, 0};
        // The injector looks down into the trumpet from above
        const Vec3 tip = r.p(r.mouth) + Vec3{0, hang - 0.0440f, 0};
        Mesh in = lathe({{0, 0}, {0.0034f, 0}, {0.0034f, 0.0060f}, {0.0062f, 0.0072f}, {0.0062f, 0.0270f}, {0.0046f, 0.0290f}, {0.0046f, 0.0400f}, {0, 0.0400f}}, 22).paint(kDarkSteel);
        in.append(box({0.0040f, 0.0060f, 0.0075f}, 0.001f).paint(kPlastic), translate(0, 0.0200f, i % 2 ? -0.0085f : 0.0085f));
        injectors.append(in, translate(tip));
    }
    for (int b = 0; b < 2; ++b) {
        const Vec3 q = run[size_t(b)].p(run[size_t(b)].mouth) + Vec3{0, hang, 0};
        injectors.append(box({1.5f * d.pitch + 0.0240f, 0.0066f, 0.0075f}, 0.0026f).paint(kMachined), translate((b ? -0.5f : 0.5f) * d.stag, q.y, q.z));
        for (int e = -1; e < 2; e += 2) injectors.append(cylinder(0.0052f, 0.0085f, 18, 0.001f).paint(kBrass), alignY({(b ? -0.5f : 0.5f) * d.stag + float(e) * (1.5f * d.pitch + 0.0232f), q.y, q.z}, {float(e), 0, 0}));
    }
    {   // One rail feeds the other
        const Vec3 q = run[0].p(run[0].mouth) + Vec3{0, hang, 0}; const float x = -1.5f * d.pitch - 0.0300f;
        injectors.append(sweep(bentTube({{x + 0.5f * d.stag, q.y, q.z}, {x - 0.0160f, q.y, q.z}, {x - 0.0160f, q.y, -q.z}, {x - 0.5f * d.stag, q.y, -q.z}}, 0.014f), [](float) { return 0.0040f; }, 0, 14).paint(kStainless));
    }
    a.part("throttle seals", std::move(stubs), gIntake, kClip, cResin).explode = {0, up - 0.08f, 0};
    a.part("throttle bodies", std::move(bodies), gIntake, kClip, cAlu).explode = {0, up - 0.05f, 0};
    a.part("trumpet feet", std::move(bases), gIntake, kClip, cAlu).explode = {0, up + 0.10f, 0};
    a.part("trumpet screws", std::move(screws), gIntake, kClipCross, cSteel).explode = {0, up + 0.10f, 0};
    a.part("trumpets", std::move(trumpets), gIntake, kClip, cResin).explode = {0, up + 0.10f, 0};
    a.part("fuel injectors, overhead", std::move(injectors), gIntake, kClipCross, cSteel).explode = {0, up + 0.17f, 0};

    // --- One actuator for all eight throttles, as the rules have it: it turns the right bank's shaft, and a rod takes the left one along ---
    Mesh act;
    for (int b = 0; b < 2; ++b) {
        const Vec3 p = run[size_t(b)].p(run[size_t(b)].plate); const float x0 = (b ? -0.5f : 0.5f) * d.stag, h = 1.5f * d.pitch + rt + 0.0170f;
        act.append(cylinder(0.0034f, 2 * h, 16, 0.0004f).paint(kSteel), alignY({x0 - h, p.y, p.z}, {1, 0, 0}));
        for (int t = 0; t + 1 < d.throws; ++t) act.append(cylinder(0.0070f, 0.0100f, 20, 0.001f).paint(kMachined), alignY({x0 + (1.0f - float(t)) * d.pitch - 0.0050f, p.y, p.z}, {1, 0, 0}));
    }
    const Vec3 pr = run[0].p(run[0].plate); const float xl = -1.5f * d.pitch - rt - 0.0110f;
    act.append(box({0.0030f, 0.0150f, 0.0050f}, 0.0015f).paint(kMachined), translate(xl, pr.y - 0.0110f, pr.z)); act.append(box({0.0030f, 0.0150f, 0.0050f}, 0.0015f).paint(kMachined), translate(xl, pr.y - 0.0110f, -pr.z));
    act.append(cylinder(0.0030f, 2 * pr.z, 14, 0.0004f).paint(kTitanium), alignY({xl, pr.y - 0.0220f, -pr.z}, {0, 0, 1}));
    act.append(cylinder(0.0130f, 0.0620f, 28, 0.0015f).paint(kMachined), alignY({xl + 0.0250f, pr.y - 0.0400f, -0.0350f}, {0, 0, 1}));
    act.append(cylinder(0.0042f, 0.0400f, 16, 0.0005f).paint(kSteel), alignY({xl + 0.0250f, pr.y - 0.0400f, 0.0240f}, {0, 0, 1}));
    act.append(box({0.0200f, 0.0110f, 0.0150f}, 0.002f).paint(kDarkSteel), translate(xl + 0.0250f, pr.y - 0.0640f, -0.0060f));            // servo valve
    a.part("throttle actuator", std::move(act), gIntake, kClipCross, cSteel).explode = {0, up - 0.05f, 0};

    // --- Air box: floor with the trumpets, filter, lid with the way in from the roll hoop ---
    const Box b{run[0].p(run[0].plate + 0.0140f).y + 0.0020f, mouthY + hang + 0.0160f, mouthY + hang + 0.0820f, 1.5f * d.pitch + 0.0700f, std::fabs(run[0].p(run[0].mouth).z) + 0.0580f};
    const Vec3 mouth = v3(c.lay.snorkel[0]);
    Mesh lower, lid;
    { std::thread t([&] { lower = boxMesh(b, false, mouth, 0.5f * float(s.snorkelDia), 0.5f * float(s.ductDia), run, rt + 0.0104f); }); lid = boxMesh(b, true, mouth, 0.5f * float(s.snorkelDia), 0.5f * float(s.ductDia), run, 0); t.join(); }
    const v10::Pipe &pl = c.e.net.pipes[size_t(c.e.iPlenum)], &sn = c.e.net.pipes[size_t(c.e.iSnork[0])], &di = c.e.net.pipes[size_t(c.e.iDirty[0])];
    lower.bind(kFieldGas, [&](const Vertex& v) { return float(pl.o) + clampf((0.5f - v.p.x / float(s.plenumLen)) * float(pl.n) - 0.5f, 0.0f, float(pl.n) - 1.01f); });
    const float in0 = mouth.x - float(s.snorkelLen);
    lid.bind(kFieldGas, [&](const Vertex& v) { return v.p.x > in0 && v.p.y > b.joint + 0.02f ? float(sn.o) + clampf((mouth.x - v.p.x) / (mouth.x - in0) * float(sn.n) - 0.5f, 0.0f, float(sn.n) - 1.001f) : float(di.o); });
    a.part("trumpet tray", std::move(lower), gIntake, kClip | kCasing, cResin).explode = {0, up + 0.05f, 0};
    a.part("air box", std::move(lid), gIntake, kClip | kCasing, cResin).explode = {0, up + 0.34f, 0};
    Mesh foam = box({b.x - 0.0060f, 0.0075f, b.z - 0.0060f}, 0.0040f).paint(kRedPaint);
    a.part("filter panel", foam.transformed(translate(0, b.joint + 0.0030f, 0)), gIntake, kClip | kCasing, cResin).explode = {0, up + 0.25f, 0};
    Mesh fix;
    for (int k = 0; k < 8; ++k) for (int q = -1; q < 2; q += 2) fix.append(capScrew(0.0034f).paint(kDarkSteel), translate(mixf(-b.x + 0.040f, b.x - 0.040f, float(k) / 7), b.joint + 0.0036f, float(q) * (b.z + 0.0036f)));
    a.part("air box screws", std::move(fix), gIntake, kClip | kCasing, cSteel).explode = {0, up + 0.36f, 0};
}

}  // namespace geo
