// Air path and fuel: ten throttle bodies and trumpets, split surge tank, ducts, twin air cleaners, fuel rails.
#include "assembly.h"
#include "../render/renderer.h"

namespace geo {

using gfx::kCasing;
using gfx::kClip;
using gfx::kClipCross;

struct RunnerPath { Path path; float flange, plate, mouth; };   // arc positions measured from the head flange

// Centreline of one intake runner from the port flange, through the throttle plate, to the bellmouth.
static RunnerPath runner(const BuildContext& c, int i) {
    const Datums& d = c.d;
    const Xform q = d.cyl(i);
    const Vec3 p0 = q.point(d.inFlange), dir = q.dir(d.inDir);
    const float side = i % 2 ? -1.0f : 1.0f;
    const float inHead = 0.083f, toPlate = float(c.s.portLen) - inHead, toMouth = float(c.s.trumpetLen);
    // Leave the head along the port, turn upright beside the engine's centre plane, lean out a little at the top
    const Vec3 p1 = p0 + dir * 0.034f, p2{p0.x, p1.y + 0.040f, side * 0.050f};
    std::vector<Vec3> pts = {p0 - dir * 0.010f, p0, p1, p2, p2 + Vec3{0, 0.045f, side * 0.003f}, p2 + Vec3{0, 0.095f, side * 0.010f}, p2 + Vec3{0, 0.30f, side * 0.050f}};
    RunnerPath r;
    r.path = spline(pts, 0.004f);
    r.flange = 0.010f; r.plate = r.flange + std::max(0.050f, toPlate); r.mouth = std::min(r.plate + toMouth, r.path.len - 0.002f);
    return r;
}

static Mesh bodyMesh(float ri) {   // one throttle body, bore along +Y, plate shaft along X, plate at y = 0
    Sdf f(kCastAlu, kMachined);
    const float ro = ri + 0.0052f;
    f.cyl(Sdf::Add, {0, -0.022f, 0}, {0, 0.024f, 0}, ro, 0.001f);
    f.cyl(Sdf::Add, {0, -0.022f, 0}, {0, -0.0165f, 0}, ro + 0.0065f, 0.001f, 0.003f);
    f.cyl(Sdf::Add, {0, 0.0185f, 0}, {0, 0.024f, 0}, ro + 0.0050f, 0.001f, 0.003f);
    f.cyl(Sdf::Add, {-0.0475f, 0, 0}, {0.0475f, 0, 0}, 0.0082f, 0.0015f, 0.005f);
    for (int k = -1; k < 2; k += 2) f.capsule(Sdf::Add, {float(k) * 0.024f, -0.018f, 0.018f}, {float(k) * 0.024f, 0.020f, 0.018f}, 0.0045f, 0.0045f, 0.004f);
    f.cyl(Sdf::Sub, {0, -0.03f, 0}, {0, 0.03f, 0}, ri);
    f.cyl(Sdf::Sub, {-0.06f, 0, 0}, {0.06f, 0, 0}, 0.0042f);
    return meshSdf(f, {0.0015f, 0.00007f});
}

static Mesh tankMesh(const Datums& d, float yb, float yt, float hw, bool upper) {   // surge tank half shell with resonance ribs
    Sdf f(kResin, kResin);
    const float hl = d.half + 0.004f, ym = mixf(yb, yt, 0.52f), wall = 0.0042f;
    auto body = [&](Sdf::Mode m, float in, Mat mat, float k) {
        f.begin();
        for (int q = -1; q < 2; q += 2) {
            const float z = float(q) * (hw - 0.058f);
            f.capsule(Sdf::Add, {-hl + 0.060f, ym + 0.004f, z}, {hl - 0.060f, ym + 0.004f, z}, 0.058f - in, 0.058f - in, 0).finish(mat);
            f.box(Sdf::Add, translate(0, 0.5f * (yb + ym) + 0.010f, z), {hl - 0.012f - in, 0.5f * (ym - yb) + 0.012f - in, 0.052f - in}, 0.012f, 0.016f).finish(mat);
        }
        f.box(Sdf::Add, translate(0, ym - 0.004f, 0), {hl - 0.030f - in, 0.034f - in, hw - 0.050f}, 0.014f, 0.022f).finish(mat);
        f.capsule(Sdf::Add, {hl - 0.09f, ym, -hw + 0.070f}, {hl + 0.012f, ym + 0.004f, -hw + 0.062f}, 0.044f - in, 0.0435f - in, 0.014f).finish(mat);
        f.capsule(Sdf::Add, {hl - 0.09f, ym, hw - 0.070f}, {hl + 0.012f, ym + 0.004f, hw - 0.062f}, 0.044f - in, 0.0435f - in, 0.014f).finish(mat);
        f.end(m, k).finish(mat);
    };
    body(Sdf::Add, 0, kResin, 0);
    // Outlet spigots: plain tubes for the hoses to slide over
    for (int q = -1; q < 2; q += 2) f.cyl(Sdf::Add, {hl - 0.03f, ym + 0.004f, float(q) * (hw - 0.062f)}, {hl + 0.044f, ym + 0.004f, float(q) * (hw - 0.062f)}, 0.0430f, 0.0008f).finish(kResin);
    // Transverse ribs stiffen the roof panels and set their singing frequencies; a spine runs down the middle
    for (int k = -6; k <= 6; ++k)
        for (int q = -1; q < 2; q += 2) f.torus(Sdf::Add, alignY({float(k) * 0.0325f, ym + 0.004f, float(q) * (hw - 0.058f)}, {1, 0, 0}), 0.0575f, 0.0034f, 0.0045f);
    f.box(Sdf::Add, translate(0, ym + 0.030f, 0), {hl - 0.075f, 0.0050f, 0.0165f}, 0.0025f, 0.006f);
    // Joint flange with bolt lugs
    f.box(Sdf::Add, translate(0, ym, 0), {hl - 0.003f, 0.0048f, hw + 0.0075f}, 0.0035f, 0.003f);
    for (int k = 0; k < 6; ++k) for (int q = -1; q < 2; q += 2) f.cyl(Sdf::Add, {mixf(-hl + 0.03f, hl - 0.03f, float(k) / 5), ym - 0.0065f, float(q) * (hw + 0.0070f)}, {mixf(-hl + 0.03f, hl - 0.03f, float(k) / 5), ym + 0.0065f, float(q) * (hw + 0.0070f)}, 0.0082f, 0.001f, 0.003f);
    body(Sdf::Sub, wall, kPlastic, 0);
    for (int q = -1; q < 2; q += 2) f.cyl(Sdf::Sub, {hl - 0.03f, ym + 0.004f, float(q) * (hw - 0.062f)}, {hl + 0.08f, ym + 0.004f, float(q) * (hw - 0.062f)}, 0.039f).finish(kPlastic);
    f.half(Sdf::And, {1, 0, 0}, hl + 0.046f);
    f.half(Sdf::And, {0, upper ? -1.0f : 1.0f, 0}, upper ? -(ym + 0.0004f) : ym - 0.0004f);
    return meshSdf(f, {0.0021f, 0.00011f, 28, 0.0009f, false});
}

static Mesh airboxMesh(Vec3 c, float side, float k) {        // k: size against a 6.5-litre box
    Sdf f(kPlastic, kPlastic);
    const Vec3 h{0.125f * k, 0.072f * k, 0.088f * k};
    f.box(Sdf::Add, translate(c), h, 0.022f);
    f.box(Sdf::Add, translate(c + Vec3{0.004f, 0.012f, 0}), {h.x + 0.006f, 0.0055f, h.z + 0.006f}, 0.004f, 0.003f);
    for (int q = -3; q <= 3; ++q) f.box(Sdf::Add, translate(c + Vec3{float(q) * 0.030f * k, h.y - 0.006f, 0}), {0.0035f, 0.0095f, h.z - 0.018f}, 0.002f, 0.003f);
    for (int q = -2; q <= 2; ++q) f.box(Sdf::Add, translate(c + Vec3{float(q) * 0.040f * k, -0.028f * k, side * (h.z - 0.002f)}), {0.0035f, 0.036f * k, 0.0055f}, 0.002f, 0.003f);
    const auto spigot = [&](float dir, Vec3 at, float out, float in) {
        f.cyl(Sdf::Add, c + at + Vec3{dir * (h.x - 0.025f), 0, 0}, c + at + Vec3{dir * (h.x + 0.025f), 0, 0}, out, 0.001f, 0.008f);
        return [=, &f] { f.cyl(Sdf::Sub, c + at + Vec3{dir * (h.x - 0.035f), 0, 0}, c + at + Vec3{dir * (h.x + 0.075f), 0, 0}, in); };
    };
    const auto a = spigot(1, {0, -0.026f, side * 0.038f}, 0.0355f, 0.031f), b = spigot(1, {0, -0.024f, -side * 0.040f}, 0.0415f, 0.037f), d = spigot(-1, {0, 0.022f, 0}, 0.0425f, 0.039f);
    f.box(Sdf::Sub, translate(c), h - Vec3{0.004f, 0.004f, 0.004f}, 0.018f);
    a(); b(); d();
    return meshSdf(f, {0.0026f, 0.00014f, 28, 0.0009f, false});
}

// The tank sits on the bellmouths, the air cleaners level with its outlets.
static float bellmouthTop(const BuildContext& c) {
    float y = -1;
    for (int i = 0; i < c.d.cylinders; ++i) { const RunnerPath r = runner(c, i); y = std::max(y, r.path.at(r.mouth).y); }
    return y;
}
static float tankSplit(float mouthY) { return mixf(mouthY - 0.040f, mouthY + 0.082f, 0.52f); }
static float airCleanerScale(const v10::EngineSpec& s) { return std::cbrt(float(s.airboxVol) / 0.0065f); }
float airCleanerBase(const BuildContext& c) { return tankSplit(bellmouthTop(c)) - 0.028f - 0.072f * airCleanerScale(c.s); }

void buildIntake(BuildContext& c) {
    const Datums& d = c.d;
    Assembly& a = c.a;
    const v10::EngineSpec& s = c.s;
    const float rt = float(s.throttleDia) * 0.5f, rp = float(s.portDia) * 0.5f, rm = float(s.trumpetDia) * 0.5f;
    std::vector<RunnerPath> run;
    float mouthY = -1, plateY = 0;
    for (int i = 0; i < d.cylinders; ++i) { run.push_back(runner(c, i)); mouthY = std::max(mouthY, run.back().path.at(run.back().mouth).y); plateY += run.back().path.at(run.back().plate).y / d.cylinders; }
    const Vec3 m0 = run[0].path.at(run[0].mouth);

    // --- Runners: port adapter below the plate, trumpet with a rolled bellmouth above it ---
    Mesh adapters, trumpets, screws, injectors, plates;
    const Mesh body = bodyMesh(rt);
    Mesh bodies;
    for (int i = 0; i < d.cylinders; ++i) {
        const RunnerPath& r = run[size_t(i)];
        const float lp = r.plate - 0.0225f;
        const auto rad = [&](float q) { return mixf(rp, rt, smoothf(r.flange, r.plate, q)) + 0.0036f; };
        Mesh m = sweep(r.path, rad, 0.0036f, 40, r.flange, lp).paint(kCastAlu);
        m.bind(kFieldGas, c.cells(c.e.iPort[i], r.flange, r.plate, s.portLen - 0.083f, 0));
        adapters.append(m);
        const Xform fl = r.path.frame(r.flange);
        {   // flange with two studs
            const Xform q = d.cyl(i);
            const Xform w{q.X, normalize(cross(q.dir(d.inDir), q.X)), q.dir(d.inDir), q.point(d.inFlange)};
            std::vector<Vec2> o;
            for (int k = 0; k < 40; ++k) { const float g = 2 * kPiF * float(k) / 40, x = std::cos(g), y = std::sin(g); o.push_back({x * 0.0325f + (x > 0 ? 0.0115f : -0.0115f) * std::fabs(x) * std::fabs(x), y * 0.0262f}); }
            std::vector<Vec2> h; for (int k = 0; k < 36; ++k) { const float g = 2 * kPiF * float(k) / 36; h.push_back({rp * std::cos(g), rp * std::sin(g)}); }
            adapters.append(extrude(o, 0.0068f, 0.0008f, {h}).paint(kMachined), w * translate(0, 0, 0.0004f));
            for (int k = -1; k < 2; k += 2) screws.append(nut(0.0065f).paint(kSteel), w * translate(float(k) * 0.0365f, 0, 0.0072f) * rotX(kPiF / 2));
        }
        (void)fl;
        const Xform tf = r.path.frame(r.plate);
        // Body frame: bore along the runner, shaft along the crank
        const Vec3 ty = tf.Y, tx = normalize(Vec3{1, 0, 0} - ty * ty.x);
        const Xform bf{tx, ty, cross(tx, ty), tf.T};
        bodies.append(body, bf);
        const float b0 = r.plate + 0.0235f, L = r.mouth - b0;
        const auto tr = [&](float q) { const float t = clampf((q - b0) / L, 0, 1); return mixf(rt, rm, t) + 0.0024f + 0.0135f * std::pow(smoothf(0.80f, 1.0f, t), 2.0f); };
        Mesh t = sweep(r.path, tr, 0.0024f, 44, b0, r.mouth).paint(kMachined);
        t.bind(kFieldGas, c.cells(c.e.iTrumpet[i], r.plate, r.mouth, s.trumpetLen, 0));
        trumpets.append(t);
        trumpets.append(ring(tr(r.mouth) - 0.0012f, 0.0021f, 44, 10).paint(kMachined), r.path.frame(r.mouth));
        // Injector aimed at the back of the intake valves
        const float side = i % 2 ? -1.0f : 1.0f;
        const Vec3 tipP = r.path.at(r.flange + 0.021f) + Vec3{0, 0.004f, -side * 0.013f}, up = normalize(Vec3{0, 0.90f, -side * 0.42f});
        Mesh in = lathe({{0, 0}, {0.0040f, 0}, {0.0040f, 0.010f}, {0.0068f, 0.011f}, {0.0068f, 0.034f}, {0.0052f, 0.036f}, {0.0052f, 0.050f}, {0, 0.050f}}, 20).paint(kPlastic);
        in.append(lathe({{0.0035f, 0.0445f}, {0.0072f, 0.0445f}, {0.0072f, 0.0475f}, {0.0035f, 0.0475f}}, 20).paint(kRubber));
        in.append(box({0.0042f, 0.0080f, 0.0095f}, 0.001f).paint(kPlastic), translate(0, 0.025f, -side * 0.0095f));
        injectors.append(in, alignY(tipP, up));
        Part& pl = a.part("throttle plate", [&] { Mesh m = cylinder(rt - 0.0002f, 0.0016f, 40, 0.0003f).paint(kBrass).transformed(translate(0, -0.0008f, 0)); m.append(cylinder(0.0040f, 0.088f, 16, 0.0004f).paint(kSteel), alignY({-0.044f, 0, 0}, {1, 0, 0})); for (int k = -1; k < 2; k += 2) m.append(capScrew(0.0028f).paint(kDarkSteel), translate(float(k) * 0.009f, 0.0032f, 0)); return m; }(), gIntake, kClipCross, cSteel);
        pl.anim = Anim::Plate; pl.rest = bf; pl.explode = {0, 0.40f, 0};
    }
    a.part("port adapters", std::move(adapters), gIntake, kClip, cAlu).explode = {0, 0.32f, 0};
    a.part("adapter nuts", std::move(screws), gIntake, kClipCross, cSteel).explode = {0, 0.34f, 0};
    a.part("throttle bodies", std::move(bodies), gIntake, kClip, cAlu).explode = {0, 0.40f, 0};
    a.part("trumpets", std::move(trumpets), gIntake, kClip, cAlu).explode = {0, 0.46f, 0};
    a.part("fuel injectors", std::move(injectors), gIntake, kClipCross, cSteel).explode = {0, 0.36f, 0};

    // Throttle actuators (one per bank) and coupling shafts
    Mesh act;
    for (int b = 0; b < 2; ++b) {
        const float side = b ? -1.0f : 1.0f;
        const Vec3 pf = run[size_t(b)].path.at(run[size_t(b)].plate), pr = run[size_t(8 + b)].path.at(run[size_t(8 + b)].plate);
        act.append(cylinder(0.0052f, pf.x - pr.x + 0.10f, 16).paint(kSteel), alignY({pr.x - 0.05f, pf.y, pf.z}, {1, 0, 0}));
        act.append(box({0.018f, 0.030f, 0.026f}, 0.004f).paint(kCastAlu), translate(pr.x - 0.066f, pf.y + 0.006f, pf.z + side * 0.004f));
        act.append(cylinder(0.0155f, 0.052f, 28, 0.002f).paint(kDarkSteel), alignY({pr.x - 0.066f, pf.y + 0.020f, pf.z + side * 0.006f}, {0, 1, 0}));
        for (int t = 0; t + 1 < d.throws; ++t) act.append(cylinder(0.0098f, 0.012f, 20, 0.001f).paint(kBrass), alignY({0.5f * (run[size_t(2 * t + b)].path.at(run[size_t(2 * t + b)].plate).x + run[size_t(2 * t + 2 + b)].path.at(run[size_t(2 * t + 2 + b)].plate).x) - 0.006f, pf.y, pf.z}, {1, 0, 0}));
    }
    a.part("throttle actuators", std::move(act), gIntake, kClipCross, cSteel).explode = {0, 0.40f, 0};

    // Fuel rails down the vee, crossover and feed line
    Mesh rail;
    Vec3 railEnd[2];
    for (int b = 0; b < 2; ++b) {
        const float side = b ? -1.0f : 1.0f;
        const RunnerPath& r = run[size_t(b)];
        const Vec3 tipP = r.path.at(r.flange + 0.021f) + Vec3{0, 0.004f, -side * 0.013f}, up = normalize(Vec3{0, 0.90f, -side * 0.42f}), q = tipP + up * 0.055f;
        rail.append(box({d.half - 0.030f, 0.0085f, 0.0085f}, 0.003f).paint(kMachined), translate(0, q.y, q.z));
        railEnd[b] = {-d.half + 0.030f, q.y, q.z};
        for (int e = -1; e < 2; e += 2) rail.append(cylinder(0.0070f, 0.010f, 18, 0.001f).paint(kBrass), alignY({float(e) * (d.half - 0.032f), q.y, q.z}, {float(e), 0, 0}));
    }
    rail.append(sweep(bentTube({railEnd[0] + Vec3{-0.004f, 0, 0}, railEnd[0] + Vec3{-0.030f, 0, 0}, railEnd[1] + Vec3{-0.030f, 0, 0}, railEnd[1] + Vec3{-0.004f, 0, 0}}, 0.012f), [](float) { return 0.0042f; }, 0, 14).paint(kStainless));
    a.part("fuel rails", std::move(rail), gIntake, kClipCross, cSteel).explode = {0, 0.36f, 0};

    // --- Surge tank around the bellmouths ---
    const float yb = mouthY - 0.040f, yt = mouthY + 0.082f, hw = std::fabs(m0.z) + 0.078f;
    for (int u = 0; u < 2; ++u) {
        Mesh t = tankMesh(d, yb, yt, hw, u == 1);
        const v10::Pipe& pl = c.e.net.pipes[size_t(c.e.iPlenum)];
        t.bind(kFieldGas, [&](const Vertex& v) { return float(pl.o) + clampf((0.5f - v.p.x / float(s.plenumLen)) * float(pl.n) - 0.5f, 0.0f, float(pl.n) - 1.01f); });
        // Bore the floor for the ten trumpets by simply letting them pass through: the shell hides the joint
        a.part(u ? "surge tank, upper half" : "surge tank, lower half", std::move(t), gIntake, kClip | kCasing, cResin).explode = {0, u ? 0.72f : 0.55f, 0};
    }
    Mesh tb;
    const float ym = mixf(yb, yt, 0.52f), hl = d.half + 0.004f;
    for (int k = 0; k < 6; ++k) for (int q = -1; q < 2; q += 2) tb.append(capScrew(0.0055f).paint(kSteel), translate(mixf(-hl + 0.03f, hl - 0.03f, float(k) / 5), ym + 0.0066f, float(q) * (hw + 0.0070f)));
    // Rubber gaiters seal the trumpets into the tank floor
    for (int i = 0; i < d.cylinders; ++i) {
        const Path& p = run[size_t(i)].path; float q = run[size_t(i)].plate;
        while (q < run[size_t(i)].mouth && p.at(q).y < yb + 0.002f) q += 0.001f;
        tb.append(lathe({{rm + 0.001f, -0.008f}, {rm + 0.0055f, -0.008f}, {rm + 0.0085f, 0.004f}, {rm + 0.0085f, 0.007f}, {rm + 0.001f, 0.007f}}, 36).paint(kRubber), p.frame(q));
    }
    a.part("tank bolts and seals", std::move(tb), gIntake, kClip | kCasing, cSteel).explode = {0, 0.62f, 0};

    // --- Air cleaners and hoses ---
    Mesh hoses, clamps, snork;
    const float boxK = airCleanerScale(s), boxX = 0.125f * boxK;        // size and half length of the air cleaners
    for (int b = 0; b < 2; ++b) {
        const float side = b ? -1.0f : 1.0f;
        const Vec3 bc{0.540f + boxX, ym + 0.002f - 0.030f, side * (0.157f + 0.088f * boxK)};
        a.part("air cleaner", airboxMesh(bc, side, boxK), gIntake, kClip | kCasing, cResin).explode = {0.26f, 0.42f, side * 0.10f};
        const float rd = float(s.ductDia) * 0.5f + 0.0040f;
        const Vec3 e0{hl + 0.020f, ym + 0.004f, side * (hw - 0.062f)}, e1 = bc + Vec3{-boxX - 0.006f, 0.022f, 0};
        const Path hp = spline({e0, e0 + Vec3{0.034f, 0, 0}, e1 - Vec3{0.034f, 0, 0}, e1}, 0.0135f / 6);     // six rings to a ripple
        // Convoluted rubber hose with a smooth cuff at each end that slides over the spigot
        Mesh h = sweep(hp, [&](float q) { const float m = std::min(q, hp.len - q); return rd + mixf(0.0042f, 0.0014f + 0.0030f * std::sin(q * 2 * kPiF / 0.0135f), smoothf(0.024f, 0.031f, m)); }, 0.0040f, 40).paint(kRubber);
        h.bind(kFieldGas, c.cells(c.e.iDuct[b], 0, hp.len, s.ductLen, 0));
        hoses.append(h);
        clamps.append(hoseClamp(rd + 0.0043f), hp.frame(0.012f)); clamps.append(hoseClamp(rd + 0.0043f), hp.frame(hp.len - 0.012f));
        // Snorkels: the primary mouth is always open, the larger one has a flap that opens at 3,000 rpm
        for (int k = 0; k < 2; ++k) {
            const float r0 = float(k ? s.snorkel2Dia : s.snorkelDia) * 0.5f, L = float(k ? s.snorkel2Len : s.snorkelLen);
            const Vec3 st = bc + Vec3{boxX + 0.021f, k ? -0.024f : -0.026f, (k ? -side : side) * (k ? 0.040f : 0.038f)};
            const Path p = makePath({st, st + Vec3{std::min(L, 0.20f), k ? 0.0f : 0.012f, 0}}, 0.006f);
            Mesh m = sweep(p, [&](float q) { return r0 + 0.0028f + 0.011f * std::pow(clampf(q / p.len, 0, 1), 5.0f); }, 0.0028f, 40).paint(kPlastic);
            m.bind(kFieldGas, c.cells(k ? c.e.iSnork2[b] : c.e.iSnork[b], 0, p.len, L, 0));
            snork.append(m);
        }
    }
    a.part("intake hoses", std::move(hoses), gIntake, kClip, cResin).explode = {0.14f, 0.50f, 0};
    a.part("hose clamps", std::move(clamps), gIntake, kClipCross, cSteel).explode = {0.14f, 0.50f, 0};
    a.part("snorkels", std::move(snork), gIntake, kClip, cResin).explode = {0.36f, 0.42f, 0};
    (void)plates; (void)plateY;

    // --- Oil cooler and breather chamber in the valley, under the throttle bodies ---
    Sdf v(kCastAlu, kMachined);
    v.box(Sdf::Add, translate(-0.055f, 0.176f, 0), {0.110f, 0.020f, 0.036f}, 0.005f);
    for (int k = -5; k <= 5; ++k) v.box(Sdf::Add, translate(-0.055f + float(k) * 0.019f, 0.199f, 0), {0.0028f, 0.0075f, 0.032f}, 0.0015f, 0.002f);
    v.box(Sdf::Add, translate(0.125f, 0.178f, 0), {0.062f, 0.022f, 0.034f}, 0.009f);
    v.cyl(Sdf::Add, {0.125f, 0.19f, 0}, {0.125f, 0.212f, 0}, 0.015f, 0.002f, 0.004f);
    Mesh cool = meshSdf(v, {0.0022f, 0.00012f});
    cool.bind(kFieldLump, [](const Vertex&) { return float(lump::kOilGallery); });
    a.part("valley oil cooler and breather", std::move(cool), gOil, kClip | kCasing, cAlu).explode = {0, 0.16f, 0};
}

}  // namespace geo
