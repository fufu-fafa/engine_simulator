#include "scene.h"

namespace app {

using namespace geo;

static Camera cam(Vec3 at, float yaw, float pitch, float dist) { Camera c; c.at = at; c.yaw = yaw; c.pitch = pitch; c.dist = dist; return c; }

static const std::vector<Preset>& miataPresets() {      // the front of this car is +X, its right side +Z
    static const std::vector<Preset> list = [] {
        std::vector<Preset> p;
        const ViewOptions v;
        p.push_back({"Whole powertrain", "Powertrain", cam({-0.95f, -0.10f, 0.0f}, -1.05f, 0.36f, 4.3f), v});
        p.push_back({"Engine", "Engine", cam({0.09f, 0.06f, -0.09f}, -0.90f, 0.36f, 2.2f), v});
        ViewOptions x = v; x.xray = true;
        p.push_back({"X-ray", "X-ray", cam({0, 0.15f, 0}, 0.75f, 0.22f, 1.55f), x});
        ViewOptions c = v; c.section = true; c.sectionAxis = 0; c.sectionPos = 0.4185f;
        p.push_back({"Cross-section", "Section", cam({0, 0.17f, 0.0f}, 0.12f, 0.08f, 1.35f), c});
        ViewOptions l = v; l.section = true; l.sectionAxis = 1; l.sectionPos = 0.5f;
        p.push_back({"Along the crank", "Crank", cam({0, 0.15f, 0}, 1.46f, 0.04f, 1.30f), l});
        p.push_back({"Exhaust", "Exhaust", cam({-1.35f, -0.10f, 0.10f}, 1.75f, 0.20f, 4.4f), v});
        p.push_back({"Radiator and intake", "Nose", cam({0.35f, 0.04f, -0.10f}, -0.45f, 0.32f, 2.2f), v});
        ViewOptions e = v; e.explode = 1;
        p.push_back({"Exploded", "Exploded", cam({-0.55f, 0.10f, 0.0f}, 0.95f, 0.26f, 4.6f), e});
        return p;
    }();
    return list;
}

static const std::vector<Preset>& v4rPresets() {        // the front of the bike is +Z, its left side +X
    static const std::vector<Preset> list = [] {
        std::vector<Preset> p;
        const ViewOptions v;
        p.push_back({"Whole powertrain", "Powertrain", cam({0, 0.0f, -0.03f}, 2.62f, 0.24f, 2.45f), v});
        p.push_back({"Engine", "Engine", cam({-0.02f, 0.10f, 0.01f}, 2.50f, 0.26f, 1.55f), v});
        ViewOptions x = v; x.xray = true;
        p.push_back({"X-ray", "X-ray", cam({0, 0.13f, 0.01f}, 2.62f, 0.16f, 1.15f), x});
        ViewOptions c = v; c.section = true; c.sectionAxis = 0; c.sectionPos = 0.377f;
        p.push_back({"Cross-section", "Section", cam({0, 0.13f, 0}, 0.10f, 0.06f, 1.20f), c});
        ViewOptions l = v; l.section = true; l.sectionAxis = 1; l.sectionPos = 0.5f;
        p.push_back({"Along the front bank", "Bank", cam({0, 0.12f, 0.08f}, 1.40f, -0.30f, 1.05f), l});
        p.push_back({"Exhaust", "Exhaust", cam({0, 0.0f, -0.20f}, 2.55f, 0.05f, 2.25f), v});
        p.push_back({"Dry clutch and chain", "Clutch", cam({-0.06f, 0.0f, -0.19f}, 3.55f, 0.20f, 1.25f), v});
        ViewOptions e = v; e.explode = 1;
        p.push_back({"Exploded", "Exploded", cam({0.0f, 0.26f, 0.0f}, 2.55f, 0.20f, 2.75f), e});
        return p;
    }();
    return list;
}

static const std::vector<Preset>& s1000rrPresets() {    // the front of the bike is -Z, its right side +X
    static const std::vector<Preset> list = [] {
        std::vector<Preset> p;
        const ViewOptions v;
        p.push_back({"Whole powertrain", "Powertrain", cam({0.01f, 0.0f, 0.09f}, -0.62f, 0.24f, 2.60f), v});
        p.push_back({"Engine", "Engine", cam({0.02f, 0.10f, 0.0f}, -0.66f, 0.26f, 1.60f), v});
        ViewOptions x = v; x.xray = true; x.show[gCooling] = x.show[gOil] = false;      // seen from ahead, where the radiators would be in the way
        p.push_back({"X-ray", "X-ray", cam({0.01f, 0.13f, -0.03f}, -0.92f, 0.30f, 1.25f), x});
        ViewOptions c = v; c.section = true; c.sectionAxis = 0; c.sectionPos = 0.420f;
        p.push_back({"Cross-section", "Section", cam({0, 0.12f, -0.02f}, 0.10f, 0.06f, 1.20f), c});
        ViewOptions l = v; l.section = true; l.sectionAxis = 1; l.sectionPos = 0.5f;
        p.push_back({"Along the crank", "Crank", cam({0, 0.12f, -0.05f}, -1.40f, -0.30f, 1.10f), l});
        p.push_back({"Exhaust", "Exhaust", cam({0.03f, -0.10f, 0.13f}, -0.55f, 0.03f, 2.05f), v});
        x.show[gIntake] = x.show[gCovers] = false;
        p.push_back({"ShiftCam", "ShiftCam", cam({0.02f, 0.225f, -0.075f}, 1.25f, 0.62f, 0.66f), x});
        ViewOptions e = v; e.explode = 1;
        p.push_back({"Exploded", "Exploded", cam({0.02f, 0.34f, 0.02f}, -0.60f, 0.20f, 3.20f), e});
        return p;
    }();
    return list;
}

static const std::vector<Preset>& ca2006Presets() {     // the front of the car is +X, its right side +Z
    static const std::vector<Preset> list = [] {
        std::vector<Preset> p;
        const ViewOptions v;
        p.push_back({"Whole powertrain", "Powertrain", cam({-0.02f, 0.02f, 0.0f}, 2.42f, 0.34f, 2.75f), v});
        ViewOptions b = v; b.show[gCooling] = false;                  // the radiators stand right in the way, in front of either side
        p.push_back({"Engine", "Engine", cam({-0.02f, 0.15f, 0.0f}, 0.82f, 0.26f, 1.90f), b});
        ViewOptions x = b; x.xray = true; x.show[gOil] = false;
        p.push_back({"X-ray", "X-ray", cam({0.0f, 0.13f, 0.0f}, 0.75f, 0.24f, 1.30f), x});
        ViewOptions c = v; c.section = true; c.sectionAxis = 0; c.sectionPos = 0.4142f;
        p.push_back({"Cross-section", "Section", cam({0, 0.14f, 0.0f}, 0.14f, 0.10f, 1.25f), c});
        ViewOptions l = v; l.section = true; l.sectionAxis = 1; l.sectionPos = 0.5f;
        p.push_back({"Along the bank", "Bank", cam({0, 0.12f, 0.08f}, 1.42f, -0.16f, 1.15f), l});
        p.push_back({"Exhaust", "Exhaust", cam({-0.16f, 0.12f, 0.12f}, 1.95f, 0.20f, 1.45f), v});
        p.push_back({"Timing gears", "Gears", cam({0.20f, 0.10f, 0.0f}, 0.22f, 0.10f, 0.95f), x});
        ViewOptions e = b; e.explode = 1;
        p.push_back({"Exploded", "Exploded", cam({0.00f, 0.42f, 0.0f}, 0.92f, 0.18f, 3.2f), e});
        return p;
    }();
    return list;
}

const std::vector<Preset>& presets(v10::Machine m) {
    if (m == v10::Machine::Ca2006) return ca2006Presets();
    if (m == v10::Machine::S1000rr) return s1000rrPresets();
    if (m == v10::Machine::Miata) return miataPresets();
    if (m == v10::Machine::V4r) return v4rPresets();
    static const std::vector<Preset> list = [] {
        std::vector<Preset> p;
        ViewOptions v;
        p.push_back({"Whole powertrain", "Powertrain", cam({-1.00f, 0.02f, 0}, 0.95f, 0.30f, 3.7f), v});
        p.push_back({"Engine", "Engine", cam({0.10f, 0.17f, 0}, 0.80f, 0.26f, 2.25f), v});
        ViewOptions x = v; x.xray = true;
        p.push_back({"X-ray", "X-ray", cam({0, 0.19f, 0}, 0.75f, 0.22f, 1.55f), x});
        ViewOptions c = v; c.section = true; c.sectionAxis = 0; c.sectionPos = 0.361f;
        p.push_back({"Cross-section", "Section", cam({0, 0.21f, 0.0f}, 0.16f, 0.10f, 1.35f), c});
        ViewOptions l = v; l.section = true; l.sectionAxis = 1; l.sectionPos = 0.5f;
        p.push_back({"Along the bank", "Bank", cam({0, 0.175f, 0.10f}, 1.42f, -0.10f, 1.25f), l});
        ViewOptions h = v;
        p.push_back({"Exhaust", "Exhaust", cam({-1.30f, -0.03f, 0.05f}, 1.28f, 0.06f, 3.9f), h});
        p.push_back({"Radiators and tailpipes", "Rear", cam({-2.75f, 0.0f, 0}, 2.75f, 0.28f, 2.0f), v});
        ViewOptions e = v; e.explode = 1;
        p.push_back({"Exploded", "Exploded", cam({0.12f, 0.40f, 0}, 0.80f, 0.22f, 3.5f), e});
        return p;
    }();
    return list;
}

static std::vector<gfx::CapStyle> capStyles() {
    std::vector<gfx::CapStyle> c(cCount);
    c[cAlu] = {{0.50f, 0.030f, 0.022f}, 1, 0, 0.38f, 0.42f, 1};
    c[cHead] = {{0.52f, 0.10f, 0.020f}, -1, 0, 0.38f, 0.42f, 1};
    c[cCover] = {{0.055f, 0.065f, 0.085f}, 1, 0, 0.42f, 0.30f, 0};
    c[cSteel] = {{0.42f, 0.43f, 0.45f}, -1, 0.6f, 0.34f, 0.40f, 0};
    c[cResin] = {{0.030f, 0.125f, 0.200f}, 1, 0, 0.42f, 0.35f, 0};
    c[cThin] = {{0.62f, 0.42f, 0.12f}, 1, 0.4f, 0.35f, 0.0f, 0};
    return c;
}

void Scene::adopt(const v10::EngineSpec& s, geo::Assembly&& a, gfx::Renderer& r) {
    spec_ = s;
    d_ = Datums(s);
    lay_ = v10::Layout(s);
    asm_ = std::move(a);
    r.clearMeshes();
    for (Mesh& m : asm_.meshes) { r.upload(m); m = Mesh(); }      // the GPU has its own copy
    r.setCaps(capStyles());
    prev_.clear();
    puffs_.clear();
}

void Scene::plane(const ViewOptions& v, Vec3& n, float& d) const {
    const float t = v.sectionPos * 2 - 1;
    if (v.sectionAxis == 0) { n = {1, 0, 0}; d = -t * (d_.half + 0.09f); }
    else if (v.sectionAxis == 3) { n = {0, 0, 1}; d = -t * 0.45f; }
    else { const Xform b = d_.bankMirror(v.sectionAxis - 1); n = b.Z; d = -t * 0.16f; }
}

void Scene::fields(const Snapshot& s, gfx::Renderer& r) {
    field_.assign(size_t(gfx::kFieldW) * gfx::kFieldRows * 4, 300.0f);
    auto row = [&](int k) { return &field_[size_t(k) * gfx::kFieldW * 4]; };
    std::copy(&s.gas[0][0], &s.gas[0][0] + s.cells * 4, row(1));
    std::copy(&s.extra[0][0], &s.extra[0][0] + s.cells * 4, row(3));
    float* l = row(2);
    auto put = [&](int k, double T) { for (int j = 0; j < 4; ++j) l[k * 4 + j] = float(T); };
    const v10::ThermalSystem& t = s.thermal;
    for (int b = 0; b < d_.banks; ++b)
        for (int j = 0; j < 8; ++j) {
            const int k = std::min(j, d_.throws - 1), i = d_.banks * k + b;
            put(lump::kHead + b * 8 + j, 0.62 * t.head[i] + 0.38 * t.headC[b][k]);
            put(lump::kBlock + b * 8 + j, 0.45 * t.liner[i] + 0.55 * t.blockC[b][k]);
        }
    for (int i = 0; i < d_.cylinders; ++i)
        for (int q = 0; q < 2; ++q) { put(lump::kPiston + 2 * i + q, t.piston[i]); put(lump::kExValve + 2 * i + q, t.exValve[i]); put(lump::kLiner + 2 * i + q, t.liner[i]); }
    for (int k = 0; k < 32; ++k) { put(lump::kHot + k, t.hotLine[std::min(k, v10::ThermalSystem::kLine - 1)]); put(lump::kCold + k, t.coldLine[std::min(k, v10::ThermalSystem::kLine - 1)]); }
    for (int q = 0; q < 2; ++q) {
        put(lump::kOilTank + q, t.oilTank); put(lump::kOilGallery + q, t.oilGallery); put(lump::kOilReturn + q, t.oilReturn);
        put(lump::kPumpIn + q, t.pumpIn); put(lump::kMix + q, t.mixT); put(lump::kAmbient + q, 298.0);
        put(lump::kRadOut + q, t.rad[0].Tout); put(lump::kRadOut + 2 + q, t.rad[1].Tout);
    }
    r.setField(field_.data());
    for (int k = 0; k < 2; ++k) r.setRadiator(k, &t.rad[k].Tc[0][0], v10::RadiatorCore::kNX, v10::RadiatorCore::kNY);
    float oil[v10::RadiatorCore::kNY][v10::RadiatorCore::kNX];
    for (int j = 0; j < v10::RadiatorCore::kNY; ++j) for (int i = 0; i < v10::RadiatorCore::kNX; ++i) oil[j][i] = float(mixf(float(t.oilReturn), float(t.oilTank), (float(i) + 0.5f) / v10::RadiatorCore::kNX));
    r.setRadiator(2, &oil[0][0], v10::RadiatorCore::kNX, v10::RadiatorCore::kNY);
}

void Scene::particles(const Snapshot& s, float dt, gfx::Frame& f) {
    // Water vapour condenses where the exhaust leaves cold metal and mixes with cool air; heavy at a cold start,
    // gone once the silencer is hot.
    const float cold = clampf((345.0f - float(s.tipTemp)) / 45.0f, 0, 1), flow = clampf(float(s.metrics.airflow) / 0.05f, 0, 2);
    const float steam = float(s.thermal.boil) * (s.thermal.coolantLost > 0 && s.thermal.coolantLost < 5.9 ? 1.0f : 0.0f);
    emit_ += dt * (70.0f * cold * flow * (s.rpm > 300 ? 1.0f : 0.0f) + 90.0f * steam);
    while (emit_ > 1 && puffs_.size() < 700) {
        emit_ -= 1;
        Puff p{};
        p.seed = rng_.uni();
        if (rng_.uni() * (cold * flow * 70 + 90 * steam) < 90 * steam) {
            p.kind = 1; p.p = v3(lay_.vent); p.v = {0.1f * rng_.bi(), 1.4f + 0.5f * rng_.uni(), 0.3f * rng_.bi()}; p.life = 1.4f; p.size = 0.03f;
        } else {
            p.kind = 0; p.p = v3(lay_.outlet(int(rng_.next() % uint32_t(s.spec.outlets())), s.spec.exhaustFit)); const float v = 0.6f + 2.4f * flow; p.v = {0.10f * rng_.bi(), 0.05f * rng_.bi(), 0.10f * rng_.bi()}; p.v += v3(lay_.out) * v; p.life = 1.8f + rng_.uni(); p.size = 0.030f;
        }
        puffs_.push_back(p);
    }
    emit_ = std::min(emit_, 3.0f);
    for (auto& p : puffs_) {
        p.age += dt;
        p.v = p.v * std::exp(-1.6f * dt) + Vec3{0, 0.35f * dt, 0};
        p.p += p.v * dt;
    }
    puffs_.erase(std::remove_if(puffs_.begin(), puffs_.end(), [](const Puff& p) { return p.age > p.life; }), puffs_.end());
    for (const auto& p : puffs_) {
        const float t = p.age / p.life, a = (p.kind ? 0.30f : 0.10f) * (1 - t) * smoothf(0, 0.12f, t);
        f.particles.push_back({{p.p.x, p.p.y, p.p.z, p.size + 0.12f * p.age}, {0.42f, 0.44f, 0.47f, a}});
    }
    // Flames: only when the simulation has fuel burning at the outlets. Hot rich gas burns blue, raw fuel yellow.
    flame_ += (float(s.tipFlame) * 1e-3f / 3 - flame_) * (1 - std::exp(-dt / 0.035f));
    if (flame_ > 4) {
        const float L = 0.022f * std::pow(flame_, 0.45f), k = clampf(flame_ / 60.0f, 0.15f, 1.0f), raw = clampf((float(s.tipFuel) - 0.013f) / 0.012f, 0, 1);
        for (int q = 0; q < s.spec.outlets(); ++q) {
            const float flick = 0.75f + 0.5f * rng_.uni();
            for (int j = 0; j < 10; ++j) {
                const float t = (float(j) + rng_.uni()) / 10, wob = 0.010f * t;
                const Vec3 blue{0.10f, 0.24f, 0.95f}, hot{2.7f, 1.05f, 0.20f}, c = (blue * (1 - 0.7f * t) + hot * (t * (0.12f + 0.88f * raw))) * (k * (1.0f - 0.8f * t));
                const Vec3 at = v3(lay_.outlet(q, s.spec.exhaustFit)) + v3(lay_.out) * (L * flick * t - 0.012f) + Vec3{wob * rng_.bi(), wob * rng_.bi() + 0.02f * t * t * L / 0.15f, wob * rng_.bi()};
                f.particles.push_back({{at.x, at.y, at.z, 0.034f * (1.0f + 0.5f * t - 1.1f * t * t)}, {c.x, c.y, c.z, -0.55f}});
            }
        }
    }
}

void Scene::frame(const Snapshot& s, const ViewOptions& v, const Camera& cam, float dt, gfx::Renderer& r, gfx::Frame& f) {
    fields(s, r);
    f.eye = cam.eye(); f.at = cam.at; f.fov = cam.fov; f.mode = v.mode; f.xray = v.xray; f.section = v.section;
    plane(v, f.clipN, f.clipD);
    f.inst.clear(); f.draws.clear(); f.flames.clear(); f.particles.clear();
    if (v.mode == 0) particles(s, dt, f);

    const float th = float(std::fmod(s.theta, 4 * v10::kPi));
    const float ex = v.explode * v.explode * (3 - 2 * v.explode);
    for (int k = 0; k < 2; ++k) fanAngle_[k] = std::fmod(fanAngle_[k] + dt * s.thermal.rad[k].fan * 272.0, 2 * v10::kPi);
    shaft_ = float(std::fmod(double(shaft_) + dt * s.car.wheel, 2 * v10::kPi));
    {   // Gearbox output shaft, and the clutch hub: in gear it goes with the wheel, in neutral with the engine
        const double w = s.car.wheel * spec_.finalDrive;
        out_ += dt * w;
        hub_ += dt * (s.car.gear > 0 ? w * spec_.gears[s.car.gear - 1] : s.omega / spec_.primaryGear);
    }

    for (int k = 0; k < 2 && d_.slide > 0; ++k) {      // ShiftCam: a sleeve can only move while neither of its cylinders has an intake valve open
        const bool sharp = s.cyl[2 * k].inHigh && s.cyl[2 * k + 1].inHigh;
        slide_[k] = clampf(slide_[k] + (sharp ? dt : -dt) / 0.003f, 0, 1);
    }

    Xform eng;                               // powertrain moving on its mounts
    {
        const float q = v.shake;
        eng = translate(Vec3{float(s.mount.pos[0]), float(s.mount.pos[1]), float(s.mount.pos[2])} * q) * rotX(clampf(float(s.mount.rot[0]) * q, -0.2f, 0.2f)) * rotY(clampf(float(s.mount.rot[1]) * q, -0.2f, 0.2f)) * rotZ(clampf(float(s.mount.rot[2]) * q, -0.2f, 0.2f));
    }
    auto pose = [&](const Part& p, int n, float* prm) -> Xform {
        prm[0] = prm[1] = prm[2] = prm[3] = 0;
        switch (p.anim) {
            case Anim::Static: return p.rest;
            case Anim::Engine: return p.rest;
            case Anim::Crank: return rotX(-th);
            case Anim::Rod: {
                const int t = n / d_.banks;
                const float phi = float(std::fmod(s.th[2 + t], 2 * v10::kPi) + v10::pinAngle0(spec_, t));
                const Vec3 P{d_.cylX(n), d_.R * std::cos(phi), -d_.R * std::sin(phi)}, W = d_.cyl(n).point({0, d_.R + d_.L - float(s.cyl[n].x), 0}), y = normalize(W - P);
                return {{1, 0, 0}, y, cross(Vec3{1, 0, 0}, y), P};
            }
            case Anim::Piston: return d_.cyl(n) * translate(0, d_.R + d_.L - float(s.cyl[n].x), 0);
            case Anim::Valve: case Anim::Spring: case Anim::Finger: {
                const int i = n / 2;
                const Datums::Valve w = d_.valve(p.sub * 2 + (n & 1));
                const float lift = float(p.sub ? s.cyl[i].exLift : s.cyl[i].inLift);
                if (p.anim == Anim::Valve) return d_.cyl(i) * alignY(w.seat - w.axis * lift, w.axis);
                if (p.anim == Anim::Spring) { prm[0] = clampf((d_.springLen - lift) / (d_.springLen - 0.0002f), 0.3f, 1.05f); return d_.cyl(i) * alignY(w.seat + w.axis * d_.springAt, w.axis); }
                const Vec3 z = -w.out, x = cross(w.axis, z);
                return d_.cyl(i) * Xform{x, w.axis, z, w.pivot} * rotX(std::asin(clampf(lift / d_.finger, -0.5f, 0.5f)));
            }
            case Anim::HighRocker: {           // follows the tall lobe all the time, coupled to its neighbours or not
                double lift, slope;
                v10::CamProfile(p.sub ? spec_.exhaust : spec_.intake).eval(v10::wrapSym(s.cyl[n].phi - 2 * v10::kPi + (p.sub ? s.exPhase : -s.inPhase) * v10::kDeg, 4 * v10::kPi), lift, slope);
                const Datums::Valve w = d_.valve(p.sub * 2);
                const Vec3 z = -w.out;
                return d_.cyl(n) * Xform{cross(w.axis, z), w.axis, z, {0, w.pivot.y, w.pivot.z}} * rotX(std::asin(clampf(float(lift) / d_.finger, -0.5f, 0.5f)));
            }
            case Anim::Closer: {               // pulls the valve shut; its fork goes wherever the collar on the stem does
                const int i = n / 2;
                const Datums::Valve w = d_.valve(p.sub * 2 + (n & 1));
                return d_.cyl(i) * Xform{cross(w.axis, w.out), w.axis, w.out, d_.closerPivot(w)} * rotX(d_.closerAngle(float(p.sub ? s.cyl[i].exLift : s.cyl[i].inLift)));
            }
            case Anim::Cam: {
                const double c = p.sub ? spec_.camCentre(true) - s.exPhase : s.inPhase - spec_.camCentre(false);
                return p.rest * rotX((-0.5f * th + float(0.5 * c * v10::kDeg)) * p.ratio);      // -1: geared to its neighbour, turning the other way
            }
            case Anim::Sleeve: return p.rest * translate(-d_.slide * slide_[p.idx & 1], 0, 0) * rotX(-0.5f * th);
            case Anim::Plate: return p.rest * rotX(-float((7.0 + 81.0 * s.throttle) * v10::kDeg));
            case Anim::Horn: return p.rest * translate(0, float(spec_.hornRise * s.ecu.intakeFlap), 0);
            case Anim::ClutchHub: return p.rest * rotX(float(std::fmod(hub_ * p.ratio, 2 * v10::kPi)));
            case Anim::Output: return p.rest * rotX(float(std::fmod(out_ * p.ratio, 2 * v10::kPi)));
            case Anim::Propeller: return p.rest * rotY(float(std::fmod(out_ * p.ratio, 2 * v10::kPi)));
            case Anim::Fan: return p.rest * rotY(float(fanAngle_[p.idx]));
            case Anim::Accessory: return p.rest * rotX(-float(std::fmod(s.theta * p.ratio, 2 * v10::kPi)));
            case Anim::Shaft: return p.rest * rotX(-float(std::fmod(s.theta, 2 * v10::kPi)));
            case Anim::HalfShaft: return p.rest * rotY(shaft_ * (p.idx ? 1.0f : -1.0f));
            case Anim::Flap: return p.rest * rotY(float(s.ecu.exhaustFlap) * 1.5f);
            case Anim::Belt: prm[1] = float(std::fmod(s.theta * 0.066 / (2 * v10::kPi) * 2 * v10::kPi, 1.0)); return p.rest;
            case Anim::Chain: {
                const ChainLoop& c = asm_.chains[size_t(p.idx)];
                // A motorcycle's drive chain follows its rear wheel, which on the Ducati turns the other way round
                const float wheel = float(std::fmod(out_ * std::fabs(c.sprocket) / (2 * v10::kPi), double(c.links))) * c.pitch;
                const float travel = c.teeth > 0 ? float(std::fmod(s.theta * c.teeth / (2 * v10::kPi), double(c.links))) * c.pitch : c.sprocket < 0 ? c.path.len - wheel : wheel;
                const Xform q = c.path.frame(std::fmod((float(2 * n + p.sub) + 0.5f) * c.pitch + travel, c.path.len));
                const Vec3 z{1, 0, 0};
                return {q.Y, cross(z, q.Y), z, q.T};
            }
        }
        return p.rest;
    };

    size_t base = 0;
    const bool inside = internalsVisible(v);
    for (const Part& p : asm_.parts) {
        const bool visible = fits(p.fit, s.spec.exhaustFit, s.spec.match != nullptr) && v.show[p.group] && (inside || !p.hidden);      // skip what closed castings hide anyway
        gfx::Draw d;
        d.mesh = p.mesh; d.base = int(base); d.count = p.count; d.flags = p.flags | (visible ? 0u : uint32_t(gfx::kNoScene)); d.cap = p.cap;
        if (v.section && v.sectionAxis < 3 && p.group != gFloor && p.anim != Anim::Piston && p.anim != Anim::Rod && !(v.sectionAxis > 0 && p.anim == Anim::Crank)) {
            const bool own = p.anim == Anim::Valve || p.anim == Anim::Spring || p.anim == Anim::Finger || p.anim == Anim::HighRocker || p.anim == Anim::Closer;     // stay whole, handled per cylinder below
            if (!own) { d.flags |= gfx::kClip; if (d.cap < 0 && !(p.flags & gfx::kNoShadow)) d.cap = cSteel; }
        }
        const Box3& mb = r.bounds(p.mesh);
        for (int n = 0; n < p.count; ++n, ++base) {
            float prm[4];
            Xform x = pose(p, n, prm);
            if (p.anim == Anim::Static && p.idx > 0) prm[2] = float(p.idx - 1);     // radiator layer
            if (p.group <= gIntake || p.onEngine) x = eng * x;
            Vec3 off = p.explode;
            if (p.anim == Anim::Piston) off = d_.cyl(n).Y * 0.075f;
            else if (p.anim == Anim::Rod) off = Vec3{0, -0.045f, 0};
            else if (p.anim == Anim::HighRocker) off = d_.cyl(n).Y * 0.225f;
            else if (p.anim == Anim::Valve || p.anim == Anim::Spring || p.anim == Anim::Finger || p.anim == Anim::Closer) off = d_.cyl(n / 2).Y * (p.anim == Anim::Valve ? 0.17f : p.anim == Anim::Spring ? 0.195f : 0.225f);
            x.T += off * ex;
            if (v.section && v.sectionAxis < 3) {         // a cylinder's moving parts stay whole or vanish with their slice
                const bool pairs = p.anim == Anim::Valve || p.anim == Anim::Spring || p.anim == Anim::Finger || p.anim == Anim::Closer, gear = pairs || p.anim == Anim::HighRocker;
                const int i = pairs ? n / 2 : gear || p.anim == Anim::Piston || p.anim == Anim::Rod ? n : -1;
                const bool gone = v.sectionAxis == 0 ? i >= 0 && d_.cylX(i) - f.clipD > 0.030f : gear && p.sub == 1 && i % d_.banks == v.sectionAxis - 1;
                if (gone) { const Vec3 at = x.T; x = scale({0, 0, 0}); x.T = at; }
            }
            if (prev_.size() <= base) prev_.resize(base + 64, x);
            gfx::Instance in;
            in.set(x, prev_[base], prm[0], prm[1], prm[2], prm[3]);
            prev_[base] = x;
            f.inst.push_back(in);
            for (int k = 0; k < 8; ++k) d.world.add(x.point({k & 1 ? mb.hi.x : mb.lo.x, k & 2 ? mb.hi.y : mb.lo.y, k & 4 ? mb.hi.z : mb.lo.z}));
        }
        f.draws.push_back(d);
    }

    // Combustion: visible flame volumes and the light they throw on their surroundings
    for (int i = d_.cylinders; i < v10::kMaxCyl; ++i) { f.fire[i][3] = 0; f.bore[i][0] = 1e3f; }      // the shaders know ten; the rest are out of sight
    for (int i = 0; i < d_.cylinders; ++i) {
        const auto& c = s.cyl[i];
        const Xform q = eng * d_.cyl(i);
        const float crown = d_.deck - float(c.x);
        const Vec3 foot = q.point({0, 0, 0});
        f.bore[i][0] = foot.x; f.bore[i][1] = foot.y; f.bore[i][2] = foot.z; f.bore[i][3] = float(c.tHead);
        const float heat = clampf(float(c.heat) / 7.0e6f, 0, 1.2f), glow = heat + 0.22f * smoothf(1300, 2300, float(c.T));
        if ((v.xray || v.section) && v.flames && v.mode == 0 && glow > 0.02f && ex < 0.05f) {
            f.flames.push_back({q * translate(0, crown, 0), 0.5f * d_.B, float(c.x) + (d_.rockers ? 0.0135f : 0.0085f), float(c.burning ? c.flameR : d_.B), float(std::max(c.T, c.Tb)), glow, float(c.burned), float(i) * 1.7f + float(int(s.theta / (4 * v10::kPi))) * 0.37f});
            const Vec3 p = q.point({0, d_.deck - 0.35f * float(c.x), 0});
            f.fire[i][0] = p.x; f.fire[i][1] = p.y; f.fire[i][2] = p.z; f.fire[i][3] = 0.0045f * glow;
        } else f.fire[i][3] = 0;
    }
    for (int k = 0; k < 2; ++k) { const int b = k % d_.banks; const Vec3 u = d_.bank(b).Y; f.boreDir[k][0] = u.x; f.boreDir[k][1] = u.y; f.boreDir[k][2] = u.z; f.boreDir[k][3] = float(s.thermal.headC[b][std::min(2, d_.throws - 1)]); }
    f.tips = s.spec.outlets();
    for (int k = 0; k < f.tips; ++k) f.tip[k] = v3(lay_.outlet(k, s.spec.exhaustFit)) + v3(lay_.out) * 0.16f + Vec3{0, 0.02f, 0};
    f.haze = v.mode == 0 ? clampf((float(s.tipTemp) - 400) / 500, 0, 1) * clampf(float(s.metrics.airflow) / 0.15f, 0.05f, 1) : 0;
    switch (v.mode) {
        case 1: f.range[0] = 295; f.range[1] = v.section || v.xray ? 560.0f : 1100.0f; break;
        case 2: f.range[0] = 101325; f.range[1] = 60000; break;
        case 3: f.range[0] = 290; f.range[1] = 1500; break;
        case 4: f.range[0] = 0; f.range[1] = 330; break;
        default: break;
    }
}

}  // namespace app
