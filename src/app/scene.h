#pragma once
#include "../geom/assembly.h"
#include "../render/renderer.h"
#include "snapshot.h"

namespace app {

using geo::Vec3;
using geo::Xform;

struct ViewOptions {
    int mode = 0;                       // see gfx::Frame::mode
    bool xray = false, section = false;
    int sectionAxis = 0;                // 0 across the engine, 1 along the right (or only) bank, 2 along the left bank, 3 lengthwise
    float sectionPos = 0;               // 0..1 of the engine, measured along the plane normal
    float explode = 0;                  // 0..1
    float shake = 1;                    // exaggeration of the motion on the mounts
    bool show[geo::gGroups];
    bool flames = true;
    ViewOptions() { for (bool& s : show) s = true; }
};

struct Camera { Vec3 at{0, 0.2f, 0}; float yaw = 0.8f, pitch = 0.35f, dist = 2.2f, fov = 0.60f; Vec3 eye() const { return at + Vec3{std::cos(pitch) * std::cos(yaw), std::sin(pitch), std::cos(pitch) * std::sin(yaw)} * dist; } };

struct Preset { const char *name, *brief; Camera cam; ViewOptions view; };     // brief: label for narrow windows
const std::vector<Preset>& presets(v10::Machine m);          // the same eight views of every machine

// Owns the generated machine and turns simulation snapshots into renderer frames.
class Scene {
public:
    void adopt(const v10::EngineSpec& s, geo::Assembly&& a, gfx::Renderer& r);      // uploads a finished assembly; render thread only
    void build(const v10::EngineSpec& s, const v10::Engine& e, gfx::Renderer& r) { adopt(s, geo::buildAssembly(s, e), r); }
    bool ready() const { return !asm_.parts.empty(); }
    void frame(const Snapshot& s, const ViewOptions& v, const Camera& cam, float dt, gfx::Renderer& r, gfx::Frame& f);
    const geo::Assembly& assembly() const { return asm_; }
    const geo::Datums& datums() const { return d_; }
    // Section plane for a set of options, in world space
    void plane(const ViewOptions& v, Vec3& n, float& d) const;

private:
    void fields(const Snapshot& s, gfx::Renderer& r);
    void particles(const Snapshot& s, float dt, gfx::Frame& f);
    geo::Assembly asm_;
    bool internalsVisible(const ViewOptions& v) const { return v.xray || v.section || v.explode > 0.01f || !v.show[geo::gBlock] || !v.show[geo::gHeads] || !v.show[geo::gCovers] || !v.show[geo::gFront] || !v.show[geo::gIntake] || !v.show[geo::gDrive]; }
    v10::EngineSpec spec_;
    geo::Datums d_{v10::EngineSpec{}};
    v10::Layout lay_{v10::EngineSpec{}};
    std::vector<Xform> prev_;
    std::vector<float> field_;
    struct Puff { Vec3 p, v; float age, life, size, seed; int kind; };
    std::vector<Puff> puffs_;
    float emit_ = 0, flame_ = 0;
    v10::Rng rng_;
    double fanAngle_[3]{};
    float shaft_ = 0;
    double out_ = 0, hub_ = 0;             // gearbox output shaft, and a motorcycle's clutch hub, rad
    float slide_[2]{};                     // the BMW's two shift sleeves, 0 on the mild lobes .. 1 on the sharp ones
};

}  // namespace app
