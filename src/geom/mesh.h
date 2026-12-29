#pragma once
#include <cstdint>
#include <functional>
#include <string>
#include <vector>
#include "math3.h"

namespace geo {

// Surface finishes understood by the shaders.
enum Mat : uint8_t {
    kCastAlu, kMachined, kSteel, kDarkSteel, kTitanium, kStainless, kMagnesium, kResin, kRubber, kPlastic,
    kBrass, kPiston, kCatBrick, kRadCore, kBraid, kChain, kSpring, kRedPaint, kGold, kCopper, kFloor, kCarbon, kGasket, kBelt, kBluePaint, kMatCount
};

// Rows of the live-data texture that a vertex can be bound to.
enum FieldRow : uint8_t { kFieldNone = 0, kFieldGas = 1, kFieldLump = 2 };

struct Vertex {
    Vec3 p;
    Vec3 n;
    float u = 0, v = 0;      // u: distance along sweeps in metres or lathe profile, v: turns around
    float field = 0;         // position in the live-data row (gas cell or lumped-temperature channel)
    uint8_t mat = 0, row = 0, pad0 = 255, pad1 = 0;   // finish, data row, baked occlusion
};
static_assert(sizeof(Vertex) == 40);

struct Mesh {
    std::vector<Vertex> v;
    std::vector<uint32_t> i;
    Box3 bounds() const { Box3 b; for (const auto& q : v) b.add(q.p); return b; }
    size_t tris() const { return i.size() / 3; }
    void append(const Mesh& m);
    void append(const Mesh& m, const Xform& x);
    Mesh& paint(Mat m) { for (auto& q : v) q.mat = m; return *this; }
    Mesh& bind(FieldRow r, const std::function<float(const Vertex&)>& f) { for (auto& q : v) { q.row = r; q.field = f(q); } return *this; }
    Mesh transformed(const Xform& x) const { Mesh m; m.append(*this, x); return m; }
    void flip() { for (size_t k = 0; k + 2 < i.size(); k += 3) std::swap(i[k + 1], i[k + 2]); for (auto& q : v) q.n = -q.n; }
};

// --- Parametric solids. All are closed surfaces, so they can be cut open with a capped section. ---

// Revolves a closed (r, y) profile, listed counter-clockwise, about the Y axis. Edges sharper than `crease`
// degrees keep a hard shading break.
Mesh lathe(const std::vector<Vec2>& profile, int segs = 48, float crease = 32);
Mesh cylinder(float r, float h, int segs = 32, float bevel = 0.0006f);                 // along +Y from 0 to h
Mesh tube(float ro, float ri, float h, int segs = 40, float bevel = 0.0004f);
Mesh ring(float R, float r, int segs = 48, int sides = 14);                              // torus about Y
Mesh box(Vec3 half, float bevel = 0.0008f);
Mesh sphere(float r, int segs = 24);
// Extrudes a simple polygon (counter-clockwise in XY) by h along Z with bevelled rims; holes allowed.
Mesh extrude(const std::vector<Vec2>& poly, float h, float bevel = 0.0f, const std::vector<std::vector<Vec2>>& holes = {}, float crease = 28);
// Bolt with a flanged hex head standing on the XZ plane, axis +Y. d is the thread diameter.
Mesh hexBolt(float d, bool flange = true);
Mesh capScrew(float d);
Mesh nut(float d);

// --- Curves and sweeps ---
struct Path {
    std::vector<Vec3> p;                        // evenly spaced points
    std::vector<Xform> frames;                  // rotation-minimising frames; local +Y is the tangent
    float len = 0;
    Vec3 at(float s) const;                     // s in metres
    Xform frame(float s) const;
};
Path makePath(const std::vector<Vec3>& pts, float step = 0.006f);     // points are used as given (polyline)
Path spline(const std::vector<Vec3>& ctrl, float step = 0.006f);      // centripetal Catmull-Rom through ctrl
// Rounds the corners of a polyline with circular-looking bends of the given radius, like a bent tube.
Path bentTube(const std::vector<Vec3>& corners, float radius, float step = 0.006f);

// Hollow tube along a path. radius(s) is the outer radius at arc length s, wall thickness t (0 = solid rod).
Mesh sweep(const Path& path, const std::function<float(float)>& radius, float t, int sides = 24, float s0 = 0, float s1 = -1);
Mesh hoseClamp(float r, float width = 0.009f);
Mesh helix(float R, float r, float h, float turns, int sides = 10, int perTurn = 28);   // closed-end coil spring along +Y

// Welds nothing, reorders for the GPU caches.
void optimize(Mesh& m);

// Gives the corners of wide flat faces the direction of the face. Where such a face ends in a rounded edge its corners
// lean a few degrees, and over a long triangle that shows as a streak of light.
void flatten(Mesh& m, float minArea = 6e-5f, float maxAngle = 14);

}  // namespace geo
