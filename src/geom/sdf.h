#pragma once
#include <memory>
#include "mesh.h"

namespace geo {

// Solid described by a sequence of signed-distance primitives combined with (optionally filleted) union,
// subtraction and intersection. Each primitive carries the finish of the surface it creates, so a bore cut
// into a casting comes out machined while the casting around it stays rough.
class Sdf {
public:
    enum Mode : uint8_t { Add, Sub, And };
    explicit Sdf(Mat cast = kCastAlu, Mat cut = kMachined) : cast_(cast), cut_(cut) {}

    Sdf& box(Mode m, const Xform& x, Vec3 half, float round = 0, float k = 0);
    Sdf& cyl(Mode m, const Xform& x, float r, float half, float round = 0, float k = 0);          // axis local Y, centred
    Sdf& cyl(Mode m, Vec3 a, Vec3 b, float r, float round = 0, float k = 0);                        // flat ends at a and b
    Sdf& capsule(Mode m, Vec3 a, Vec3 b, float ra, float rb, float k = 0);
    Sdf& torus(Mode m, const Xform& x, float R, float r, float k = 0);                              // about local Y
    Sdf& half(Mode m, Vec3 n, float d);                                                              // solid where dot(p, n) < d
    Sdf& prism(Mode m, const Xform& x, std::vector<Vec2> poly, float halfZ, float round = 0, float k = 0);  // polygon in local XY
    Sdf& duct(Mode m, const std::vector<Vec3>& pts, const std::vector<float>& r, float k = 0);     // chained round cones
    Sdf& begin();                             // nested solid ...
    Sdf& end(Mode m, float k = 0);            // ... combined with what came before
    Sdf& finish(Mat m) { ops_.back().mat = m; return *this; }

    float eval(Vec3 p) const;
    Vec3 grad(Vec3 p, float h = 2e-5f) const;
    Mat matAt(Vec3 p) const;

    struct Op {
        enum Type : uint8_t { Box, Cyl, Capsule, Torus, Half, Prism, Begin, End } type;
        Mode mode;
        Mat mat;
        float k = 0, a = 0, b = 0, c = 0, round = 0;
        Vec3 h, p, q;
        Xform inv;
        int poly = -1;
        Box3 bb;
        int match = -1;                       // index of the partner Begin/End
    };
    const std::vector<Op>& ops() const { return ops_; }
    // Operations that can matter within radius r of c.
    Sdf local(Vec3 c, float r) const;
    Box3 bounds() const;

private:
    Mat matFor(Mode m) const { return m == Add ? cast_ : cut_; }
    void push(Op o);
    float prim(const Op& o, Vec3 p) const;
    template <bool M> float run(Vec3 p, Mat* mat) const;
    Mat cast_, cut_;
    std::vector<Op> ops_;
    std::shared_ptr<std::vector<std::vector<Vec2>>> polys_ = std::make_shared<std::vector<std::vector<Vec2>>>();
    std::vector<int> open_;
};

struct MeshOptions {
    float voxel = 0.0025f;
    float error = 0.00012f;       // simplification tolerance, m
    float crease = 28;            // degrees
    float normalWeight = 0.0009f; // metres of simplification error charged per unit of normal change
    bool ao = true;
};

// Dual contouring followed by quadric simplification and feature-aware normals.
Mesh meshSdf(const Sdf& f, const MeshOptions& opt = {});

// Runs f(k) for k in [0, n) on all cores.
void parallelFor(int n, const std::function<void(int)>& f);

}  // namespace geo
