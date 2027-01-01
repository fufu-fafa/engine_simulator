#pragma once
#include "bike.h"
#include "../core/kinematics.h"

// Where things are in and around the Cosworth CA2006, for all its part families. X points forward, Z to the right. Published are
// the bore spacing, 58 mm from the crank's axis to the floor of the sump, gears between crank and camshafts with a compliant one
// among them, and the angles of the valves. The rest is drawn to fit.
namespace geo {

struct Ca2006Lines {
    // Timing gears, for each bank: crank -> the compliant pair, two gears on one hub -> idler -> both camshafts, which so turn at half the
    // crank's speed and against it. In front of them a second, smaller gear on the crank's nose turns the pumps on either side of the sump
    static constexpr int kCrank = 30, kBig = 54, kSmall = 36, kIdler = 54, kCam = 40;
    static constexpr int kNose = 22, kPumpIdler = 44, kPump = 30;
    static_assert(2 * kCrank * kSmall == kBig * kCam);
    float module;                                           // grows with the height of the engine, so that the train always reaches
    Vec3 cam[2][2], pair[2], idler[2], pumpIdler[2], pump[2];       // axes, by bank (0 right) and side (0 intake); the pumps 0 right, 1 left
    float xBig, xSmall, xPump, xCover;                      // middles of the three planes of gears; the cover's outer face
    static constexpr float kFace = 0.0050f;                 // half width of a gear
    static constexpr float kFloor = 0.0580f;                // under the crank's axis
    static constexpr float kBay = 0.0528f;                  // radius that counterweights and rods need
    float xClutch0, xClutch1, xBox;                         // the clutch behind the block, and where the gearbox's shafts begin
    // Gearbox: seven pairs, bevel gears, one more pair of straight-cut ones on the axle
    static constexpr int kGearIn[7] = {12, 15, 17, 19, 21, 23, 25}, kGearOut[7] = {35, 34, 32, 30, 29, 28, 27};
    static constexpr int kBevel = 13, kCrown = 27, kDrop = 13, kAxle = 41;
    Vec3 upper{0, 0.0830f, 0};                              // axis of the output shaft, above the input shaft's
    explicit Ca2006Lines(const Datums& d) {
        const auto r = [&](int teeth) { return 0.5f * module * float(teeth); };
        for (int b = 0; b < 2; ++b) for (int e = 0; e < 2; ++e) { cam[b][e] = d.bankMirror(b).point(d.valve(e ? 2 : 0).cam); cam[b][e].x = 0; }
        module = 0.0020f * std::sqrt(cam[0][0].y * cam[0][0].y + cam[0][0].z * cam[0][0].z) / 0.25765f;
        // Two circles about P and Q meet twice: the point further along far
        const auto meet = [](Vec2 P, float rp, Vec2 Q, float rq, Vec2 far) {
            const Vec2 e = Q - P; const float l = length(e), a = (l * l + rp * rp - rq * rq) / (2 * l), h = std::sqrt(std::max(0.0f, rp * rp - a * a));
            const Vec2 m = P + e * (a / l), n{-e.y * h / l, e.x * h / l};
            return dot(m + n, far) > dot(m - n, far) ? m + n : m - n;
        };
        for (int b = 0; b < 2; ++b) {
            const float s = b ? -1.0f : 1.0f;
            const Vec2 i = meet(yz(cam[b][0]), r(kIdler + kCam), yz(cam[b][1]), r(kIdler + kCam), {-1, -s}), p = meet({}, r(kCrank + kBig), i, r(kSmall + kIdler), {0, s});
            idler[b] = {0, i.x, i.y}; pair[b] = {0, p.x, p.y};
            pumpIdler[b] = {0, -0.0100f, s * std::sqrt(sqr(r(kNose + kPumpIdler)) - 1e-4f)};
            pump[b] = {0, -0.0220f, pumpIdler[b].z + s * std::sqrt(sqr(r(kPumpIdler + kPump)) - 1.44e-4f)};
        }
        xBig = d.frontX + 0.0100f; xSmall = d.frontX + 0.0220f; xPump = d.frontX + 0.0340f; xCover = d.frontX + 0.0470f;
        xClutch0 = d.rearX - 0.0140f; xClutch1 = xClutch0 - 0.0500f; xBox = xClutch1 - 0.0480f;
    }
    static float sqr(float x) { return x * x; }
    static Vec3 at(float x, Vec3 p) { return {x, p.y, p.z}; }
};

}  // namespace geo
