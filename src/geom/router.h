#pragma once
#include <functional>
#include <vector>
#include "math3.h"

namespace geo {

// Automatic pipe routing. Every tube is a chain of points with a fixed developed length, clamped in position
// and direction at both ends. Position-based relaxation lets it bend smoothly while it is pushed away from
// other tubes and from arbitrary solids, so any requested length is met exactly by construction.
struct RoutedTube {
    Vec3 p0, d0, p1, d1;           // ends and directions of travel
    float length = 1, radius = 0.02f;
    std::vector<Vec3> guide;       // optional rough course
    std::vector<Vec3> p;           // result
};

struct RouterOptions {
    int points = 34, iterations = 2600;
    float gap = 0.004f;                                          // clearance between tubes, m
    float straight = 0.030f;                                     // straight lead at both ends, m
    bool stiffEnds = false;                                      // the clamps hold as firmly as a long straight tube would: no crease where a short lead ends
    std::function<Vec3(Vec3, float)> push;                       // correction that moves a point of given radius out of solids
};

void route(std::vector<RoutedTube>& tubes, const RouterOptions& opt);
void bendAlong(RoutedTube& q, float leadIn, const Vec3 (&via)[3], float leadOut, int points);      // for tight places, where relaxation would leave a crease
float developedLength(const std::vector<Vec3>& p);
float minimumBend(const std::vector<Vec3>& p);                   // tightest centreline radius
float bendMargin(const RoutedTube& t);                           // tightest bend over the tube's radius: at 1 or less its inside folds
float selfGap(const RoutedTube& t);                              // smallest surface-to-surface distance between stretches of one tube
float minimumGap(const std::vector<RoutedTube>& tubes);          // smallest surface-to-surface distance, ignoring the ends

}  // namespace geo
