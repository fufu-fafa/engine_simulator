#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace v10 {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;
constexpr double kRpm = 2.0 * kPi / 60.0;  // rpm -> rad/s

template <class T> inline T clampv(T v, T lo, T hi) { return v < lo ? lo : (v > hi ? hi : v); }
template <class T> inline T lerpv(T a, T b, T t) { return a + (b - a) * t; }
inline double sqr(double x) { return x * x; }
inline double smooth01(double x) { x = clampv(x, 0.0, 1.0); return x * x * (3 - 2 * x); }
inline double circArea(double d) { return 0.25 * kPi * d * d; }
inline double areaDia(double a) { return std::sqrt(4.0 * a / kPi); }

// Wraps an angle in radians to [0, period).
inline double wrapPos(double a, double period) { a -= period * std::floor(a / period); return a < period ? a : 0.0; }
// Wraps to [-period/2, period/2).
inline double wrapSym(double a, double period) { a = wrapPos(a + 0.5 * period, period); return a - 0.5 * period; }

// First-order lag used by actuators and sensors.
inline double lag(double x, double target, double dt, double tau) { return x + (target - x) * (1.0 - std::exp(-dt / tau)); }

// Small deterministic RNG: the simulation must be reproducible for tests.
struct Rng {
    uint64_t s = 0x9E3779B97F4A7C15ull;
    uint32_t next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return uint32_t(s >> 32); }
    float uni() { return float(next()) * (1.0f / 4294967296.0f); }          // [0,1)
    float bi() { return uni() * 2.0f - 1.0f; }                              // [-1,1)
    double gauss() {                                                        // Box-Muller
        double a = std::max(1e-12, double(uni())), b = uni();
        return std::sqrt(-2.0 * std::log(a)) * std::cos(2.0 * kPi * b);
    }
};

// Piecewise-linear table lookup with clamped ends.
template <int N> inline double interp(const double (&xs)[N], const double (&ys)[N], double x) {
    if (x <= xs[0]) return ys[0];
    for (int i = 1; i < N; ++i)
        if (x < xs[i]) return ys[i - 1] + (ys[i] - ys[i - 1]) * (x - xs[i - 1]) / (xs[i] - xs[i - 1]);
    return ys[N - 1];
}

}  // namespace v10
