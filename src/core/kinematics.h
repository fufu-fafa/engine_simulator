#pragma once
#include "spec.h"

namespace v10 {

// Exact slider-crank motion. x is piston travel from TDC; derivatives are with respect to crank angle.
struct SliderCrank {
    double R = 0, L = 0, Ap = 0, Vc = 0;
    SliderCrank() = default;
    explicit SliderCrank(const EngineSpec& s) : R(s.crankR()), L(s.rodLength), Ap(s.pistonArea()), Vc(s.clearVol()) {}
    void eval(double b, double& x, double& dx, double& ddx) const {
        const double s = std::sin(b), c = std::cos(b), q2 = L * L - R * R * s * s, q = std::sqrt(q2);
        x = R + L - R * c - q;
        dx = R * s + R * R * s * c / q;
        ddx = R * c + R * R * (c * c - s * s) / q + R * R * R * R * s * s * c * c / (q2 * q);
    }
    struct Motion { double x, dx, ddx, sinB, cosB, sinPsi, cosPsi; };   // psi: rod angle
    Motion at(double b) const {
        Motion m;
        m.sinB = std::sin(b); m.cosB = std::cos(b);
        m.sinPsi = R / L * m.sinB;
        m.cosPsi = std::sqrt(1.0 - m.sinPsi * m.sinPsi);
        const double iq = 1.0 / (L * m.cosPsi), sc = m.sinB * m.cosB, R2 = R * R;
        m.x = R + L - R * m.cosB - L * m.cosPsi;
        m.dx = R * m.sinB + R2 * sc * iq;
        m.ddx = R * m.cosB + R2 * (m.cosB * m.cosB - m.sinB * m.sinB) * iq + R2 * R2 * sc * sc * iq * iq * iq;
        return m;
    }
    double volume(double x) const { return Vc + Ap * x; }
};

// Polydyne (2-10-18-26-34) cam: lift, velocity, acceleration and jerk all vanish at the seats.
struct CamProfile {
    double half = 1.0, lift = 0.0;   // half duration in crank radians, peak lift in metres
    CamProfile() = default;
    explicit CamProfile(const ValveSpec& v) : half(0.5 * v.duration * kDeg), lift(v.lift) {}
    explicit CamProfile(const Lobe& l) : half(0.5 * l.duration * kDeg), lift(l.lift) {}
    static constexpr double C2 = -1.61865234375, C10 = 1.294921875, C18 = -1.0791015625, C26 = 0.498046875, C34 = -0.09521484375;
    // phi: crank angle from the lobe centre
    void eval(double phi, double& y, double& dy) const {
        const double x = phi / half;
        if (x <= -1.0 || x >= 1.0) { y = dy = 0.0; return; }
        const double x2 = x * x, x4 = x2 * x2, x8 = x4 * x4, x16 = x8 * x8;
        const double x10 = x8 * x2, x18 = x16 * x2, x26 = x16 * x8 * x2, x34 = x16 * x16 * x2;
        y = lift * std::max(0.0, 1.0 + C2 * x2 + C10 * x10 + C18 * x18 + C26 * x26 + C34 * x34);
        dy = std::fabs(x) < 1e-9 ? 0.0 : lift / (half * x) * (2 * C2 * x2 + 10 * C10 * x10 + 18 * C18 * x18 + 26 * C26 * x26 + 34 * C34 * x34);
    }
    double accel(double phi) const {
        const double x = phi / half;
        if (x <= -1.0 || x >= 1.0) return 0.0;
        const double x2 = x * x, x8 = x2 * x2 * x2 * x2, x16 = x8 * x8;
        return lift / (half * half) * (2 * C2 + 90 * C10 * x8 + 306 * C18 * x16 + 650 * C26 * x16 * x8 + 1122 * C34 * x16 * x16);
    }
};

// What works a valve, apart from its lobe and spring
struct ValveTrain {
    double closer = 0, gap = 0;               // stiffness of a desmodromic closing rocker, N/m, 0 = there is none; its clearance, m
    double gas = 0;                           // see EngineSpec::gasSpring
    double stiff = 9.0e6, damp = 260.0;       // how lobe, follower and stem give way: N/m, N s/m
    // Near 20,000 rpm a step takes so much of the lobe that the valve has to follow its true shape within the step as well:
    const CamProfile* lobe = nullptr;         // the lobe,
    double at = 0, turns = 0;                 // where it stands at the end of the step, crank radians from its centre, and how fast it moves on, rad/s
};

// Poppet valve with its spring, seat and a unilateral contact to the cam follower. Nothing forces the
// valve to track the cam: past a high enough speed the spring loses the argument and the valve floats.
// Not so in a desmodromic engine, where a second rocker takes hold of the valve from below and pulls it shut. And where gas
// takes the place of the spring, it only happens later: gas weighs nothing, and it pushes the harder the more it is squeezed.
struct PoppetValve {
    double y = 0, v = 0;             // lift and lift rate of one valve
    double contact = 0;              // follower force, N; negative while a desmodromic closing rocker pulls
    double seatHit = 0;              // closing velocity at the last seat impact (consumed by the acoustics)
    bool floating = false;
    void step(const ValveSpec& s, double yc, double vc, double gasForce, double dt, const ValveTrain& g = {}) {
        constexpr double kS = 2.2e7, cS = 420.0;
        const double kC = g.stiff, cC = g.damp, closer = g.closer, gap0 = g.gap, gas = g.gas;
        if (yc <= 0.0 && y <= 0.0 && v <= 0.0 && gasForce < s.preload) { y = 0; v = 0; contact = 0; floating = false; return; }
        const int n = (dt > 2.5e-5 ? 3 : 2) * (g.lobe ? 2 : 1);  // substeps keep the contact spring well resolved
        const double h = dt / n;
        // Too quick to exchange any heat, the gas follows its isentrope; within a step the tangent to it will do
        const double y1 = std::max(0.0, y), left = gas - std::min(y1, 0.8 * gas), squeezed = gas > 0 ? s.preload * std::pow(gas / left, 1.4) : 0.0;
        const double rate = gas > 0 ? 1.4 * squeezed / left : s.springRate, more = gas > 0 ? squeezed - s.preload - rate * y1 : 0.0;
        // Half a drift, the kick, the other half: exact to the second order. The simpler way below misjudges the energy in the contact by an amount
        // that goes with the length of the step, and as that length changes with what the gas is doing, it would throw a valve off its cam at 20,000 rpm
        for (int k = 0; g.lobe && k < n; ++k) {
            double yk, vk;
            g.lobe->eval(g.at - g.turns * h * (n - k - 0.5), yk, vk);
            vk *= g.turns;
            const double from = y;
            y += 0.5 * h * v;
            const double seat = y < 0 ? std::max(0.0, -kS * y - cS * v) : 0.0, rest = seat + gasForce - s.preload - more - rate * std::max(0.0, y);
            double a = rest / s.mass;
            contact = 0;
            if (yk > y) {
                const double held = (kC * (yk - y) + cC * (vk - v) + rest) / (s.mass + 0.5 * h * cC), push = kC * (yk - y) + cC * (vk - v - 0.5 * h * held);
                if (push > 0) { a = held; contact = push; }
            }
            v += h * a;
            y += 0.5 * h * v;
            if (from > 0 && y <= 0) seatHit = std::max(seatHit, -v);
        }
        if (g.lobe) contact = yc > y ? std::max(0.0, kC * (yc - y) + cC * (vc - v)) : 0.0;        // as it is at the end of the step, like everything else
        for (int k = 1; !g.lobe && k <= n; ++k) {
            // yc is where the cam stands at the end of the step: it has to move within the step too, or the contact
            // spring is struck by a staircase and throws the valve off
            const double gap = yc - vc * h * (n - k) - y;
            contact = gap > 0 ? std::max(0.0, kC * gap + cC * (vc - v)) : 0.0;
            if (closer > 0) if (const double lag = y - (yc - vc * h * (n - k)) - gap0; lag > 0) contact -= std::max(0.0, closer * lag + cC * (v - vc));
            double seat = 0;
            if (y < 0) seat = std::max(0.0, -kS * y - cS * v);
            const double a = (contact + seat + gasForce - s.preload - more - rate * std::max(0.0, y)) / s.mass;
            v += h * a;
            const double y0 = y;
            y += h * v;
            if (y0 > 0 && y <= 0) seatHit = std::max(seatHit, -v);
        }
        floating = yc > 0 && y - yc > (closer > 0 ? gap0 + 0.6e-3 : 0.15e-3);
    }
    // Effective flow area of the pair of valves.
    static double flowArea(const ValveSpec& s, double y) {
        if (y <= 2e-6) return 0.0;
        const double ref = 2.0 * (circArea(s.dia) - circArea(s.stem));
        const double ld = y / s.dia;
        return ref * s.flowMax * std::tanh(s.flowSlope * ld / s.flowMax);
    }
};

}  // namespace v10
