#pragma once
#include "util.h"

// Thermodynamic properties of the cylinder charge, treated as three species that are closed under
// complete reaction: fresh air, fuel vapour (C8H15) and stoichiometric products.
// Internal energies are absolute with respect to 298.15 K, and the fuel carries its heating value,
// so burning is just a change of composition at constant internal energy.
namespace v10 {

constexpr double kAFs = 14.61;        // stoichiometric air/fuel ratio of C8H15
constexpr double kLHV = 43.8e6;       // J/kg
constexpr double kRAir = 287.05;
constexpr double kRFuel = 74.8;
constexpr double kLatent = 350e3;     // J/kg

class Thermo {
public:
    static constexpr double kTmin = 200.0, kTmax = 4000.0, kDT = 10.0;
    static constexpr int kN = 381;
    static const Thermo& get();

    struct Point { double uA, uF, uP, cA, cF, cP, rP; };
    Point at(double T) const {
        T = clampv(T, kTmin, kTmax - 1.0);
        const double x = (T - kTmin) / kDT;
        const int i = int(x);
        const double f = x - i;
        const Row &a = t_[i], &b = t_[i + 1];
        return {lerpv(a.uA, b.uA, f), lerpv(a.uF, b.uF, f), lerpv(a.uP, b.uP, f),
                (b.uA - a.uA) / kDT, (b.uF - a.uF) / kDT, (b.uP - a.uP) / kDT, lerpv(a.rP, b.rP, f)};
    }
    // Specific enthalpy of a stream with mass fractions (1 - yF - yP), yF, yP.
    double h(double T, double yF, double yP) const {
        const Point q = at(T);
        const double yA = 1.0 - yF - yP;
        return yA * (q.uA + kRAir * T) + yF * (q.uF + kRFuel * T) + yP * (q.uP + q.rP * T);
    }
    // Sensible part only (without fuel heating value), for energy balances.
    double hs(double T, double yF, double yP) const { return h(T, yF, yP) - yF * kLHV - yA0(yF, yP); }
    double gammaOf(double T, double yP) const {
        const Point q = at(T);
        const double cv = (1 - yP) * q.cA + yP * q.cP, r = (1 - yP) * kRAir + yP * q.rP;
        return 1.0 + r / cv;
    }

private:
    Thermo();
    static double yA0(double yF, double yP) { return (1 - yF - yP) * kRAir * 298.15 + yF * kRFuel * 298.15 + yP * 286.6 * 298.15; }
    struct Row { double uA, uF, uP, rP; };
    Row t_[kN];
};

// Internal energy (J/kg, formation enthalpies included) and gas constant of stoichiometric products in
// chemical equilibrium at T and the given pressure in atmospheres.
double productsEnergy(double T, double atm, double& R);

// Isentropic nozzle function psi(pi) with mdot = A * p0 / sqrt(R T0) * psi, choked below pi*.
double nozzlePsi(double pr, double gamma);

// Laminar burning velocity of gasoline-air (Metghalchi & Keck form), m/s.
double laminarSpeed(double phi, double Tu, double p, double residual);

}  // namespace v10
