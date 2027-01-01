#pragma once
#include "gas.h"
#include "kinematics.h"

namespace v10 {

// Knobs of the combustion model. These are model constants, not per-speed fudge factors: one set
// has to reproduce the whole torque curve.
struct CombustionModel {
    double turb = 0.75;           // turbulence intensity / mean piston speed at spark
    double scale = 0.21;          // integral length scale / chamber height
    double develop = 1.2;        // rate at which a young flame starts to feel the full turbulence spectrum
    double crevice = 0.018;       // charge that never burns
    double woschni = 1.52;        // heat-transfer multiplier
    double cyclic = 0.055;        // standard deviation of cycle-to-cycle turbulence
};

struct Cylinder {
    int id = 0, bank = 0, thr = 0;
    double tdc = 0;               // crank angle of firing TDC, rad
    double phi = 0;               // local crank angle, 0..4pi, 0 = firing TDC

    // Charge
    double ma = 0, mf = 0, mp = 0;   // air, fuel vapour, products (kg)
    double U = 0, T = 300, p = 101325, V = 0, gamma = 1.38;
    double x = 0, dxdt = 0;          // piston travel from TDC and speed

    // Valves
    PoppetValve inV, exV;
    double inCam = 0, exCam = 0, inSlope = 0, exSlope = 0;   // cam lift and dlift/dtheta
    bool inHigh = true, exHigh = true;                       // VTEC: the big lobes work the valves
    SliderCrank::Motion mo{};                                // crank-slider state at phi
    double heatCap = 1, mR = 1;                              // m cv and m R of the charge

    // Combustion
    bool burning = false, sparked = false, misfire = false, injected = false;
    double mb = 0, me = 0, m0 = 0, Tu = 300, pPrev = 1e5, ru0 = 1, t0 = 0, resid = 0, phiEq = 1;
    double burnFuel = 0;             // fuel that will burn in this event
    double flameR = 0, Tb = 300, L0 = 0.003, kTurb = 1;
    double knockI = 0, knockAmp = 0, knockT = 0;
    bool knocked = false;
    double heatRate = 0;             // J/s released by combustion
    double qWall = 0;                // W to all walls

    // Reference state for the Woschni correlation
    double pIvc = 1e5, TIvc = 330, VIvc = 5e-4;

    // Metal temperatures, K
    double TwHead = 300, TwPiston = 300, TwLiner = 300, TwExV = 300;
    double qHead = 0, qPiston = 0, qLiner = 0, qExV = 0;  // accumulated J since the thermal solver last ran

    // Per-cycle bookkeeping
    double wGross = 0, wPump = 0, fuelIn = 0, fuelAsked = 0, airTrap = 0, exhM = 0, exhH = 0, pMax = 0, phiPmax = 0;
    double ca10 = 0, ca50 = 0, ca90 = 0;
    struct Cycle { double imep = 0, pmep = 0, air = 0, lambda = 1, pMax = 0, phiPmax = 0, ca10 = 0, ca50 = 0, ca90 = 0, egt = 300, resid = 0, fuel = 0; bool knock = false, misfire = false; } last;

    double mass() const { return ma + mf + mp; }
    double yP() const { return mp / mass(); }
    double yF() const { return mf / mass(); }

    void init(double p0, double T0, double V0);
    void solveT(const Thermo& th);
    void spark(const SliderCrank& sc, const CombustionModel& cm, double now, Rng& rng);
    void burn(const SliderCrank& sc, const CombustionModel& cm, double Sp, double now, double dt, double ron);
    double wallHeat(const SliderCrank& sc, const CombustionModel& cm, double Sp, double dt);
    double pressure() const { return p + knockAmp * std::sin(knockT); }
};

// Hemispherical flame spreading from the plug in a disc chamber of radius Rb and height h.
double flameVolume(double r, double Rb, double h);
double flameArea(double r, double Rb, double h);

}  // namespace v10
