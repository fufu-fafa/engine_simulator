#pragma once
#include "spec.h"

namespace v10 {

// Cross-flow radiator core resolved on a grid: coolant runs along x in kNY tube rows, air passes through.
struct RadiatorCore {
    static constexpr int kNX = 24, kNY = 14;
    float Tc[kNY][kNX];      // coolant temperature, K
    float Ta[kNY][kNX];      // air leaving the core, K
    double Tout = 293, heat = 0, faceVel = 0, airOut = 293;
    double fan = 0;          // rotor speed, 0..1
    double fanAngle = 0;     // rad
    void reset(double T);
    void step(const EngineSpec& s, double dt, double Q, double Tin, double Tamb, double pAmb, double ram, double rhoC);
};

struct ThermalInputs {
    double rpm = 0, Tamb = 298.15, pAmb = 101325, airSpeed = 0;   // airSpeed: road or test-cell wind, m/s
    double qHead[kMaxCyl]{}, qPiston[kMaxCyl]{}, qLiner[kMaxCyl]{}, qExV[kMaxCyl]{}, qPort[kMaxCyl]{};   // W
    double frictionPiston = 0, frictionOil = 0;                   // W, piston group; bearings, valvetrain and pumps
    double oilFlow = 0;                                           // m^3/s
    double fanCmd[2]{};
};

// Lumped metal temperatures, the pressurised coolant circuit and the oil circuit. The oil tank of a wet-sump engine is
// its oil pan.
class ThermalSystem {
public:
    explicit ThermalSystem(const EngineSpec& s) : s_(s), girth_(s.bore / specOf(s.machine).bore) { reset(293.15, 293.15, 293.15); }
    void reset(double Tcool, double Toil, double Tamb);
    void step(const ThermalInputs& in, double dt);

    // Metal, K
    double head[kMaxCyl], piston[kMaxCyl], liner[kMaxCyl], exValve[kMaxCyl];
    // Coolant, K. Bank 0/1, front to rear.
    double blockC[kMaxBanks][kMaxThrows], headC[kMaxBanks][kMaxThrows];
    static constexpr int kLine = 24;
    double hotLine[kLine], coldLine[kLine];     // engine -> radiators and back
    double mixT = 293, pumpIn = 293;
    double thermostat = 0, wax = 293;           // opening 0..1, wax temperature
    double flow = 0, radFlow = 0;               // m^3/s
    double pressure = 101325, tsat = 380;       // absolute system pressure, local boiling point
    double boil = 0, coolantLost = 0;           // 0..1 boiling severity, kg vented past the cap
    RadiatorCore rad[2];
    // Oil, K
    double oilTank = 293, oilGallery = 293, oilReturn = 293;
    double qCoolant = 0, qOil = 0, qRad = 0, qOilAir = 0, qHx = 0;  // W, for the energy balance

    double rhoC() const { return 1040.0 * 3600.0; }                 // 50/50 glycol-water, J/(m^3 K)
    // 5W-50, Vogel equation through 100 C (14.9 mPa s), 40 C (85) and the 5W cold-cranking region at -30 C (6,000).
    static double oilViscosity(double T) {
        return 6.237e-5 * std::exp(1361.9 / (clampv(T, 235.0, 460.0) - 273.15 + 148.7));
    }
    double viscosity(double T) const { return s_.oilGrade * oilViscosity(T); }      // of the oil this engine runs on

private:
    void sub(const ThermalInputs& in, double dt);
    EngineSpec s_;
    double girth_;                              // the bore against the one this machine was sold with: a narrower cylinder has less wall to cool
};

}  // namespace v10
