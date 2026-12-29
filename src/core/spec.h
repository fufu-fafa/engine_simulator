#pragma once
#include "util.h"

// Every dimension the simulator and the geometry generator share.
//
// Provenance tags:
//   [P] published by the manufacturer (2009 press kit / spec sheet)
//   [D] derived from published values
//   [E] engineering estimate: not published, typical for an engine of this class
//   [F] fitted: not published, found by tools/fit.cpp so that the simulated full-load curve
//       matches the published one (cam durations, lift and flow coefficients belong here too)
namespace v10 {

constexpr int kCyl = 10;
constexpr int kBanks = 2;
constexpr int kThrows = 5;
constexpr int kTips = 3;

struct ValveSpec {
    double dia;        // head diameter, m (two valves per cylinder)
    double lift;       // peak lift, m
    double duration;   // seat-to-seat, crank degrees
    double mass;       // effective moving mass per valve, kg (valve, retainer, 1/3 spring, rocker)
    double springRate; // N/m
    double preload;    // N
    double flowMax;    // flow coefficient at high lift, referred to valve head area
    double flowSlope;  // initial slope of flow coefficient against L/D
    double stem;       // stem diameter, m
};

struct EngineSpec {
    // --- Base engine -------------------------------------------------------------------
    double bore = 0.0880;            // [P]
    double stroke = 0.0790;          // [P]
    double bankAngle = 72.0;         // [P] degrees
    double compression = 12.0;       // [P]
    double redline = 9000.0;         // [P] rpm
    double fuelCut = 9500.0;         // [P] rpm
    double idleRpm = 950.0;          // [E]
    double rodLength = 0.1400;       // [E]
    double borePitch = 0.0970;       // [E]
    double rodWidth = 0.0205;        // [E] big-end width = bank-to-bank stagger on a shared pin
    double pinDia = 0.0500;          // [E] crank pin
    double mainDia = 0.0580;         // [E] main journal
    double wristDia = 0.0210;        // [E]
    double compHeight = 0.0285;      // [E] pin centre to piston crown

    // --- Moving masses (titanium rods, forged pistons are [P]; the masses are [E]) ----------
    double pistonMass = 0.300;       // piston + rings
    double wristMass = 0.080;
    double rodMass = 0.370;
    double rodSmallFrac = 0.30;      // share of rod mass that reciprocates
    double inertiaCrank = 0.046;     // kg m^2, bare crank with counterweights
    double inertiaFly = 0.158;       // [F] flywheel, clutch and torque-tube shaft: gives the published 0.6 s to 9,000 rpm
    double inertiaDamper = 0.0060;
    double inertiaFront = 0.0060;    // cams, chain drive and pumps, referred to the crank

    // --- Valvetrain (DOHC, 4 titanium valves, solid DLC rockers are [P]) --------------------
    ValveSpec intake{0.0360, 0.01059, 295.6, 0.052, 21.5e3, 175.0, 0.553, 2.95, 0.0055};
    ValveSpec exhaust{0.0305, 0.0112, 266.6, 0.047, 21.5e3, 175.0, 0.70, 2.95, 0.0055};
    double intakeAngle = 12.5;       // [E] valve inclination from bore axis, degrees
    double exhaustAngle = 13.5;      // [E]
    double inPhaseMin = 88.0, inPhaseMax = 132.0;    // [E] intake lobe centre, deg ATDC (VVT-i range)
    double exPhaseMin = 92.0, exPhaseMax = 128.0;    // [E] exhaust lobe centre, deg BTDC

    // --- Intake (ten individual throttle bodies, split surge tank, two air cleaners are [P]) -
    double portLen = 0.125;          // [E] valve to throttle plate
    double trumpetLen = 0.1893;       // [F] throttle plate to bellmouth
    double portDia = 0.0435;         // [E] equivalent port diameter at the valves
    double throttleDia = 0.0492;     // [F]
    double trumpetDia = 0.0530;      // [E] at the bellmouth
    double plenumVol = 0.0132;       // [E] m^3
    double plenumLen = 0.500;
    double ductLen = 0.30, ductDia = 0.078;
    double airboxVol = 0.0120;       // each
    double snorkelLen = 0.30, snorkelDia = 0.062;     // primary inlet, always open
    double snorkel2Len = 0.14, snorkel2Dia = 0.074;   // secondary inlet
    double secondaryPortRpm = 3000.0;                 // [P] opens above this speed
    double porousWall = 6000.0;      // [E] flow resistance of the primary inlet's porous duct ([P] that it is porous), Pa s/m
    double tankGive = 1.5e-4;        // [F] how far the surge tank's panels yield to sound, m^3/s per Pa: what they radiate, the air loses

    // --- Exhaust (equal-length manifolds, sub muffler, two-stage muffler, 3 outlets are [P]) --
    double primaryLen = 0.763;       // [F] valve to collector
    double primaryDia = 0.0470;      // [F]
    double collectorLen = 0.160;
    double pipeDia = 0.0660;         // [E]
    double pipeLen = 2.48;           // [E] collector inlet to main muffler
    double catStart = 0.36, catLen = 0.120, catDia = 0.118;
    double subStart = 1.00, subLen = 0.32, subVol = 0.0060;   // shared sub muffler
    double subPacking = 1000.0, subHoles = 0.12;              // [F] flow resistance of its packing, Pa s/m; open share of the pipe walls
    // Main silencer, lying across the car. Valve shut: gas leaves the pipes through the holes in their last stretch, then
    // passes the inlet, inner and resonance chambers in turn. Valve open: straight into the resonance chamber ([P]).
    double mufflerVol = 0.0305, mufflerWidth = 0.70;      // [E]
    double mufflerIn = 0.50, mufflerMid = 0.30;           // [E] shares of the inlet and inner chambers
    double throughLen = 0.23, throughHoles = 0.13;        // [F] stretch of pipe inside the inlet chamber, open share of its wall
    double transferLen = 0.20, transferDia = 0.045;       // [E] two tubes between each pair of chambers
    double tipLen = 0.31, tipDia = 0.0650;                // [F] each of the three tailpipes
    double exhaustValveRpm = 3000.0; // [P] muffler bypass opens above this speed
    // Straight-piped: catalysts and both silencers cut out, each bank's pipe running on, open, to an outlet of its own
    bool straightPipe = false;
    double openTailLen = 0.388;      // [E] from where the main silencer ended to the mouth of such a pipe

    // --- Cooling and oil (twin rear radiators with electric fans, dry sump are [P]) ---------
    double radWidth = 0.50, radHeight = 0.36, radDepth = 0.048;   // [E] each core
    double coolantVol = 0.0175;      // [E] m^3
    double thermostatOpen = 355.15;  // [E] 82 C
    double thermostatFull = 368.15;  // [E] 95 C
    double capPressure = 108e3;      // [E] Pa gauge
    double oilVol = 0.0120;          // [E] m^3

    // --- Vehicle -------------------------------------------------------------------------
    double mass = 1480.0 + 80.0;     // [P] kerb + driver
    double cd = 0.31;                // [P] rear wing retracted
    double cdWing = 0.395;           // [F] wing raised above 80 km/h: gives the published 325 km/h
    double frontal = 2.03;           // [E] m^2
    double tyreRadius = 0.340;       // [D] from published speed in first gear at 9,000 rpm
    double primaryGear = 1.259;      // [P]
    double finalDrive = 3.417;       // [P]
    double gears[6] = {3.231, 2.188, 1.609, 1.233, 0.970, 0.795};   // [P]
    double rearWeight = 0.52;        // [P]

    double tolerance = 1.0;          // [E] how much the ten cylinders differ from one another; 0 makes them identical
    double fuelRON = 100.0;

    // --- Derived --------------------------------------------------------------------------
    double crankR() const { return 0.5 * stroke; }
    double pistonArea() const { return circArea(bore); }
    double sweptVol() const { return pistonArea() * stroke; }
    double clearVol() const { return sweptVol() / (compression - 1.0); }
    double displacement() const { return sweptVol() * kCyl; }
    double recipMass() const { return pistonMass + wristMass + rodSmallFrac * rodMass; }
    double rotMass() const { return (1.0 - rodSmallFrac) * rodMass; }
    double deckHeight() const { return crankR() + rodLength + compHeight; }
    int outlets() const { return straightPipe ? kBanks : kTips; }
};

// Published reference points used for validation only; the model never reads them.
struct PublishedData {
    static constexpr double powerKW = 412.0, powerRpm = 8700.0;
    static constexpr double torqueNm = 480.0, torqueRpm = 6800.0;
    static constexpr double torque90Lo = 3700.0, torque90Hi = 9000.0;
    static constexpr double idleToRedline = 0.6;   // seconds
    static constexpr double zeroTo100 = 3.7;       // seconds
    static constexpr double topSpeed = 325.0;      // km/h
    static constexpr double firstGearMax = 83.0;   // km/h at the red line
};

// Cylinder numbering: odd cylinders on the right bank (+Z), even on the left, front to rear.
// Firing order 1-2-3-4-7-8-9-10-5-6: each bank fires 1-2-4-5-3 like an inline five, and the two
// cylinders on one crank pin fire exactly one bank angle (72 deg) apart, which is the only way a
// common-pin 72-degree V10 can be even firing.
constexpr int kFiringOrder[kCyl] = {1, 2, 3, 4, 7, 8, 9, 10, 5, 6};

struct CylLayout {
    int bank;        // 0 = right (+Z, odd numbers), 1 = left (-Z, even numbers)
    int thr;         // crank throw, 0 = front
    int fireIndex;   // position in the firing order
};

inline CylLayout cylLayout(int i) {
    CylLayout c{i % 2, i / 2, 0};
    for (int k = 0; k < kCyl; ++k)
        if (kFiringOrder[k] == i + 1) c.fireIndex = k;
    return c;
}

// Crank angle (rad, 0..4pi) at which cylinder i reaches firing TDC. The interval between the two
// cylinders on a pin follows the bank angle, so changing it makes the engine odd-firing, as it
// would in metal.
inline double fireAngle(const EngineSpec& s, int i) {
    const CylLayout c = cylLayout(i);
    return (c.fireIndex / 2) * 144.0 * kDeg + (c.bank ? s.bankAngle * kDeg : 0.0);
}

// Crank pin angle of throw t, measured from vertical in the direction of rotation, at theta = 0.
inline double pinAngle0(const EngineSpec& s, int t) {
    return -0.5 * s.bankAngle * kDeg - fireAngle(s, 2 * t);
}

}  // namespace v10
