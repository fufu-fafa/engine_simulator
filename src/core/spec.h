#pragma once
#include "util.h"

// Every dimension the simulator and the geometry generator share.
//
// Provenance tags:
//   [P] published: by the manufacturer (2009 press kit / spec sheet), or for the Civic by whoever is named beside it
//   [D] derived from published values
//   [E] engineering estimate: not published, typical for an engine of this class
//   [F] fitted: not published, found by tools/fit.cpp so that the simulated full-load curve
//       matches the published one (cam durations, lift and flow coefficients belong here too)
namespace v10 {

// Room for the largest engine here. How many of everything an engine really has is in its spec.
constexpr int kMaxCyl = 10;
constexpr int kMaxBanks = 2;
constexpr int kMaxThrows = 5;
constexpr int kMaxTips = 3;

enum class Machine : uint8_t { Lfa, Civic };      // decides how the pipes are laid out and what the car around them looks like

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

struct Lobe { double lift = 0, duration = 0; };      // m at the valve; seat-to-seat, crank degrees

// What the engine management has been taught about one engine: measured on this very simulation with the tools in tools/
struct EcuMap {
    // Trapped air / full cylinder, by speed and by what the ECU goes by. With a throttle at every port that is their opening,
    // which the air follows at once. Behind a single one the plenum takes its time to fill, and it is the pressure there, over ambient
    bool byPressure;
    double airRpm[9], airLoad[10], air[9][10];
    double sparkRpm[9], spark[9];                   // full-load advance, degrees before TDC
    double camRpm[9], inCam[9], exCam[9];           // full-load lobe centres, crank degrees
    double richRpm;                                 // above this speed extra fuel cools the exhaust
    double idleAir, idleLearn;                      // how far the plates have to open to idle, and how fast that may be learned, against the LFA's ten
};
extern const EcuMap kLfaMap, kCivicMap;             // in ecu.cpp

struct EngineSpec {
    Machine machine = Machine::Lfa;
    const char* name = "Lexus LFA V10";
    const EcuMap* map = &kLfaMap;

    // --- Base engine -------------------------------------------------------------------
    int cylinders = 10, banks = 2, throws = 5;      // [P] a crank throw carries one cylinder of every bank
    // Cylinder numbering: odd cylinders on the right bank (+Z), even on the left, front to rear.
    // Firing order 1-2-3-4-7-8-9-10-5-6: each bank fires 1-2-4-5-3 like an inline five, and the two
    // cylinders on one crank pin fire exactly one bank angle (72 deg) apart, which is the only way a
    // common-pin 72-degree V10 can be even firing.
    int firingOrder[kMaxCyl] = {1, 2, 3, 4, 7, 8, 9, 10, 5, 6};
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
    double crankStiff = 1.15e6, noseStiff = 0.8e6, flyStiff = 1.6e6;     // [E] N m/rad from throw to throw, to the front hub, to the flywheel

    // --- Friction and pumps ---------------------------------------------------------------
    double bearingDrag = 1.12;       // [E] Petroff friction of six main and ten rod bearings, N m per Pa s and rad/s
    double bearingFixed = 0.9, bearingRise = 0.8, windage = 6.0;         // [E] N m: always, and at 9,000 rpm in proportion to speed and to its square
    double waterDrag = 1.3, waterDragRise = 2.3;                         // [E] N m at 9,000 rpm, likewise: water and scavenge pumps
    double followerMu = 0.0085;      // [E] friction where the cam works the valve: a DLC-coated finger
    double electrics = 620.0, fanPower = 340.0;                          // [E] W; each fan
    double starterTorque = 190.0;    // [E] N m at the crank, stalled
    double oilPump = 9.0e-6;         // [E] m^3 per crank turn
    double oilLeak = 1.15e-11, oilJets = 4.8e-7;                         // [E] what the bearings and the piston jets let through
    double oilGrade = 1.0;           // viscosity against a 5W-50
    double crankVacuum = 14e3;       // [E] Pa at 9,000 rpm, held by the scavenge pumps

    // --- Valvetrain (DOHC, 4 titanium valves, solid DLC rockers are [P]) --------------------
    ValveSpec intake{0.0360, 0.01059, 295.6, 0.052, 21.5e3, 175.0, 0.553, 2.95, 0.0055};
    ValveSpec exhaust{0.0305, 0.0112, 266.6, 0.047, 21.5e3, 175.0, 0.70, 2.95, 0.0055};
    double intakeAngle = 12.5;       // [E] valve inclination from bore axis, degrees
    double exhaustAngle = 13.5;      // [E]
    double inPhaseMin = 88.0, inPhaseMax = 132.0;    // [E] intake lobe centre, deg ATDC (VVT-i range)
    double exPhaseMin = 92.0, exPhaseMax = 128.0;    // [E] exhaust lobe centre, deg BTDC
    // VTEC: below this speed a pair of milder lobes works the valves, above it oil pressure locks in the lobes given
    // with the valves. 0 = one set of lobes for all speeds
    double vtecRpm = 0;
    Lobe intakeLow, exhaustLow;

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
    double tankVoice = 1.0;          // how loud those panels sing, against the LFA's
    // A single throttle ahead of the plenum instead (Civic only): open-element filter, intake pipe, throttle, plenum
    double filterVol = 0.0018, filterDrag = 1500.0;   // [E] m^3 inside the element; Pa s/m^3 through it
    double neckLen = 0.070;          // [E] throttle plate to plenum
    double runnerDia = 0.0450;       // bore of the runner at the head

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
    int tips = 3;                    // [P] outlets with the silencers in place
    double airPump = 4.0e-3;         // [E] secondary air after a cold start, kg/s per bank
    // Four into two into one (Civic only). The pipe behind it runs through a resonator and a muffler, both packed tubes
    double primaryDia2 = 0, secondaryLen = 0, secondaryDia = 0, collectorDia = 0;
    double flexEnd = 0;              // from the collector's mouth to where the wider pipe begins
    double mufStart = 0, mufLen = 0, mufVol = 0;

    // --- Cooling and oil (twin rear radiators with electric fans, dry sump are [P]) ---------
    int radiators = 2;
    double radWidth = 0.50, radHeight = 0.36, radDepth = 0.048;   // [E] each core
    double radWater = 1.6e-3;        // [E] m^3 of coolant in each core
    double ramShare = 0.16;          // [E] air speed at the core against the speed of the car
    double waterPump = 7.2e-3;       // [E] m^3/s at 9,000 rpm
    double hoseVol = 3.2e-3;         // [E] m^3 from the engine to the radiators, and as much on the way back
    double coolantAir = 1.6e-3;      // [E] m^3 of air in the expansion tank
    double coolantVol = 0.0175;      // [E] m^3
    double thermostatOpen = 355.15;  // [E] 82 C
    double thermostatFull = 368.15;  // [E] 95 C
    double capPressure = 108e3;      // [E] Pa gauge
    double oilVol = 0.0120;          // [E] m^3
    double oilFlowRef = 9.0e-4;      // [E] m^3/s with every piston jet playing
    double oilCoolMin = 90.0, oilCoolMax = 950.0;     // [E] W/K from oil to air, standing still and at 60 m/s
    double oilWater = 1250.0;        // [E] W/K from oil to coolant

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
    bool frontDrive = false;
    double wheelbase = 2.605;        // [P] m
    double cgHeight = 0.45;          // [E] m
    double downforce = 0.04;         // [E] on the driven wheels, N per (m/s)^2
    double drivenBrake = 0.35;       // [E] share of the braking done by the driven wheels
    double tyreGrip = 1.32;          // [E]
    double wheelInertia = 1.35, gearInertia = 0.012;  // [E] kg m^2: one driven wheel; the gearbox as the engine turns it
    double driveline = 0.93;         // [E] share of the torque that gets through gearbox and final drive
    double clutchTorque = 680.0;     // [E] N m
    double shiftTime = 0.20;         // [P] upshift, s
    double launchRpm = 4300.0;       // [E] held on the brake, ready to go
    double kickdownRpm = 5200.0;     // [E] flat out the automatic changes down below this

    // --- On its mounts --------------------------------------------------------------------
    double mountMass = 330.0;                                             // [E] kg, everything that shakes with the engine
    double mountInertia[3] = {9.5, 60, 60};                               // [E] kg m^2 about the crank, the upright and the cross axis
    double mountStiff[3] = {9e5, 1.1e6, 6e5}, mountTwist[3] = {42e3, 3.2e5, 3.2e5};      // [E] N/m; N m/rad

    double blockVoice = 1.0;         // how much of the block's noise gets out, against the LFA's insulated engine bay
    double tolerance = 1.0;          // [E] how much the cylinders differ from one another; 0 makes them identical
    double fuelRON = 100.0;

    // --- Derived --------------------------------------------------------------------------
    double crankR() const { return 0.5 * stroke; }
    double pistonArea() const { return circArea(bore); }
    double sweptVol() const { return pistonArea() * stroke; }
    double clearVol() const { return sweptVol() / (compression - 1.0); }
    double displacement() const { return sweptVol() * cylinders; }
    double recipMass() const { return pistonMass + wristMass + rodSmallFrac * rodMass; }
    double rotMass() const { return (1.0 - rodSmallFrac) * rodMass; }
    double deckHeight() const { return crankR() + rodLength + compHeight; }
    int outlets() const { return straightPipe ? banks : tips; }
    int fly() const { return 2 + throws; }           // the flywheel's place in the crank's chain of masses
    double midThrow() const { return 0.5 * (throws - 1); }
    double sweepTop() const { return fuelCut - 100.0; }       // as far as a dyno sweep can go
    double holdTop() const { return fuelCut - (cylinders < 8 ? 300.0 : 100.0); }     // and the brake can hold: few cylinders tug at it
    double camCentre(bool exhaust) const { return exhaust ? 0.5 * (exPhaseMin + exPhaseMax) : 0.5 * (inPhaseMin + inPhaseMax); }
};

// Honda K24A2 (2004-08 Acura TSX) in a 1993 Civic CX hatchback: the race car that Dave Pratte, technical editor of
// Modified Magazine, built and wrote about. The block and the head are stock; what makes the power are the camshafts, the
// header and an open intake and exhaust. Sources of what is tagged [P], more in the README:
//   a  Hybrid Racing, "Dave Pratte's K24 EG Hatch": the list of parts, 250 hp at the front wheels on 94 octane
//   b  his own advertisement on k20a.org, December 2008: 248 hp on a Dynojet, some 2,100 lb without driver, tyres
//   c  makers' and shops' data for those parts: Skunk2, DC Sports, Hybrid Racing's list of gearboxes
//   d  Honda's data, and K24 parts measured by members of k20a.org
inline EngineSpec civicK24() {
    EngineSpec s;
    s.machine = Machine::Civic;
    s.name = "Honda Civic K24";
    s.map = &kCivicMap;
    // Cylinder 1 is at the timing chain. Flat crank: 1 and 4 rise together, half a turn after 2 and 3
    s.cylinders = 4; s.banks = 1; s.throws = 4; s.bankAngle = 0;                          // [P d]
    const int order[4] = {1, 3, 4, 2};                                                    // [P d]
    for (int k = 0; k < kMaxCyl; ++k) s.firingOrder[k] = k < 4 ? order[k] : 0;
    s.bore = 0.0870; s.stroke = 0.0990; s.compression = 10.5;                             // [P d]
    s.redline = 7800; s.fuelCut = 8200;    // [E] nowhere written down. 27 m/s of piston speed is as far as people take the stock block
    s.idleRpm = 950;                       // [E]
    s.rodLength = 0.1520; s.compHeight = 0.0300;                                          // [P d] with half the stroke that is the 231.5 mm deck
    s.borePitch = 0.0940; s.wristDia = 0.0220;                                            // [E]
    s.rodWidth = 0.0200; s.pinDia = 0.0480; s.mainDia = 0.0550;                           // [P d]

    s.pistonMass = 0.316 + 0.027;          // [P d] weighed; the rings are [E]
    s.wristMass = 0.090;                   // [P d]
    s.rodMass = 0.558; s.rodSmallFrac = 0.167 / 0.558;                                    // [P d]
    s.inertiaCrank = 0.034;                // [D] from its 17.2 kg
    s.inertiaFly = 0.075; s.inertiaDamper = 0.0030; s.inertiaFront = 0.0040;              // [E] light flywheel and clutch of a race car
    s.crankStiff = 0.75e6; s.noseStiff = 0.6e6; s.flyStiff = 1.1e6;                       // [E] longer throws than the LFA's

    // [E] five main and four rod bearings, one oil pump in the sump, roller rockers, no power steering or air conditioning
    s.bearingDrag = 0.59; s.bearingFixed = 0.45; s.bearingRise = 0.4; s.windage = 5.0;
    s.waterDrag = 0.7; s.waterDragRise = 1.2; s.followerMu = 0.0045;
    s.electrics = 260; s.fanPower = 160; s.starterTorque = 125;
    s.oilPump = 7.5e-6; s.oilLeak = 6.5e-12; s.oilJets = 1.9e-7; s.oilGrade = 0.75; s.crankVacuum = 1.5e3;

    // --- Skunk2 Tuner Stage 3 camshafts with their springs and titanium retainers in the stock head ------------------
    // [P c] 14 mm / 278 degrees and 13 mm / 282 degrees, taken at 1 mm of lift: seat to seat this model's lobe is longer.
    // Flow coefficients [D]: stock heads pass 285 to 308 and 200 to 207 cfm on the flow bench, at 12.7 mm and 28 inches of
    // water. That is 0.75 to 0.84 and 0.67 to 0.70 here
    s.intake = {0.0350, 0.0140, 342.6, 0.088, 45e3, 300.0, 0.840, 2.95, 0.0055};          // [P d] 35 and 30 mm valves
    s.exhaust = {0.0300, 0.0130, 349.5, 0.082, 45e3, 300.0, 0.700, 2.95, 0.0055};
    // [E] the small lobes: not published for Stage 3, so those of the same maker's Stage 2, 9.8 and 10.3 mm
    s.intakeLow = {0.0098, 288.0}; s.exhaustLow = {0.0103, 293.0};
    s.vtecRpm = 6000;                      // [F] where the two sets pull alike; Skunk2 recommends 5,500 to 6,500, Honda set 6,000
    s.intakeAngle = 25.0; s.exhaustAngle = 25.0;                                          // [E]
    s.inPhaseMin = 85.0; s.inPhaseMax = 135.0;                                            // [E] 50 degrees of phasing, the common swap
    s.exPhaseMin = s.exPhaseMax = 107.0;   // [P c] fixed

    // --- Intake: Vibrant cold air intake. Nobody names the manifold. The TSX's own has 310 mm runners of 45 mm bore on a
    // plenum of 1.65 litres [d]; with that, and all else as here, the power stays a sixth below the published one. This
    // is a little shorter, with the roomy plenum of an aftermarket manifold
    s.throttleDia = 0.0600;                // [P d]
    s.trumpetLen = 0.260;                  // [F] runner
    s.runnerDia = 0.0450; s.trumpetDia = 0.0480;                                          // [D] at the head, [E] at the plenum
    s.portLen = 0.090; s.portDia = 0.0450; // [E]
    s.plenumVol = 0.0040;                  // [F]
    s.plenumLen = 0.360;                   // [E]
    s.ductLen = 0.62; s.ductDia = 0.0730;  // [F], [E] three-inch pipe
    s.tankGive = 0; s.tankVoice = 0.12;    // [E] cast aluminium does not sing
    s.secondaryPortRpm = 0; s.airboxVol = 0;

    // --- Exhaust: DC Sports 4-2-1 header, Vibrant three-inch system behind it ----------------------------------------
    s.primaryDia = 0.0450; s.primaryDia2 = 0.0478;                                        // [P c] 48 stepping to 50.8 mm outside
    s.secondaryDia = 0.0510; s.collectorDia = 0.0605;                                     // [P c] 54 and 63.5 mm outside
    s.primaryLen = 0.450; s.secondaryLen = 0.350;                                         // [F] with the 75 mm inside the head; they matter little
    s.collectorLen = 0.090; s.flexEnd = 0.42;                                             // [E]
    s.pipeDia = 0.0730; s.tipDia = 0.0730; // [P a] three inches
    s.pipeLen = 3.12; s.tipLen = 0.14;     // [E] from the collector to behind the muffler
    s.subStart = 1.05; s.subLen = 0.36; s.subVol = 0.0042;                                // [E] resonator
    s.mufStart = 2.62; s.mufLen = 0.42; s.mufVol = 0.0100;                                // [E] muffler
    s.subHoles = 0.30; s.subPacking = 900.0;                                              // [E]
    s.exhaustValveRpm = 0; s.airPump = 0; s.tips = 1;
    s.catLen = 0; s.catStart = 0;

    // --- Cooling and oil: one radiator in the nose, wet sump ----------------------------------------------------------
    s.radiators = 1; s.radWidth = 0.560; s.radHeight = 0.340; s.radDepth = 0.040;         // [E]
    s.radWater = 1.4e-3; s.ramShare = 0.24; s.waterPump = 3.8e-3; s.hoseVol = 0.45e-3;    // [E]
    s.coolantVol = 0.0062; s.coolantAir = 0.6e-3; s.thermostatOpen = 349.15; s.thermostatFull = 363.15;     // [E]
    s.oilVol = 0.0046; s.oilFlowRef = 4.2e-4; s.oilCoolMin = 9.0; s.oilCoolMax = 95.0; s.oilWater = 520.0;  // [E]

    // --- Vehicle -------------------------------------------------------------------------------------------------------
    s.mass = 953.0 + 80.0;                 // [P b] + driver
    s.cd = s.cdWing = 0.40;                // [E] 0.32 as it left the factory, but here with splitter and rear wing
    s.frontal = 1.90;                      // [E]
    s.tyreRadius = 0.302;                  // [D] from the size, 235/40-17 [P b]
    const double gears[6] = {3.266, 2.130, 1.517, 1.212, 0.972, 0.780};                   // [P a, c] RSX Type S; 4th to 6th from the Integra Type R
    for (int k = 0; k < 6; ++k) s.gears[k] = gears[k];
    s.primaryGear = 1.0; s.finalDrive = 5.062;                                            // [P a] "CRV 5.0"
    s.frontDrive = true; s.rearWeight = 0.38; s.wheelbase = 2.570; s.cgHeight = 0.46;     // wheelbase [P d], the rest [E]
    s.downforce = 0.10; s.drivenBrake = 0.68;                                             // [E]
    s.tyreGrip = 1.40;                     // [E] Toyo R888 [P b]
    s.wheelInertia = 1.0; s.gearInertia = 0.006; s.driveline = 0.95; s.clutchTorque = 400;                  // [E]
    s.shiftTime = 0.35; s.launchRpm = 4500; s.kickdownRpm = 4400;                         // [E] by hand

    // --- Stiff race mounts, balance shafts gone with the stock oil pump [P a] ----------------------------------------------
    s.mountMass = 200;                                                                    // [E]
    const double I[3] = {5.5, 14, 13}, k[3] = {1.6e6, 2.0e6, 1.4e6}, twist[3] = {70e3, 1.6e5, 1.6e5};       // [E]
    for (int j = 0; j < 3; ++j) { s.mountInertia[j] = I[j]; s.mountStiff[j] = k[j]; s.mountTwist[j] = twist[j]; }
    s.blockVoice = 1.6;                    // [E] no sound deadening left
    s.fuelRON = 98.5;                      // [D] 94 octane by the American pump's reckoning
    return s;
}

inline EngineSpec specOf(Machine m) { return m == Machine::Civic ? civicK24() : EngineSpec{}; }

// What is known about the Civic's results, for validation only. Only the power at the wheels was published for this very car.
struct CivicData {
    static constexpr double wheelHp = 248.0;               // Dynojet, 94 octane (b); 250 according to (a)
    // [D] what a chassis dyno shows of the power at the crank. The same engine as it left the factory, rated at 200 hp in the
    // 2004 TSX and 205 in the 2006 one, was measured by their owners at 177 and 189 (AcuraZine): 0.89 and 0.92
    static constexpr double wheelShare = 0.90;
    static constexpr double hp = 745.7;                    // W
    // Shape of the curve: a stock K24A2 with other camshafts and a 4-2-1 header on a Dynojet, by KPower Industries.
    // Read off their chart, whose cursor gives the gearing: 79.7 rpm per mph
    static constexpr double rpm[8] = {3585, 4381, 5178, 5576, 5974, 6771, 7568, 7966};
    static constexpr double wheel[8] = {110, 132, 163, 190, 205, 222, 233, 232};          // hp
};

// Published figures of the LFA, used for validation only; the model never reads them.
struct PublishedData {
    static constexpr double powerKW = 412.0, powerRpm = 8700.0;
    static constexpr double torqueNm = 480.0, torqueRpm = 6800.0;
    static constexpr double torque90Lo = 3700.0, torque90Hi = 9000.0;
    static constexpr double idleToRedline = 0.6;   // seconds
    static constexpr double zeroTo100 = 3.7;       // seconds
    static constexpr double topSpeed = 325.0;      // km/h
    static constexpr double firstGearMax = 83.0;   // km/h at the red line
};

struct CylLayout {
    int bank;        // 0 = right (+Z, odd numbers), 1 = left (-Z, even numbers); an inline engine has bank 0 only
    int thr;         // crank throw, 0 = front
    int fireIndex;   // position in the firing order
};

inline CylLayout cylLayout(const EngineSpec& s, int i) {
    CylLayout c{i % s.banks, i / s.banks, 0};
    for (int k = 0; k < s.cylinders; ++k)
        if (s.firingOrder[k] == i + 1) c.fireIndex = k;
    return c;
}

// Crank angle (rad, 0..4pi) at which cylinder i reaches firing TDC. The interval between the two
// cylinders on a pin follows the bank angle, so changing it makes the engine odd-firing, as it
// would in metal.
inline double fireAngle(const EngineSpec& s, int i) {
    const CylLayout c = cylLayout(s, i);
    return (c.fireIndex / s.banks) * (720.0 / s.throws) * kDeg + (c.bank ? s.bankAngle * kDeg : 0.0);
}

// Crank pin angle of throw t, measured from vertical in the direction of rotation, at theta = 0.
inline double pinAngle0(const EngineSpec& s, int t) {
    return -0.5 * s.bankAngle * kDeg - fireAngle(s, s.banks * t);
}

}  // namespace v10
