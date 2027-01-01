#pragma once
#include "util.h"

// Every dimension the simulator and the geometry generator share.
//
// Provenance tags:
//   [P] published: by the manufacturer (2009 press kit / spec sheet), or for the other four by whoever is named beside it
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

enum class Machine : uint8_t { Lfa, Miata, V4r, S1000rr, Ca2006 };      // decides how the pipes are laid out and what the car, or the motorcycle, around them looks like

// What the engine breathes out through: as it was sold, a racing system, or open pipes
enum class ExhaustFit : uint8_t { Stock, Race, Straight };

// The racing system: freer catalysts or none, and straight-through silencers, plain pipe with holes in its wall and packing around it
struct RaceExhaust {
    double catalyst = 0;             // cells of the catalysts against the stock ones' (which are of 600 per square inch); 0 = none fitted
    int tips = 1;                    // outlets, each with a silencer of its own
    double linkLen = 0;              // Ducati: from where the stock silencer's first chamber ended up to where the pipe forks
    double tailLen = 0, tailDia = 0; // last pipe before each outlet; the Miata keeps its own
    // Each silencer: where it begins, length, room for the packing around the pipe. Counted along the last pipe; on the LFA from
    // where the main silencer began, on the Miata from the collector
    double canStart = 0, canLen = 0, canVol = 0;
    double holes = 0.35, packing = 200.0;      // [E] open share of the pipe's wall inside it; flow resistance of 2 cm of glass wool, Pa s/m
};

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
    double idleEager = 1.0;                         // how hard they go after the idle speed, in proportion to that. In the cold always at full measure
    double startAir = 0.0;                          // further opening just after a start in the cold, gone again a few seconds later
    bool idleBest = false;                          // idle control advances no spark past its best, where still more would cost torque instead of adding any
    bool idleApart = false;                         // the air at idle, where old gas takes much of the room, is learned apart from the rest, and only from
                                                    // cylinders that burned: coasting without fuel they fill with fresh air alone
    bool careful = false;                           // for a crank so light that one or two lost charges stall it: a throttle snapped open is answered cylinder by
                                                    // cylinder, with fuel for the air that can still get in and a spark for what has got in; and the air to idle on is safe
                                                    // from the slip controller, and from being learned away while the revs are only passing by
};
extern const EcuMap kLfaMap, kMiataMap, kV4rMap, kS1000rrMap, kCa2006Map;    // in ecu.cpp

// Headers and engine management made for one engine with one exhaust, instead of the ones it was sold with: found by tools/match.cpp,
// within what can be laid out around the engine [F]. The mixture stays as it is, and so does everything about idling
struct CamTable { double rpm[17], in[17], ex[17]; };      // full-load lobe centres, crank degrees
struct ExhaustMatch {
    double primaryLen, primaryDia, primaryDia2, secondaryLen, secondaryDia;       // as in EngineSpec; 0 where the engine has no such pipe
    double vtecRpm, hornRpm;                        // when the lobes change over, when the horns are raised; 0 likewise
    double air[9];                                  // trapped air at full load against that in EcuMap::air, at EcuMap::airRpm
    CamTable cams{};                                // instead of EcuMap's. Empty where the camshafts cannot be turned
    bool turnsCams() const { return cams.rpm[16] > 0; }
};
extern const ExhaustMatch kLfaMatch[3], kMiataMatch[3], kV4rMatch[3], kS1000rrMatch[3];       // by ExhaustFit, in ecu.cpp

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
    double pinGap = 0;               // crank degrees from the first pin's firing to the second's; 0 = the pins fire evenly spread
    double bore = 0.0880;            // [P]
    double stroke = 0.0790;          // [P]
    double bankAngle = 72.0;         // [P] degrees
    double lean = 0;                 // degrees by which an engine in line is tilted, the way its pins go over the top
    double compression = 12.0;       // [P]
    double redline = 9000.0;         // [P] rpm
    double fuelCut = 9500.0;         // [P] rpm
    double topCut = 0;               // rpm: a higher limit in the last gear, and on the dyno; 0 = the same in every gear
    double cutLead = 0.004;          // [E] s: fuel already under way burns for a cycle and a quarter and so much longer, and the limiter allows for it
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
    double crankBalance = 0;         // counterweight at each pin beyond that for the rods' big ends, as a share of one cylinder's reciprocating mass
    double crankStiff = 1.15e6, noseStiff = 0.8e6, flyStiff = 1.6e6;     // [E] N m/rad from throw to throw, to the front hub, to the flywheel

    // --- Friction and pumps ---------------------------------------------------------------
    double bearingDrag = 1.12;       // [E] Petroff friction of six main and ten rod bearings, N m per Pa s and rad/s
    double bearingFixed = 0.9, bearingRise = 0.8, windage = 6.0;         // [E] N m: always, and at 9,000 rpm in proportion to speed and to its square
    double waterDrag = 1.3, waterDragRise = 2.3;                         // [E] N m at 9,000 rpm, likewise: water and scavenge pumps
    double followerMu = 0.0085;      // [E] friction where the cam works the valve: a DLC-coated finger
    double electrics = 620.0, fanPower = 340.0;                          // [E] W; each fan
    double starterTorque = 190.0;    // [E] N m at the crank, stalled
    double starterFree = 340.0;      // [E] rpm: turning so fast it has no pull left
    double selfRpm = 520.0;          // from here on the engine management takes it that the engine runs, no longer that the starter turns it
    double idleLate = 0;             // crank degrees by which burning is put off at idle: that takes more air, which leaves less room for old gas
    double startedRpm = 560.0;       // it runs by itself from here on, and the starter can be let go
    double kickRpm = 1200.0;         // below this an early spark would throw a crank with hardly any flywheel back: well under idle, or it could not idle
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
    // Desmodromic: a second lobe and rocker pull every valve shut again, and there is no spring to speak of. The closing
    // rocker takes hold once the valve lags its opening lobe by the clearance
    bool desmo = false;
    double closerGap = 0.10e-3, closerStiff = 6.0e6;  // m, N/m
    // Pneumatic: in place of a coil of steel, gas shut in under a piston on the stem pushes every valve closed. Preload is its force with
    // the valve shut, this the height of the gas then; the further the valve opens, the less room is left and the harder the gas pushes
    double gasSpring = 0;            // m; 0 = springs of steel
    double camStiff = 9.0e6, camDamp = 260.0;         // [E] N/m, N s/m: what gives way between a lobe and its valve
    // VTEC: below this speed a pair of milder lobes works the valves, above it oil pressure locks in the lobes given
    // with the valves. 0 = one set of lobes for all speeds
    double vtecRpm = 0;
    Lobe intakeLow, exhaustLow;
    // ShiftCam does the same on the intake side alone: both lobes sit side by side on a sleeve that actuators slide along the
    // shaft, so neither warmth nor oil pressure has a say in it
    bool shiftCam = false;

    // --- Intake (ten individual throttle bodies, split surge tank, two air cleaners are [P]) -
    double portLen = 0.125;          // [E] valve to throttle plate
    double trumpetLen = 0.1893;       // [F] throttle plate to bellmouth
    double portDia = 0.0435;         // [E] equivalent port diameter at the valves
    double throttleDia = 0.0492;     // [F]
    double trumpetDia = 0.0530;      // [E] at the bellmouth
    // Variable-length trumpets (motorcycles only): a second horn sits on each fixed one and is raised off it at high revs
    double hornLen = 0, hornRise = 0, hornRpm = 0;    // m; how far it is raised, m; from what speed
    double plenumVol = 0.0132;       // [E] m^3
    double plenumLen = 0.500;
    double ductLen = 0.30, ductDia = 0.078;
    double airboxVol = 0.0120;       // each
    double snorkelLen = 0.30, snorkelDia = 0.062;     // primary inlet, always open
    double ramGain = 0;              // [E] share of the oncoming air's dynamic pressure that arrives in the inlets
    double snorkel2Len = 0.14, snorkel2Dia = 0.074;   // secondary inlet
    double secondaryPortRpm = 3000.0;                 // [P] opens above this speed
    double porousWall = 6000.0;      // [E] flow resistance of the primary inlet's porous duct ([P] that it is porous), Pa s/m
    double tankGive = 1.5e-4;        // [F] how far the surge tank's panels yield to sound, m^3/s per Pa: what they radiate, the air loses
    double tankVoice = 1.0;          // how loud those panels sing, against the LFA's
    // A single throttle ahead of the plenum instead (Miata only): open-element filter, intake pipe, throttle, plenum
    double filterVol = 0.0018, filterDrag = 1500.0;   // [E] m^3 inside the element; Pa s/m^3 through it
    double neckLen = 0.070;          // [E] throttle plate to plenum
    double runnerDia = 0.0450;       // bore of the runner at the head

    // --- Exhaust (equal-length manifolds, sub muffler, two-stage muffler, 3 outlets are [P]) --
    double primaryLen = 0.763;       // [F] valve to collector
    double exPortLen = 0.075;        // [E] of that inside the water-cooled head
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
    ExhaustFit exhaustFit = ExhaustFit::Stock;
    const ExhaustMatch* match = nullptr;      // headers and map made for that exhaust, if they are fitted: see fitted()
    // Nobody publishes the dimensions of a racing exhaust for this car. [E]: metal catalysts of 200 cells, no sub muffler, and for
    // each bank a silencer of 300 x 140 mm in place of the shared one
    RaceExhaust race{1.0 / 3, 2, 0, 0.372, 0.0660, 0.060, 0.300, 0.0035};
    // Straight-piped: catalysts and both silencers cut out, each bank's pipe running on, open, to an outlet of its own
    double openTailLen = 0.388;      // [E] from where the main silencer ended to the mouth of such a pipe
    int tips = 3;                    // [P] outlets with the silencers in place
    int openTips = 0;                // outlets without them; 0 = one for every bank
    double airPump = 4.0e-3;         // [E] secondary air after a cold start, kg/s per bank
    // Four into two into one. The Miata's pipe runs on through a resonator and a muffler, both packed tubes; on the BMW the
    // muffler is the one at the very end, around its last pipe, and starts so far behind the silencer under the engine
    double primaryDia2 = 0, secondaryLen = 0, secondaryDia = 0, collectorDia = 0;
    double primaryDia3 = 0;          // Formula One: the primaries widen twice on their way
    bool bare = false;               // open pipes are what it raced with: there is no other exhaust, nor headers to match one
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
    double fanOn = 366.0;            // [E] K: the fans start here and give their all nine degrees further up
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
    double gears[7] = {3.231, 2.188, 1.609, 1.233, 0.970, 0.795};   // [P]
    int gearCount = 6;
    double rearWeight = 0.52;        // [P]
    double wheelbase = 2.605;        // [P] m
    double cgHeight = 0.45;          // [E] m
    double downforce = 0.04;         // [E] on the driven wheels, N per (m/s)^2
    double drivenBrake = 0.35;       // [E] share of the braking done by the driven wheels
    double tyreGrip = 1.32;          // [E]
    double wheelInertia = 1.35, gearInertia = 0.012;  // [E] kg m^2: one driven wheel; the gearbox as the engine turns it
    double driveline = 0.93;         // [E] share of the torque that gets through gearbox and final drive
    double clutchTorque = 680.0;     // [E] N m
    double shiftTime = 0.20;         // [P] upshift, s
    bool seamless = false;           // the next gear takes over from the last under load, and the clutch stays shut
    double antiStall = 0;            // rpm below which the ECU throws an automatic clutch open, whatever else it is doing; 0 = it does not
    bool deft = false;               // the automatic works clutch and gears like a rider whose engine has hardly any flywheel: it lets go as fast as the revs drop,
                                     // and does not change up as long as only the engine is turning fast
    double launchRpm = 4300.0;       // [E] held on the brake, ready to go
    double kickdownRpm = 5200.0;     // [E] flat out the automatic changes down below this
    double quickest = 16000.0;       // [E] rpm/s: the steepest climb the rev limiter has to look ahead for
    double jitter = 1.0;             // how hard the firing pulses jerk the crank along, against the LFA's: steady running is judged by it
    double strollUp = 2700.0, strollDown = 1500.0;    // [E] rpm: where it changes with hardly any throttle
    double biteRpm = 1150.0, biteRise = 2700.0;       // [E] the clutch bites around this speed, and so much higher at full throttle
    double gripRpm = 1500.0, dragRpm = 1050.0;        // [E] turning this fast by the wheels it closes for good; and without throttle it lets go
    bool wheelies = false;           // strong and short enough to lift its front wheel: the electronics have to hold it down

    // --- On its mounts --------------------------------------------------------------------
    double mountMass = 330.0;                                             // [E] kg, everything that shakes with the engine
    double mountInertia[3] = {9.5, 60, 60};                               // [E] kg m^2 about the crank, the upright and the cross axis
    double mountStiff[3] = {9e5, 1.1e6, 6e5}, mountTwist[3] = {42e3, 3.2e5, 3.2e5};      // [E] N/m; N m/rad

    double blockVoice = 1.0;         // how much of the block's noise gets out, against the LFA's insulated engine bay
    double tolerance = 1.0;          // [E] how much the cylinders differ from one another; 0 makes them identical
    double tumble = 1.0;             // [E] how violently the ports stir the charge, against the LFA's: the flame follows the eddies
    double fuelRON = 100.0;
    double injector = 9.0e-3;        // [E] kg/s, static flow of one injector
    // The spray cools the charge: its vapour brings along this share of the energy that air of the same mass has there, and the less, the more
    // of the heat it takes to evaporate comes out of the air instead of the hot port and valves. From above the trumpets it has time for that
    double sprayWarmth = 0.30;
    bool overhead = false;           // the injectors sit above the trumpets, not in the ports
    bool knockLimited = false;       // compressed so highly that at full load knock sets the spark, not the best phasing of the burn

    // --- Derived --------------------------------------------------------------------------
    double crankR() const { return 0.5 * stroke; }
    double pistonArea() const { return circArea(bore); }
    double sweptVol() const { return pistonArea() * stroke; }
    double clearVol() const { return sweptVol() / (compression - 1.0); }
    double displacement() const { return sweptVol() * cylinders; }
    double recipMass() const { return pistonMass + wristMass + rodSmallFrac * rodMass; }
    double rotMass() const { return (1.0 - rodSmallFrac) * rodMass; }
    double deckHeight() const { return crankR() + rodLength + compHeight; }
    // The same engine with another exhaust, and with headers and a map to match it or without
    EngineSpec fitted(ExhaustFit f, bool matched) const;
    void breatheAs(const EngineSpec& o);             // takes over all that fitted() may have changed there
    bool stockExhaust() const { return exhaustFit == ExhaustFit::Stock; }
    bool raceExhaust() const { return exhaustFit == ExhaustFit::Race; }
    bool straightPipe() const { return exhaustFit == ExhaustFit::Straight; }
    double catalyst() const { return catLen <= 0 || straightPipe() ? 0.0 : raceExhaust() ? race.catalyst : 1.0; }       // see RaceExhaust; 0 = none fitted
    int outlets() const { return stockExhaust() ? tips : raceExhaust() ? race.tips : openTips ? openTips : banks; }
    bool chambers() const { return stockExhaust() && !bare; }      // the gas has to pass through those of the stock silencer
    int fly() const { return 2 + throws; }           // the flywheel's place in the crank's chain of masses
    double midThrow() const { return 0.5 * (throws - 1); }
    double limit() const { return topCut > 0 ? topCut : fuelCut; }      // the highest the engine ever turns
    int evenBangs() const { return pinGap > 0 ? cylinders : cylinders / 2; }       // over so many of them an uneven firing order, or a single weak bang, evens out
    bool motorcycle() const { return machine == Machine::V4r || machine == Machine::S1000rr; }
    bool lightCrank() const { return jitter > 1.0; }        // every bang jerks it along so hard that its speed has to be read over several
    bool hurriesValves() const { return fuelCut > 18000; }      // so fast that their motion has to be worked out with more care, see ValveTrain
    // The number that the maker gives cylinder i. Cosworth counts 1 to 4 down the right bank and 5 to 8 down the left
    int number(int i) const { return machine == Machine::Ca2006 ? i / 2 + (i % 2 ? 5 : 1) : i + 1; }
    double sweepTop() const { return limit() - 100.0; }       // as far as a dyno sweep can go
    double holdTop() const { return limit() - (cylinders < 8 ? 300.0 : 100.0); }     // and the brake can hold: few cylinders tug at it
    double camCentre(bool exhaust) const { return exhaust ? 0.5 * (exPhaseMin + exPhaseMax) : 0.5 * (inPhaseMin + inPhaseMax); }
};

// Honda K24A2 out of a 2004 Acura TSX in a second-generation Mazda Miata (NB, 1998-2005): the track car that Honda-Tech
// wrote about in "K24-Swapped Mazda Miata on Track!". The engine is as Honda built it; what makes the power are KMiata's
// intake manifold and header, a cam gear with twice the travel, and a Hondata KPro. Sources of what is tagged [P]:
//   a  that article: 223 hp and 178 lb-ft at the wheels, 2,060 lb with the interior out
//   b  KPower (KMiata), who make the parts: planning guide and "K24A2 Miata Installation Guide", January 2022
//   c  makers' data for the header, and Mazda's for the car
//   d  Honda's data, and K24 parts measured by members of k20a.org and by MotoIQ
inline EngineSpec miataK24() {
    EngineSpec s;
    s.machine = Machine::Miata;
    s.name = "Mazda Miata K24";
    s.map = &kMiataMap;
    // Cylinder 1 is at the timing chain. Flat crank: 1 and 4 rise together, half a turn after 2 and 3
    s.cylinders = 4; s.banks = 1; s.throws = 4; s.bankAngle = 0;                          // [P d]
    const int order[4] = {1, 3, 4, 2};                                                    // [P d]
    for (int k = 0; k < kMaxCyl; ++k) s.firingOrder[k] = k < 4 ? order[k] : 0;
    s.bore = 0.0870; s.stroke = 0.0990; s.compression = 10.5;                             // [P d]
    s.redline = 7800; s.fuelCut = 8200;    // [P b] "we generally set the rev limiter to 8200 RPM for track use"
    s.idleRpm = 1000;                      // [P b] 1,000 to 1,200
    s.rodLength = 0.1520; s.compHeight = 0.0300;                                          // [P d] with half the stroke that is the 231.5 mm deck
    s.borePitch = 0.0940; s.wristDia = 0.0220;                                            // [E]
    s.rodWidth = 0.0200; s.pinDia = 0.0480; s.mainDia = 0.0550;                           // [P d]

    s.pistonMass = 0.316 + 0.027;          // [P d] weighed; the rings are [E]
    s.wristMass = 0.090;                   // [P d]
    s.rodMass = 0.558; s.rodSmallFrac = 0.167 / 0.558;                                    // [P d]
    s.inertiaCrank = 0.034;                // [D] from its 17.2 kg
    s.inertiaFly = 0.075; s.inertiaDamper = 0.0030; s.inertiaFront = 0.0040;              // [E] KMiata's light flywheel, a clutch for the 1.8 Miata
    s.crankStiff = 0.75e6; s.noseStiff = 0.6e6; s.flyStiff = 1.1e6;                       // [E] longer throws than the LFA's

    // [E] five main and four rod bearings, one oil pump in the sump, roller rockers, no power steering or air conditioning
    s.bearingDrag = 0.59; s.bearingFixed = 0.45; s.bearingRise = 0.4; s.windage = 5.0;
    s.waterDrag = 0.7; s.waterDragRise = 1.2; s.followerMu = 0.0045;
    s.electrics = 260; s.fanPower = 160; s.starterTorque = 125;
    s.oilPump = 7.5e-6; s.oilLeak = 6.5e-12; s.oilJets = 1.9e-7; s.oilGrade = 0.75; s.crankVacuum = 1.5e3;

    // --- Honda's own camshafts ----------------------------------------------------------------------------------------
    // [P d] MotoIQ measured 210 and 212 degrees at 0.050 inch, 11.45 and 11.5 mm. Flow coefficients [D]: stock heads pass
    // 285 to 308 and 200 to 207 cfm on the flow bench, at 12.7 mm and 28 inches of water: 0.75 to 0.84 and 0.67 to 0.70 here
    s.intake = {0.0350, 0.01145, 269.0, 0.088, 40e3, 300.0, 0.840, 2.95, 0.0055};         // [P d] 35 and 30 mm valves
    s.exhaust = {0.0300, 0.0115, 271.5, 0.082, 40e3, 300.0, 0.700, 2.95, 0.0055};
    s.intakeLow = {0.0089, 262.0}; s.exhaustLow = {0.0088, 262.0};                        // [E] the small lobes
    s.vtecRpm = 4500;                      // [E] where a tuner puts it. Honda set 6,000, but with this header the big lobes pull harder long before
    s.intakeAngle = 25.0; s.exhaustAngle = 25.0;                                          // [E]
    s.inPhaseMin = 80.0; s.inPhaseMax = 130.0;                                            // [P b] the 50-degree gear; where it starts is [E]
    s.exPhaseMin = s.exPhaseMax = 113.0;   // [E] fixed

    // --- Intake: KMiata's manifold with its throttle at the front, a three-inch pipe out past the radiator --------------
    s.throttleDia = 0.0740;                // [P b]
    s.trumpetLen = 0.265;                  // [F] runner
    s.runnerDia = 0.0460; s.trumpetDia = 0.0490;                                          // [F] at the head, [E] at the plenum
    s.portLen = 0.090; s.portDia = 0.0450; // [E]
    s.plenumVol = 0.0042;                  // [F]
    s.plenumLen = 0.360;                   // [E]
    s.ductLen = 0.50; s.ductDia = 0.0730;  // [E] "at least 18 inches", [P b] three inches
    s.tankGive = 0; s.tankVoice = 0.12;    // [E] cast aluminium does not sing
    s.secondaryPortRpm = 0; s.airboxVol = 0;

    // --- Exhaust: KMiata's 4-2-1 race header, its three-inch system behind it ------------------------------------------
    s.primaryDia = s.primaryDia2 = 0.0448; // [P c] 1.88 inches outside
    s.secondaryDia = 0.0510; s.collectorDia = 0.0605;                                     // [P c] 2.13 and 2.5 inches, opening out to 3
    s.primaryLen = 0.430; s.secondaryLen = 0.340;                                         // [F] with the 75 mm inside the head
    s.collectorLen = 0.090; s.flexEnd = 0.42;                                             // [E]; the flexible joint is [P b]
    s.pipeDia = 0.0730; s.tipDia = 0.0730; // [P b] three inches
    s.pipeLen = 2.70; s.tipLen = 0.14;     // [E] from the collector to behind the muffler
    s.subStart = 0.95; s.subLen = 0.36; s.subVol = 0.0042;                                // [E] resonator
    s.mufStart = 2.22; s.mufLen = 0.40; s.mufVol = 0.0100;                                // [E] muffler
    s.subHoles = 0.30; s.subPacking = 900.0;                                              // [E]
    s.exhaustValveRpm = 0; s.airPump = 0; s.tips = 1;
    s.catLen = 0; s.catStart = 0;
    // KPower's race system for this car is what it has already: a resonator and a straight-through muffler. One step further on
    // the resonator goes, and the muffler makes way for a round one of 340 x 145 mm [E]
    s.race = {0, 1, 0, 0, 0, 2.250, 0.340, 0.0042};

    // --- Cooling and oil: an aluminium radiator in the nose, wet sump --------------------------------------------------
    s.radiators = 1; s.radWidth = 0.560; s.radHeight = 0.340; s.radDepth = 0.040;         // [E]
    s.radWater = 1.4e-3; s.ramShare = 0.24; s.waterPump = 3.8e-3; s.hoseVol = 0.45e-3;    // [E]
    s.coolantVol = 0.0062; s.coolantAir = 0.6e-3; s.thermostatOpen = 349.15; s.thermostatFull = 363.15;     // [E]
    s.oilVol = 0.0066;                     // [P b] seven quarts in KPower's pan
    s.oilFlowRef = 4.2e-4; s.oilCoolMin = 9.0; s.oilCoolMax = 95.0; s.oilWater = 520.0;   // [E]

    // --- Vehicle -------------------------------------------------------------------------------------------------------
    s.mass = 934.0 + 80.0;                 // [P a] + driver
    s.cd = s.cdWing = 0.36;                // [P c]
    s.frontal = 1.71;                      // [E] from 1.68 m of width and 1.23 m of height
    s.tyreRadius = 0.288;                  // [E] 205/50-15
    const double gears[6] = {3.760, 2.269, 1.645, 1.257, 1.000, 0.843};                   // [P c] the NB's own six-speed
    for (int k = 0; k < 6; ++k) s.gears[k] = gears[k];
    s.primaryGear = 1.0; s.finalDrive = 3.909;                                            // [P b] "a 6-speed with a 3.90 or 4.10"
    s.rearWeight = 0.48; s.wheelbase = 2.270; s.cgHeight = 0.45;                          // wheelbase [P c], the rest [E]
    s.downforce = 0; s.drivenBrake = 0.32;                                                // [E]
    s.tyreGrip = 1.30;                     // [E] "sticky tires"
    s.wheelInertia = 0.85; s.gearInertia = 0.006; s.driveline = 0.92; s.clutchTorque = 380;                 // [E]
    s.shiftTime = 0.35; s.launchRpm = 4500; s.kickdownRpm = 4400; s.quickest = 24000;     // [E] by hand

    // --- Stiff mounts ------------------------------------------------------------------------------------------------
    s.mountMass = 200;                                                                    // [E]
    const double I[3] = {5.5, 14, 13}, k[3] = {1.6e6, 2.0e6, 1.4e6}, twist[3] = {70e3, 1.6e5, 1.6e5};       // [E]
    for (int j = 0; j < 3; ++j) { s.mountInertia[j] = I[j]; s.mountStiff[j] = k[j]; s.mountTwist[j] = twist[j]; }
    s.blockVoice = 1.6;                    // [E] no sound deadening left
    s.fuelRON = 98.0;                      // [E] 93 octane by the American pump's reckoning
    return s;
}

// Ducati Panigale V4 R, model year 2019: the 998 cc homologation special for the Superbike World Championship, with the
// Desmosedici Stradale R engine. Sources of what is tagged [P], more in the README:
//   a  Ducati's brochure for the 2019 model
//   b  mcnews.com.au and Cycle News on the launch, after Ducati's press kit
//   c  Cycle World, "Desmo or Not?": the 1,103 cc Desmosedici Stradale it is derived from, taken apart in words
//   d  Motorcycle.com on the same engine's launch: which cylinder fires when
//   e  MotoStatz, who timed one and quote its speed in every gear
//   f  TopSpeed and ThrottleCraze, who quote Ducati's data sheet for the 2019 V4 R; the horns' lengths are those of the
//      Streetfighter V4
//   g  TotalMotorcycle, who quote Ducati's press kit for the 1,103 cc engine: air box, camshaft drive, sump
//   h  Ducati's accessories pages for the V4 R's racing exhaust, as a search engine quotes them
// The crank lies across the bike and turns against its wheels. In here X points along it to the left of the bike, where
// the alternator is, and Z ahead. Bank 0 is the front one, 42 degrees above the horizontal [P d]; bank 1 leans back.
inline EngineSpec panigaleV4R() {
    EngineSpec s;
    s.machine = Machine::V4r;
    s.name = "Ducati Panigale V4 R";
    s.map = &kV4rMap;
    // Twin Pulse: front left at 0, rear left at 90, front right at 290, rear right at 380 degrees [P b, d]. That is two pins
    // 70 degrees apart, each with a front and a rear cylinder. The numbers are this program's: 1 front left, 2 rear left,
    // 3 front right, 4 rear right
    s.cylinders = 4; s.banks = 2; s.throws = 2; s.bankAngle = 90; s.pinGap = 290;         // [P a, b]
    for (int k = 0; k < kMaxCyl; ++k) s.firingOrder[k] = k < 4 ? k + 1 : 0;
    s.bore = 0.0810; s.stroke = 0.0484; s.compression = 14.0;                             // [P a, b]
    s.redline = 15500;                     // [E]
    s.fuelCut = 16000; s.topCut = 16500;   // [P a] the higher one in sixth
    s.idleRpm = 1650;                      // [E]
    s.rodLength = 0.1043;                  // [P b]
    s.compHeight = 0.0270; s.borePitch = 0.0980; s.wristDia = 0.0180;                     // [E] a timing gear or chain fits between the bores
    s.pinDia = 0.0340; s.mainDia = 0.0375; // [P c]
    s.rodWidth = 0.0185;                   // [E]

    // [E] Ducati says only what it saved: 1,100 g at the crank, 100 g at every rod (titanium) [P a]
    s.pistonMass = 0.205; s.wristMass = 0.042; s.rodMass = 0.255; s.rodSmallFrac = 0.30;
    s.inertiaCrank = 0.0072;
    s.inertiaFly = 0.0062;                 // primary gear, and gearbox shaft with the dry clutch at 1 / 1.8 of the speed
    s.inertiaDamper = 0.0010; s.inertiaFront = 0.0030;      // no damper as such: the end of the crank; alternator rotor, cams and pumps
    s.crankBalance = 1.0;                  // [D] cancels the first order altogether, as only a 90-degree V allows
    s.crankStiff = 0.55e6; s.noseStiff = 0.35e6; s.flyStiff = 0.50e6;                     // [E]

    // [E] three plain main bearings and four big ends, but at twice the LFA's speed; one feed and three return pumps [P c]
    s.bearingDrag = 0.215; s.bearingFixed = 0.40; s.bearingRise = 0.30; s.windage = 1.9;
    s.waterDrag = 0.35; s.waterDragRise = 0.40; s.followerMu = 0.0085;
    s.electrics = 280; s.fanPower = 120; s.starterTorque = 62; s.startedRpm = 1150;
    s.idleLate = 50;                       // [E] camshafts that cannot be turned overlap as much at idle as at full power
    s.oilPump = 3.6e-6; s.oilLeak = 8.0e-12; s.oilJets = 3.0e-7; s.oilGrade = 0.85; s.crankVacuum = 6e3;

    // --- Desmodromic valve gear --------------------------------------------------------------------------------------
    // [P c] of the 1,103 cc engine: open from 18 before to 57.5 after and from 60 before to 27 after dead centre, lift 12.4
    // and 10.8 mm. Nobody says at what lift those angles were taken; here it is 0.3 mm [F], which makes this model's lobes
    // 295 and 310 degrees long from seat to seat. The R has more lift [P a], how much more is [E]
    s.intake = {0.0340, 0.0132, 295.0, 0.036, 1.5e3, 28.0, 0.853, 2.95, 0.0050};          // [P b] 34 mm, titanium; [F] flow
    s.exhaust = {0.0275, 0.0113, 310.5, 0.037, 1.5e3, 28.0, 0.785, 2.95, 0.0050};         // [P b] 27.5 mm, steel; [F] flow
    s.desmo = true;
    s.intakeAngle = 12.0; s.exhaustAngle = 13.5;                                          // [P c]
    s.inPhaseMin = s.inPhaseMax = 109.75; s.exPhaseMin = s.exPhaseMax = 106.5;            // [P c] fixed

    // --- Intake: ram ducts, air box, a throttle for every cylinder with a horn that is raised off it at high revs -------
    s.throttleDia = 0.0560;                // [P a] oval, of this equivalent diameter
    s.portLen = 0.123; s.portDia = 0.0418; // [F]
    s.trumpetLen = 0.0715; s.hornLen = 0.055;               // [P f] 25 mm raised and 80 mm lowered, plus 46 mm of throttle body [F]
    s.hornRise = 0.030; s.hornRpm = 13250; // [E], [F]
    s.trumpetDia = 0.0600;                 // [E]
    s.plenumVol = 0.0105; s.plenumLen = 0.300; s.airboxVol = 0.0023;                      // [P g] 12.8 litres together, [E] behind and ahead of the filter
    s.snorkelLen = 0.42; s.snorkelDia = 0.0680; s.ramGain = 0.7;                          // [E], [F], [E] each of the two ducts from the nose
    s.secondaryPortRpm = 0; s.tankGive = 0.4e-4; s.tankVoice = 0.6;                       // [E]

    // --- Exhaust: 4 into 2 into 1 into 2, two catalysts [P f]; silencer under the engine ----------------------------------
    s.primaryDia = 0.0360; s.primaryLen = 0.4758;                                         // [F]
    s.secondaryDia = 0.0527; s.secondaryLen = 0.428;                                      // [F]
    s.collectorLen = 0.070; s.pipeDia = 0.0660; s.pipeLen = 0.094;                        // [E], [F], [F]
    s.catStart = 0.252; s.catLen = 0.070; s.catDia = 0.0822;                              // [F], [E], [F] one in each secondary
    s.mufflerVol = 0.0062; s.mufflerWidth = 0.300; s.mufflerIn = 0.55; s.mufflerMid = 0.45;                 // [E]
    s.throughLen = 0.110; s.throughHoles = 0.22; s.transferLen = 0.060; s.transferDia = 0.0360;             // [E]
    s.tips = 2; s.tipLen = 0.110; s.tipDia = 0.0487;                                      // [P f], [E], [F]
    s.exhaustValveRpm = 6000;              // [E]
    s.openTips = 1; s.openTailLen = 0.300; // [E]
    // The racing exhaust that Ducati sells for it: titanium, no catalysts, two silencers under the seat [P h]. Its headers are its
    // own as well; here it keeps the stock ones, and all lengths and sizes are [E]
    s.race = {0, 2, 0.690, 0.420, 0.0500, 0.110, 0.280, 0.0018};
    s.subLen = 0; s.subVol = 0; s.airPump = 0;

    // --- Cooling and oil: a radiator in the nose with the oil cooler below it, semi-dry sump [P c] ------------------------
    s.radiators = 1; s.radWidth = 0.400; s.radHeight = 0.290; s.radDepth = 0.036;         // [E]
    s.radWater = 0.7e-3; s.ramShare = 0.30; s.waterPump = 1.9e-3; s.hoseVol = 0.25e-3;    // [E]
    s.coolantVol = 0.0030; s.coolantAir = 0.35e-3; s.thermostatOpen = 348.15; s.thermostatFull = 361.15;    // [E]
    s.oilVol = 0.0034; s.oilFlowRef = 6.0e-4; s.oilCoolMin = 10.0; s.oilCoolMax = 330.0; s.oilWater = 160.0;                // [E]

    // --- Motorcycle -----------------------------------------------------------------------------------------------------
    s.mass = 193.0 + 80.0;                 // [P a] kerb + rider
    s.cd = s.cdWing = 0.56; s.frontal = 0.62;               // [E], [F] with the rider down behind the screen, for the timed 198 mph [e]
    s.tyreRadius = 0.3357;                 // [D] from the speeds in every gear [e]
    const double gears[6] = {38.0 / 14, 36.0 / 17, 33.0 / 19, 32.0 / 21, 30.0 / 22, 30.0 / 24};             // [P f], and they fit [e]
    for (int k = 0; k < 6; ++k) s.gears[k] = gears[k];
    s.primaryGear = 1.80; s.finalDrive = 42.0 / 15;         // [P f, b]
    s.rearWeight = 0.50; s.wheelbase = 1.471; s.cgHeight = 0.66;                          // [E], [P], [E] with the rider
    s.wheelies = true;
    s.downforce = 0.0; s.drivenBrake = 0.08;                // [E] the wings press on the front wheel; hardly any braking is done behind
    s.tyreGrip = 1.45;                     // [E]
    s.wheelInertia = 0.32; s.gearInertia = 0.0012; s.driveline = 0.93; s.clutchTorque = 260;                // [E]; the model counts two wheels
    s.shiftTime = 0.070;                   // [E] with the quick-shifter
    s.launchRpm = 9000; s.kickdownRpm = 9000; s.strollUp = 5000; s.strollDown = 2900;     // [E]
    s.quickest = 70000; s.jitter = 6.0;    // [E] a crank as light as this one
    s.biteRpm = 2300; s.biteRise = 6000; s.gripRpm = 3000; s.dragRpm = 1850;              // [E]

    // --- The engine is part of the frame -----------------------------------------------------------------------------------
    s.mountMass = 95;                                                                     // [E]
    const double I[3] = {2.4, 3.6, 3.4}, k[3] = {1.8e6, 2.6e6, 1.8e6}, twist[3] = {9e4, 1.4e5, 1.4e5};      // [E]
    for (int j = 0; j < 3; ++j) { s.mountInertia[j] = I[j]; s.mountStiff[j] = k[j]; s.mountTwist[j] = twist[j]; }
    s.blockVoice = 1.8;                    // [E] nothing but a thin fairing around it
    s.fuelRON = 98.0;                      // [E]
    s.knockLimited = true;                 // [D] 14 to 1
    return s;
}

// Published figures of the Panigale V4 R, for validation only
struct V4rData {
    static constexpr double powerKW = 162.0, powerRpm = 15250.0, torqueNm = 112.0, torqueRpm = 11500.0;          // (a) as sold
    static constexpr double raceKW = 174.0, raceRpm = 15500.0, raceNm = 119.0, raceNmRpm = 11750.0;              // (a) with the full racing exhaust
    // Cycle World's dynamometer, October 2019: 203.99 hp at 15,820 rpm and 76.65 lb-ft at 12,300 at the rear wheel
    static constexpr double wheelKW = 152.1, wheelRpm = 15820.0, wheelNm = 103.9, wheelNmRpm = 12300.0;
    static constexpr double wheelShare = wheelKW / powerKW;                                                       // [D]
    static constexpr double to200 = 7.09, quarter = 9.95, topSpeed = 319.0;                                       // (e) s, s, km/h
};

// BMW S 1000 RR, model year 2019 (K67), the first with ShiftCam. Sources of what is tagged [P], more in the README:
//   a  BMW's rider's manual of May 2020, technical data and launch control
//   b  BMW's data sheet and press text of 2018, as motorcyclespecs.co.za, moto-data.net and mcnews.com.au give them
//   c  Cycle News, Alan Cathcart on the launch in April 2019, after talking to BMW's engineers
//   d  mcnews.com.au, Steve Martin on the same occasion
//   e  MotoStatz, who timed one and quote its speed in every gear
//   f  K46, the engine before it: rods as sold for it, and its camshafts as measured by tuners (Urge Designs, s1000rrforum.com)
//   g  alpha Racing on Akrapovic's Evolution Line for the K67: layout, gains against stock, noise
// The crank lies across the bike and turns the way its wheels do. In here X points along it to the right, where the timing
// chain [P] and the clutch are, and Z to the rear. The cylinders lean ahead. BMW may well count them from the other end:
// here number 1 is on the right, next to the chain; the firing order reads the same either way.
inline EngineSpec bmwS1000RR() {
    EngineSpec s;
    s.machine = Machine::S1000rr;
    s.name = "BMW S 1000 RR";
    s.map = &kS1000rrMap;
    s.cylinders = 4; s.banks = 1; s.throws = 4; s.bankAngle = 0; s.lean = 32;             // [P c] a 180-degree crank, 32 degrees ahead
    const int order[4] = {1, 3, 4, 2};                                                    // [E] this, or its mirror image 1-2-4-3
    for (int k = 0; k < kMaxCyl; ++k) s.firingOrder[k] = k < 4 ? order[k] : 0;
    s.bore = 0.0800; s.stroke = 0.0497; s.compression = 13.3;                             // [P a]
    s.redline = 14300;                     // [E]
    s.fuelCut = 14600;                     // [P a]
    s.idleRpm = 1270;                      // [P a] give or take 50
    s.rodLength = 0.0990;                  // [D] 4 mm shorter [P c] than the 103 mm of the engine before it [P f]
    s.compHeight = 0.0255; s.borePitch = 0.0870;                                          // [E]
    s.wristDia = 0.0170; s.pinDia = 0.0340;                                               // [P f], [D] a 37 mm big end less its shells
    s.mainDia = 0.0360; s.rodWidth = 0.0190;                                              // [E]

    // [E] BMW says only what it saved: 1.8 kg at the crank, a tenth of each rod, which are of steel [P c]
    s.pistonMass = 0.198; s.wristMass = 0.046; s.rodMass = 0.300; s.rodSmallFrac = 0.30;
    s.inertiaCrank = 0.0078;
    s.inertiaFly = 0.0058;                 // primary gear, and gearbox shaft with the wet clutch at 1 / 1.652 of the speed
    s.inertiaDamper = 0.0014; s.inertiaFront = 0.0014;      // no damper as such: the alternator's rotor; camshafts and pumps
    s.crankStiff = 0.50e6; s.noseStiff = 0.35e6; s.flyStiff = 0.55e6;                     // [E]

    // [E] five main bearings and four big ends, wet sump, one double pump for water and oil. No balance shaft [P c]
    s.bearingDrag = 0.225; s.bearingFixed = 0.40; s.bearingRise = 0.32; s.windage = 2.4;
    s.waterDrag = 0.32; s.waterDragRise = 0.40; s.followerMu = 0.0070;                    // small levers with a diamond-like coating [P c]
    s.electrics = 290; s.fanPower = 120;                                                  // of the 450 W [P b] its alternator can give
    s.starterTorque = 60; s.startedRpm = 950; s.kickRpm = 950;                            // [E] 0.8 kW [P b]
    s.idleLate = 33;                       // [E] torque in reserve: a spark at its best at idle could not give any more when the revs sag
    s.oilPump = 3.8e-6; s.oilLeak = 8.5e-12; s.oilJets = 3.0e-7; s.oilGrade = 0.75; s.crankVacuum = 2e3;       // 5W-40 [P a]

    // --- ShiftCam: two lobes for every intake valve ------------------------------------------------------------------------
    // [P b] 33.5 and 27.2 mm, titanium, the intake valves hollow. Lift and duration of this engine's lobes were never published.
    // Those of the one before measured 9.8 and 8.2 mm, open for 238 and 224 degrees at 1.27 mm
    // [P f]; what came out here is 231 and 219, and 186 for the mild lobes
    s.intake = {0.0335, 0.0109, 298.0, 0.031, 31e3, 265.0, 0.881, 2.95, 0.0050};          // [F] lobe and flow, [E] masses and springs
    s.exhaust = {0.0272, 0.0087, 289.0, 0.031, 31e3, 265.0, 0.805, 2.95, 0.0045};         // likewise
    s.shiftCam = true;
    s.vtecRpm = 9000;                      // [P d]
    s.intakeLow = {0.0075, 250.0}; s.exhaustLow = {s.exhaust.lift, s.exhaust.duration};  // [F]; there is but one exhaust lobe
    s.intakeAngle = 11.2; s.exhaustAngle = 13.3;                                          // [E]
    s.inPhaseMin = s.inPhaseMax = 102.0; s.exPhaseMin = s.exPhaseMax = 109.5;             // [F] fixed

    // --- Intake: ram air from the nose, air box, a throttle for every cylinder with a funnel that is raised off it at high revs
    s.throttleDia = 0.0480;                // [P b]
    s.portLen = 0.1215; s.portDia = 0.0386;                                               // [F]
    s.trumpetLen = 0.108; s.hornLen = 0.0505; s.hornRise = 0.028;                         // [F], [F], [E]
    s.hornRpm = 9500;                      // [P c]
    s.trumpetDia = 0.0506;                 // [F]
    s.plenumVol = 0.0085; s.plenumLen = 0.340; s.airboxVol = 0.0022;                      // [E] behind and ahead of the filter
    s.snorkelLen = 0.40; s.snorkelDia = 0.0671; s.ramGain = 0.7;                          // [E], [F], [E] past the steering head on either side
    s.secondaryPortRpm = 0; s.tankGive = 0.4e-4; s.tankVoice = 0.6;                       // [E]

    // --- Exhaust: 4 into 2 into 1 [E], two catalysts, a power valve, a silencer under the engine and a small one at the end [P c]
    s.primaryDia = 0.0338; s.primaryLen = 0.460;                                          // [F]
    s.secondaryDia = 0.0514; s.secondaryLen = 0.2925;                                     // [F]
    s.collectorLen = 0.070; s.pipeDia = 0.0619; s.pipeLen = 0.0966;                       // [E], [F], [F]
    s.catStart = 0.136; s.catLen = 0.070; s.catDia = 0.0831;                              // [F], [E], [F] one in each secondary
    s.mufflerVol = 0.0082; s.mufflerWidth = 0.290; s.mufflerIn = 0.52; s.mufflerMid = 0.48;                 // [E] "huge", as Motorcycle.com has it
    s.throughLen = 0.115; s.throughHoles = 0.22; s.transferLen = 0.060; s.transferDia = 0.0400;             // [E]
    s.tips = 1; s.tipLen = 0.400; s.tipDia = 0.0624;                                      // [E], [E], [F] from the first silencer through the second
    s.mufStart = 0.165; s.mufLen = 0.205; s.mufVol = 0.0021; s.subHoles = 0.30; s.subPacking = 900.0;       // [E] that second one
    s.exhaustValveRpm = 7000;              // [E]
    s.openTips = 1; s.openTailLen = 0.445; // [E]
    // A full racing system as Akrapovic makes one: 4 into 2 into 1, no catalysts, one silencer on the right [P g]. It keeps the
    // stock header here, and the rest is [E]
    s.race = {0, 1, 0, 0.575, 0.0619, 0.255, 0.300, 0.0036};
    s.subLen = 0; s.subVol = 0; s.airPump = 0;

    // --- Cooling and oil ----------------------------------------------------------------------------------------------------
    s.radiators = 1; s.radWidth = 0.400; s.radHeight = 0.280; s.radDepth = 0.036;         // [E]
    s.radWater = 0.7e-3; s.ramShare = 0.30; s.waterPump = 1.9e-3; s.hoseVol = 0.25e-3;    // [E]
    s.coolantVol = 0.0029; s.coolantAir = 0.35e-3; s.thermostatOpen = 354.15; s.thermostatFull = 367.15;    // [E]
    s.oilVol = 0.0040;                     // [P a]
    s.oilFlowRef = 6.0e-4; s.oilCoolMin = 10.0; s.oilCoolMax = 330.0; s.oilWater = 160.0; // [E]

    // --- Motorcycle -----------------------------------------------------------------------------------------------------
    s.mass = 197.0 + 80.0;                 // [P a] kerb + rider
    s.cd = s.cdWing = 0.56; s.frontal = 0.62;               // [E] as the Ducati, with the rider down behind the screen
    s.tyreRadius = 0.3257;                 // [D] from the speeds in every gear [e]
    const double gears[6] = {45.0 / 17, 46.0 / 22, 38.0 / 22, 33.0 / 22, 34.0 / 25, 29.0 / 23};             // [P a], and they fit [e]
    for (int k = 0; k < 6; ++k) s.gears[k] = gears[k];
    s.primaryGear = 76.0 / 46; s.finalDrive = 45.0 / 17;    // [P a]
    s.rearWeight = 0.50; s.wheelbase = 1.441; s.cgHeight = 0.64;                          // [D] 46.2 % [P c] without the rider; [P b]; [E]
    s.wheelies = true;
    s.downforce = 0.0; s.drivenBrake = 0.08;                                              // [E]
    s.tyreGrip = 1.45;                     // [E]
    s.wheelInertia = 0.32; s.gearInertia = 0.0012; s.driveline = 0.93; s.clutchTorque = 240;                // [E]; the model counts two wheels
    s.shiftTime = 0.070;                   // [E] with the quick-shifter
    s.launchRpm = 9000;                    // [P a]
    s.kickdownRpm = 8500; s.strollUp = 4600; s.strollDown = 2600;                         // [E]
    s.quickest = 60000; s.jitter = 5.0;    // [E] a crank as light as this one
    s.biteRpm = 2200; s.biteRise = 6000; s.gripRpm = 2800; s.dragRpm = 1650; s.deft = true;              // [E]

    // --- The engine is part of the frame [P c] -------------------------------------------------------------------------------
    s.mountMass = 92;                                                                     // [E]
    const double I[3] = {2.3, 3.8, 3.4}, k[3] = {1.8e6, 2.6e6, 1.8e6}, twist[3] = {9e4, 1.4e5, 1.4e5};      // [E]
    for (int j = 0; j < 3; ++j) { s.mountInertia[j] = I[j]; s.mountStiff[j] = k[j]; s.mountTwist[j] = twist[j]; }
    s.blockVoice = 1.6;                    // [E] a thin fairing around it
    s.fuelRON = 98.0;                      // [P a]
    s.knockLimited = true;                 // [D] 13.3 to 1
    return s;
}

// Published figures of the S 1000 RR, for validation only
struct S1000rrData {
    static constexpr double powerKW = 152.0, powerRpm = 13500.0, torqueNm = 113.0, torqueRpm = 11000.0;          // (a)
    static constexpr double broadNm = 100.0, broadLo = 5500.0, broadHi = 14500.0;                                // (b) at least so much from here to there
    // Cycle World's dynamometer, August 2019: 182.65 hp at 13,580 rpm and 77.06 lb-ft at 11,040 at the rear wheel
    static constexpr double wheelKW = 136.2, wheelRpm = 13580.0, wheelNm = 104.5, wheelNmRpm = 11040.0;
    static constexpr double wheelShare = wheelKW / powerKW;                                                       // [D]
    static constexpr double to200 = 6.55, quarter = 10.12, topSpeed = 317.7;                                      // (e) s, s, km/h with the 299 km/h limiter removed
};

// Cosworth CA2006, the 2.4-litre V8 of the 2006 season, in the only car that raced it: the Williams FW28. The first Formula One engine
// to turn 20,000 rpm on the track. Sources of what is tagged [P], more in the README:
//   a  Derek Taulbut, "Grand Prix Engine Development", note 108 on this engine, as a search engine quotes it
//   b  Race Engine Technology's dossier by Ian Bamsey, as F1technical, Yahoo and forums quote it: valves, firing order, loads at 20,000 rpm
//   c  FIA, 2006 Formula One Technical Regulations: what every engine of that year had to be
//   d  Modatek, who sell parts of the CA2010, the same engine held to 18,000 rpm: weighed piston and rod, trumpets; and who compare it with the DFV
//   e  Cosworth's press releases for the CA2006 and the CA2010
//   f  posters at F1technical on such engines: cam timing, pressure of the gas under the valves' pistons
//   g  MotoIQ, who photographed a 2006 engine: headers in three steps, one short pipe behind them
//   h  Auto123, after a Renault technician: starting and idling a V8 of these rules
//   i  Williams on the FW28's launch, and the 2006 car data that Wikipedia and others quote
// Laid out like the LFA: X points forward along the crank to the gears that drive the camshafts, Z to the right.
inline EngineSpec cosworthCA2006() {
    EngineSpec s;
    s.machine = Machine::Ca2006;
    s.name = "Cosworth CA2006";
    s.map = &kCa2006Map;
    // Flat crank, two rods to a pin. Cosworth fires it 1-5-2-6-4-8-3-7 [P b], counting down the right bank first. Here odd cylinders are
    // the right bank's, as in the LFA: that makes 1-2-3-4-7-8-5-6, each bank firing 1-2-4-3 and the left one 90 degrees behind
    s.cylinders = 8; s.banks = 2; s.throws = 4; s.bankAngle = 90;                         // [P c]
    const int order[8] = {1, 2, 3, 4, 7, 8, 5, 6};
    for (int k = 0; k < kMaxCyl; ++k) s.firingOrder[k] = k < 8 ? order[k] : 0;
    s.bore = 0.0980; s.stroke = 0.03975; s.compression = 13.3;                            // [P a]
    s.redline = 19250;                     // [P a] where its power peaks
    s.fuelCut = 20000;                     // [P b, d] in qualifying
    s.idleRpm = 4000;                      // [P h] 3,000 to 4,000
    s.rodLength = 0.10216;                 // [P a] 2.570 strokes, and with it the piston's 10,616 g at 20,000 rpm [b] come out to the last digit
    s.compHeight = 0.0230;                 // [E] of the piston's 40 mm [P d]
    s.borePitch = 0.1065;                  // [P c]
    s.wristDia = 0.0180; s.pinDia = 0.0360; s.mainDia = 0.0440; s.rodWidth = 0.0185;      // [E]

    // 227 g and 280 g on the scales [P d], a ring of 6 g and bolts of 30 g [E]. The pin [D]: what is left of the 5,937 kg that one piston and
    // its rod pull at the crank with at 20,000 rpm [P b]
    s.pistonMass = 0.233; s.wristMass = 0.052; s.rodMass = 0.310; s.rodSmallFrac = 0.28;
    s.inertiaCrank = 0.0090;               // [D] from the size of its journals and of counterweights that have to pass 58 mm above the floor [P c]
    s.inertiaFly = 0.0025;                 // [E] no flywheel: a carbon clutch the size of a hand and the shaft behind it
    s.inertiaDamper = 0.0006; s.inertiaFront = 0.0016;                                    // [E] timing gears, camshafts, pumps
    s.crankStiff = 0.60e6; s.noseStiff = 0.40e6; s.flyStiff = 0.50e6;                     // [E]

    // [E] five main and eight rod bearings on thin oil, a sump sucked empty, water and oil pumps along the crankcase
    s.bearingDrag = 0.80; s.bearingFixed = 0.60; s.bearingRise = 0.80; s.windage = 4.4;
    s.waterDrag = 0.50; s.waterDragRise = 0.85; s.followerMu = 0.0065;
    s.electrics = 1200; s.fanPower = 0;    // [E] with the hydraulic pump; what blows at the radiators while it stands is plugged in elsewhere
    s.starterTorque = 170; s.starterFree = 700; s.selfRpm = 1100; s.startedRpm = 1900; s.kickRpm = 1500;       // [E] turned from outside [P c], some 400 to 500 rpm [f]
    s.idleLate = 35;                       // [E]
    s.oilPump = 4.6e-6; s.oilLeak = 1.3e-11; s.oilJets = 7.5e-7; s.oilGrade = 0.50; s.crankVacuum = 20e3;

    // --- Pneumatic valve gear ------------------------------------------------------------------------------------------------
    // [P a] 41.3 mm, lifted 16 mm; [P b] 35 mm, how far that is lifted is [E]; both of titanium or steel [c]. The gas: some 10 bar with the valve shut
    // and 20 with it open [f]; here 11 and 23, under pistons of 30 mm [E], or the valves would float before 20,000 rpm
    s.intake = {0.0413, 0.0160, 310.0, 0.036, 0.0, 780.0, 0.860, 2.95, 0.0055};           // [F] duration and flow, [E] mass
    s.exhaust = {0.0350, 0.0140, 313.0, 0.032, 0.0, 720.0, 0.805, 2.95, 0.0055};
    s.gasSpring = 0.0410;                  // [D] from those two pressures
    s.camStiff = 3.6e7; s.camDamp = 440.0; // [E] short, stiff levers: any softer, and it would ring in step with its own lobes
    s.intakeAngle = 9.0; s.exhaustAngle = 9.0;                                            // [P a] 18 degrees between them, and 3 more along the crank
    // [F] not quite the 118 to 123 of [f]; fixed [P c]. Closer together they would pull harder, but at dead centre they hold both pairs of
    // valves some 3 mm open already, and 13.3 to 1 leaves hardly more than that between piston and head
    s.inPhaseMin = s.inPhaseMax = 113.0; s.exPhaseMin = s.exPhaseMax = 113.0;

    // --- Intake: one mouth above the driver's head, a filter, the air box, a carbon trumpet and a throttle for every cylinder ----
    s.throttleDia = 0.0556;                // [F]
    s.portLen = 0.0980; s.portDia = 0.0490; s.trumpetLen = 0.0555; s.trumpetDia = 0.0685; // [F]
    s.plenumVol = 0.0160; s.plenumLen = 0.460; s.airboxVol = 0.0090;                      // [E] below and above the filter
    s.snorkelLen = 0.42; s.snorkelDia = 0.1450; s.ductDia = 0.1900; s.ramGain = 0.85;     // [E] the mouth, which widens inwards
    s.secondaryPortRpm = 0; s.tankGive = 0.6e-4; s.tankVoice = 0.6;                       // [E]

    // --- Exhaust: four into one on either side, and out -----------------------------------------------------------------------
    s.primaryLen = 0.505; s.exPortLen = 0.060;                                            // [F], [E]
    s.primaryDia = 0.0406; s.primaryDia2 = 0.0444; s.primaryDia3 = 0.0482;                // [P g] three steps, [F] their size
    s.collectorLen = 0.110; s.pipeDia = 0.0780; s.pipeLen = 0.150;                        // [E], [F]
    s.tips = 2; s.tipLen = 0.130; s.tipDia = 0.0780;                                      // [P g] "super short", [F]
    s.bare = true;
    s.catLen = 0; s.catStart = 0; s.subLen = 0; s.subVol = 0; s.throughLen = 0; s.mufflerVol = 0; s.airPump = 0; s.exhaustValveRpm = 0;

    // --- Cooling and oil: a radiator in either side pod, no thermostat; dry sump, its tank of carbon ahead of the engine [P g] ----
    s.radiators = 2; s.radWidth = 0.460; s.radHeight = 0.360; s.radDepth = 0.045;         // [E]
    s.radWater = 1.1e-3; s.ramShare = 0.16; s.waterPump = 2.3e-3; s.hoseVol = 0.70e-3;    // [E]
    s.coolantVol = 0.0070; s.coolantAir = 0.6e-3; s.thermostatOpen = 333.15; s.thermostatFull = 345.15;     // [E]
    s.capPressure = 375e3;                 // [P c] the most that is allowed
    s.fanOn = 386.0;                       // [E] the garage's blowers, there being no fans on the car: when it stands and gets too hot
    s.oilVol = 0.0060; s.oilFlowRef = 1.2e-3; s.oilCoolMin = 40.0; s.oilCoolMax = 1150.0; s.oilWater = 420.0;       // [E]

    // --- Vehicle: Williams FW28 ------------------------------------------------------------------------------------------------
    s.mass = 605.0;                        // [P c] with the driver
    s.cd = s.cdWing = 0.78; s.frontal = 1.30;                                             // [E] together 1.0 m^2, wings for a fast track
    s.tyreRadius = 0.327;                  // [D] 660 mm across at most [P c], a little less under load
    const double gears[7] = {35.0 / 12, 34.0 / 15, 32.0 / 17, 30.0 / 19, 29.0 / 21, 28.0 / 23, 27.0 / 25};  // [E] seven of them [P i]
    for (int k = 0; k < 7; ++k) s.gears[k] = gears[k];
    s.gearCount = 7; s.primaryGear = 1.0; s.finalDrive = 27.0 / 13 * 41.0 / 13;           // [E] bevel gears and one more pair
    s.rearWeight = 0.545; s.wheelbase = 3.10; s.cgHeight = 0.28;                          // [E]
    s.downforce = 1.45; s.drivenBrake = 0.42;                                             // [E] on the rear wheels: two tonnes in all at 300 km/h
    s.tyreGrip = 1.90;                     // [E]
    s.wheelInertia = 1.05; s.gearInertia = 0.0012; s.driveline = 0.94; s.clutchTorque = 700;                // [E]
    s.shiftTime = 0.030; s.seamless = true; s.antiStall = 3600;                           // [E], [P i], [E]
    s.launchRpm = 11500; s.kickdownRpm = 13200; s.strollUp = 9500; s.strollDown = 6500;   // [E]
    s.quickest = 200000; s.jitter = 6.0; s.cutLead = -0.0015;                             // [E] next to no flywheel
    s.biteRpm = 5500; s.biteRise = 6500; s.gripRpm = 7500; s.dragRpm = 4600;              // [E]

    // --- Bolted between chassis and gearbox, which it carries: no rubber anywhere ---------------------------------------------------
    s.mountMass = 160;                                                                    // [E]
    const double I[3] = {3.2, 9.0, 8.5}, k[3] = {2.2e7, 2.8e7, 2.0e7}, twist[3] = {6e5, 1.6e6, 1.6e6};      // [E]
    for (int j = 0; j < 3; ++j) { s.mountInertia[j] = I[j]; s.mountStiff[j] = k[j]; s.mountTwist[j] = twist[j]; }
    s.blockVoice = 2.0;                    // [E] gears, and nothing around it but carbon
    s.injector = 0.022;                    // [E] at 100 bar [P e]
    s.overhead = true; s.sprayWarmth = -0.20;                                             // [P d]; [E] three quarters of its heat come out of the air
    s.fuelRON = 102.0;                     // [P c] the most that is allowed
    s.tumble = 1.45;                       // [D] a flat chamber 98 mm across burns in time only so: the spark then is some 50 degrees early, as [f] has it
    return s;
}

// Published figures of the CA2006, for validation only
struct Ca2006Data {
    static constexpr double bhp = 745.7, lbft = 1.3558;                                                           // W, N m
    static constexpr double powerKW = 755.0 * bhp * 1e-3, powerRpm = 19250.0, torqueNm = 214.4 * lbft, torqueRpm = 17000.0;      // (a)
    static constexpr double bmep = 14.63e5;                                                                       // (a) Pa, at peak power
    static constexpr double pistonG = 10616.0, pinLoad = 5937.0;                                                  // (b) g and kg at 20,000 rpm
    static constexpr double pull = 2500.0, pullG = 8600.0;                                                        // (e) "about 2.5 tons" on the rod, at 18,000 rpm
    // Renault R26 of the same season, as quoted: to 100, 200 and 300 km/h
    static constexpr double to100 = 1.7, to200 = 3.8, to300 = 8.6;                                                // (i) s
};

inline const ExhaustMatch& matchOf(Machine m, ExhaustFit f) { return (m == Machine::Miata ? kMiataMatch : m == Machine::V4r ? kV4rMatch : m == Machine::S1000rr ? kS1000rrMatch : kLfaMatch)[int(f)]; }

inline void EngineSpec::breatheAs(const EngineSpec& o) {
    exhaustFit = o.exhaustFit; match = o.match;
    primaryLen = o.primaryLen; primaryDia = o.primaryDia; primaryDia2 = o.primaryDia2; secondaryLen = o.secondaryLen; secondaryDia = o.secondaryDia;
    vtecRpm = o.vtecRpm; hornRpm = o.hornRpm;
}

// Only ever goes from the headers and map it was sold with to others: keep the original to go back
inline EngineSpec EngineSpec::fitted(ExhaustFit f, bool matched) const {
    EngineSpec s = *this;
    if (bare) return s;
    s.exhaustFit = f;
    if (!matched) return s;
    const ExhaustMatch& m = matchOf(machine, f);
    s.match = &m;
    s.primaryLen = m.primaryLen; s.primaryDia = m.primaryDia; s.primaryDia2 = m.primaryDia2;
    s.secondaryLen = m.secondaryLen; s.secondaryDia = m.secondaryDia;
    s.vtecRpm = m.vtecRpm; s.hornRpm = m.hornRpm;
    return s;
}

inline EngineSpec specOf(Machine m) { return m == Machine::Miata ? miataK24() : m == Machine::V4r ? panigaleV4R() : m == Machine::S1000rr ? bmwS1000RR() : m == Machine::Ca2006 ? cosworthCA2006() : EngineSpec{}; }

// What is known about the Miata's results, for validation only. Only the power at the wheels was published for this very car.
struct MiataData {
    static constexpr double wheelHp = 223.0, wheelLbft = 178.0;       // on a dynamometer, after tuning (a)
    // KPower see 220 to 230 hp and 180 lb-ft or more with these parts (b). For a K24 with Honda's camshafts in an S2000, NASA Speed
    // News gives the speeds as well: 227 hp at about 7,000 rpm and 180 lb-ft at 5,300
    static constexpr double powerRpm = 7000.0, torqueRpm = 5300.0;
    static constexpr double wheelShare = 0.88;             // [E] of the power at the crank: gearbox, one hypoid axle, tyres on the rollers
    static constexpr double hp = 745.7, lbft = 1.3558;     // W, N m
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

// Four into two: cylinders that fire half a cycle apart share a secondary, so that neither blows into the other's open valves.
// In line that is the outer pair and the inner one, on the Ducati each bank's
inline int secondaryOf(const EngineSpec& s, int i) { return s.banks > 1 ? i % s.banks : i == 0 || i == 3 ? 0 : 1; }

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
    return (c.fireIndex / s.banks) * (s.pinGap > 0 ? s.pinGap : 720.0 / s.throws) * kDeg + (c.bank ? s.bankAngle * kDeg : 0.0);
}

// Crank pin angle of throw t, measured from vertical in the direction of rotation, at theta = 0.
inline double pinAngle0(const EngineSpec& s, int t) {
    return (s.lean - 0.5 * s.bankAngle) * kDeg - fireAngle(s, s.banks * t);
}

}  // namespace v10
