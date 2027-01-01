#pragma once
#include <memory>
#include <span>
#include <vector>
#include "cylinder.h"
#include "ecu.h"
#include "gasnet.h"
#include "thermal.h"
#include "vehicle.h"

namespace v10 {

enum class LoadMode { Neutral, DynoHold, DynoSweep, Road };

struct Controls {
    bool ignition = false, starter = false;
    double pedal = 0, brake = 0, clutch = 0;      // clutch: 1 = pedal pressed
    LoadMode mode = LoadMode::Neutral;
    double dynoRpm = 3000;
    double sweepFrom = 1500, sweepTo = 9400, sweepRate = 500;    // rpm, rpm/s
    double wind = -1;                 // air speed over the coolers, m/s; negative = follow the load
    double Tamb = 298.15, pAmb = 101325;
    double thermalRate = 1;           // speeds up heat soak only; gas dynamics always run at true rate
    double lambda = 0;                // 0 = ECU map
    double sparkTrim = 0;             // degrees added to the map
    double inPhase = 0, exPhase = 0;  // lobe-centre overrides, 0 = ECU map
    int exhaustFlap = -1;             // -1 = ECU, 0 closed, 1 open
    int fans = -1;                    // -1 = ECU, 0 off, 1 full
    double limiter = 0;               // rpm, 0 = spec
    double throttleHold = -1;         // plate opening forced by a calibration tool, -1 = off
    bool autoShift = true;
    bool manualClutch = false;        // nobody but the driver keeps the engine from stalling
    bool cylOff[kMaxCyl]{};           // individual ignition cut, for misfire experiments
};

// Rigid-body motion of the powertrain on its rubber mounts.
struct MountMotion { double pos[3]{}, vel[3]{}, rot[3]{}, rate[3]{}; double force[3]{}, moment[3]{}; };

// Instantaneous sound sources handed to the acoustics module.
struct SourceFrame {
    float tipQ[kMaxTips]{};   // m^3/s leaving each tailpipe
    float tipU[kMaxTips]{};   // m/s
    float snorkQ[2]{};        // m^3/s entering each air cleaner side
    float plenumP = 0;        // Pa, relative to ambient
    float throttleU = 0;      // mean speed through the plates, for the induction hiss
    float combustion = 0;     // Pa/s-weighted cylinder pressure excitation
    float mechanical = 0;     // N s impacts: valve seating and piston slap
    float knock = 0;
    float fan = 0, fanPhase = 0;
    float pump = 0;
};

struct Metrics {              // averaged over the last complete 720-degree cycle
    double rpm = 0, torque = 0, powerKW = 0, bmep = 0, imep = 0, pmep = 0, fmep = 0;
    double airflow = 0, fuelflow = 0, ve = 0, lambda = 1, bsfc = 0, egt = 300, pMax = 0, ca50 = 0;
    double qCool = 0, qExhaust = 0, qFuel = 0, qOil = 0, spread = 0;
    double loadTorque = 0;
};

struct DynoPoint { float rpm, torque, power, ve, bsfc, egt; };

class Engine {
public:
    explicit Engine(const EngineSpec& s, double rate = 48000.0);
    void reset(bool warm);
    // Carries on from an engine of the same specification that runs at another rate or breathes out through another exhaust
    void adopt(const Engine& o);
    void step();
    void run(double seconds) { for (long n = long(seconds / dt); n > 0; --n) step(); }

    Controls ctl;
    EngineSpec spec;
    CombustionModel comb;
    GasNet net;
    Cylinder cyl[kMaxCyl];
    std::span<Cylinder> cylinders() { return {cyl, size_t(spec.cylinders)}; }          // those the engine has
    std::span<const Cylinder> cylinders() const { return {cyl, size_t(spec.cylinders)}; }
    Ecu ecu;
    ThermalSystem thermal;
    Vehicle car;
    SliderCrank kin;
    MountMotion mount;
    Metrics metrics;
    SourceFrame src;
    Rng rng;

    double dt, rate, time = 0;
    double theta = 0;                    // flywheel-referenced crank angle, rad, unwrapped
    double unfinished = 0;               // s: what is left of a step that is done in parts while its cylinders are being worked out
    double omega = 0;                    // mean crank speed, rad/s
    double rpm() const { return omega / kRpm; }
    // Torsional chain: damper ring, front hub, the throws, flywheel (spec.fly()).
    static constexpr int kMass = kMaxThrows + 3;
    double th[kMass]{}, om[kMass]{}, J[kMass]{};
    double loadTorque = 0, frictionTorque = 0, gasTorque = 0, starterTorque = 0;
    double oilPressure = 0, oilFlow = 0, crankcase = 101325;
    double film[kMaxCyl]{}, inject[kMaxCyl]{};   // port wall film and fuel still to be injected, kg
    double exhO2[2]{}, catT[2]{300, 300}, airPumpFlow = 0;
    double bearing[kMaxCyl][2]{};          // rod bearing load in the crank frame, N
    double sideForce[kMaxCyl]{};
    double windNow = 0;
    bool sweepDone = false;
    double sweepRpm = 0;
    std::vector<DynoPoint> dyno;
    double maxCfl = 0;
    int substeps = 1;

    // No two cylinders are quite alike: small differences that stay with each one for the life of the engine
    struct Deviation { double fuel = 0, burn = 0, inCam = 0, exCam = 0; } dev[kMaxCyl];      // shares; crank radians

    // Pipe indices; -1 is a pipe this engine does not have. With a single throttle iClean[0] is the space inside the filter
    // element, iDuct[0] the pipe to the throttle and iDuct[1] the neck behind it; iSub is the resonator, iMufA the muffler.
    // The motorcycles have a raised horn iHorn on every trumpet; their iExh[0] is the common pipe behind the two secondaries,
    // and of the silencer's three chambers they have the first two. On the BMW iMufR is a silencer of its own around the tailpipe.
    // With the racing exhaust iCan are its silencers, one for each outlet, and the Ducati's iTubeA[0] leads up to where its pipe forks.
    // The Formula One engine has a single iSnork[0] and iDirty[0], and iExh are its two collectors
    int iHorn[kMaxCyl];
    int iPort[kMaxCyl], iTrumpet[kMaxCyl], iPrimary[kMaxCyl], iPlenum = -1, iDuct[2] = {-1, -1}, iDirty[2] = {-1, -1}, iClean[2] = {-1, -1}, iSnork[2] = {-1, -1}, iSnork2[2] = {-1, -1};
    int iSecondary[2] = {-1, -1}, iExh[2] = {-1, -1}, iSub = -1, iMufA = -1, iMufB = -1, iMufR = -1, iTubeA[2] = {-1, -1}, iTubeB[2] = {-1, -1}, iTip[kMaxTips] = {-1, -1, -1}, iCan[2] = {-1, -1};
    int plenumCell[kMaxCyl];
    double catalystAt() const { return std::min(spec.catStart, spec.secondaryLen - spec.catLen - 0.060); }      // the motorcycles', along each secondary
    std::vector<int> exhaustPath(int c) const;     // the pipes that cylinder c's exhaust passes on its way out, tailpipe not included
    // Exhaust-side wall model, one entry per gas cell
    std::vector<int> wallCells;
    std::vector<float> wallC, wallExt, wallCond;   // J/K, m^2, W/K to the next cell

    double inCamAngle(int c) const;                // crank angle from the lobe centre
    double exCamAngle(int c) const;
    double inertia() const;
    double sampleT(int cell) const { return net.p[cell] / (kRgas * net.r[cell]); }

    // Crank-resolved traces for the indicator diagrams, one bin per crank degree of each cylinder's own cycle
    static constexpr int kBins = 720;
    float traceP[kMaxCyl][kBins]{}, traceTorque[kBins]{}, tracePortIn[kMaxCyl][kBins]{}, tracePortEx[kMaxCyl][kBins]{};

private:
    // A dyno sweep follows the metal's steady temperature at every speed, as a point-by-point test does: cooler pipes
    // would shift the tuning.
    double heatRate() const { return ctl.mode == LoadMode::DynoSweep ? std::max(ctl.thermalRate, 25.0) : ctl.thermalRate; }
    int add(const char* name, PipeKind k, int bank, int idx, double L, std::vector<AreaKnot> area, double dx, double g, double T, double f, double heat);
    int addCan(const char* name, int k);
    void addTip(int k);
    void build();
    void buildLfa();
    void buildMiata();
    void buildBike();
    void buildFormula();
    void coupleLfa();
    void coupleMiata();
    void coupleBike();
    void coupleFormula();
    void brick(int pipe, double from);             // the catalyst in this pipe
    void wrap(int pipe, int can, double from, double len, double holes, double dia);      // a can full of packing around it
    void gasStep(float h);
    void airLfa(float h);                          // from the open air to the plenum
    void airMiata(float h);
    void airRam(float h);                          // likewise: the motorcycles' two ducts, or the one mouth of the Formula One car
    void exhaustLfa(float h);                      // from the primaries to the open air; the Formula One engine's as well
    void exhaustMiata(float h);
    void exhaustBike(float h);
    CamProfile lobe(const Cylinder& c, bool exhaust) const;      // the one that works the valves now
    void crankStep(double h);
    void cylinderStep(Cylinder& c, const EndFlow& in, const EndFlow& ex, double h);
    void slowStep(double h);
    void wallStep(double h);
    void mountStep(double h);
    void cycleEnd();
    double loadFrom(double h);
    EndFlow fIn_[kMaxCyl], fEx_[kMaxCyl];
    struct Coupling { int a, b; float area, loss, len; float m; };
    std::vector<Coupling> perf_, filter_, through_;      // sub muffler holes (or those in the pipe through a packed can), air filters, holes inside the main silencer
    float packing() const { return float(spec.raceExhaust() ? spec.race.packing : spec.subPacking); }      // how it resists the flow through those holes
    int across(int pipe, double x) const;                // cell of a transverse chamber, x metres right of its middle
    std::vector<int> chambers_;                          // volumes closed at both ends: pipes meet them through their walls
    std::vector<int> silencers_;                         // pipes and chambers that one exhaust or another does without
    std::vector<int> unused_;                            // of those that are no chambers, the ones this exhaust does without: closed at both ends
    float radTip_[kMaxTips]{}, radSn_[2]{}, radSn2_[2]{}, tankMean_ = 101325.0f;
    double k_[kMass - 1]{}, c_[kMass - 1]{};
    int slowCount_ = 0;
    double plate_ = 0, plateSpeed_ = 0;      // the Miata's one throttle, gliding from one ECU step to the next, and how fast
    double girth_ = 1;                       // the bore against the one this machine was sold with: rings and skirt rub in proportion
    double mountW_ = 0, mountAlpha_ = 0;     // crank speed at the last mount step, rad/s, and its smoothed rate of change
    double friction_[kMaxCyl]{}, fricPistonE_ = 0, fricOilE_ = 0, pistonP_ = 0, oilP_ = 0;
    double dynoI_ = 0;
    // 720-degree accumulators
    double accT_ = 0, accL_ = 0, accF_ = 0, accAngle_ = 0, accTime_ = 0, accAir_ = 0, accFuel_ = 0, accExH_ = 0, accExM_ = 0, om0_ = 0, accWall_ = 0;
    double qPortE_[kMaxCyl]{};
    double muBearing_ = 0.01, muLiner_[kMaxCyl]{};
    double valveFriction_ = 0;
    double lastP_[kMaxCyl]{};
    double sweepSettle_ = 0;
    double clutchFoot_ = 0;                              // s until the automatic may choose gears after the driver used the clutch
    struct TracePoint { double deg = 0; float p = 0, in = 0, ex = 0, torque = 0; } last_[kMaxCyl];
    friend struct Ecu;
};

}  // namespace v10
