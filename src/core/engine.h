#pragma once
#include <memory>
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
    bool cylOff[kCyl]{};              // individual ignition cut, for misfire experiments
};

// Rigid-body motion of the powertrain on its rubber mounts.
struct MountMotion { double pos[3]{}, vel[3]{}, rot[3]{}, rate[3]{}; double force[3]{}, moment[3]{}; };

// Instantaneous sound sources handed to the acoustics module.
struct SourceFrame {
    float tipQ[kTips]{};      // m^3/s leaving each tailpipe
    float tipU[kTips]{};      // m/s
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
    // Carries on from an engine of the same specification that runs at another rate or breathes out through the other exhaust
    void adopt(const Engine& o);
    void step();
    void run(double seconds) { for (long n = long(seconds / dt); n > 0; --n) step(); }

    Controls ctl;
    EngineSpec spec;
    CombustionModel comb;
    GasNet net;
    Cylinder cyl[kCyl];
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
    double omega = 0;                    // mean crank speed, rad/s
    double rpm() const { return omega / kRpm; }
    // Torsional chain: damper ring, front hub, five throws, flywheel.
    static constexpr int kMass = 8;
    double th[kMass]{}, om[kMass]{}, J[kMass]{};
    double loadTorque = 0, frictionTorque = 0, gasTorque = 0, starterTorque = 0;
    double oilPressure = 0, oilFlow = 0, crankcase = 101325;
    double film[kCyl]{}, inject[kCyl]{};   // port wall film and fuel still to be injected, kg
    double exhO2[2]{}, catT[2]{300, 300}, airPumpFlow = 0;
    double bearing[kCyl][2]{};             // rod bearing load in the crank frame, N
    double sideForce[kCyl]{};
    double windNow = 0;
    bool sweepDone = false;
    double sweepRpm = 0;
    std::vector<DynoPoint> dyno;
    double maxCfl = 0;
    int substeps = 1;

    // No two cylinders are quite alike: small differences that stay with each one for the life of the engine
    struct Deviation { double fuel = 0, burn = 0, inCam = 0, exCam = 0; } dev[kCyl];      // shares; crank radians

    // Pipe indices
    int iPort[kCyl], iTrumpet[kCyl], iPrimary[kCyl], iPlenum, iDuct[2], iDirty[2], iClean[2], iSnork[2], iSnork2[2];
    int iExh[2], iSub, iMufA, iMufB, iMufR, iTubeA[2], iTubeB[2], iTip[kTips];
    int plenumCell[kCyl];
    // Exhaust-side wall model, one entry per gas cell
    std::vector<int> wallCells;
    std::vector<float> wallC, wallExt, wallCond;   // J/K, m^2, W/K to the next cell

    double inCamAngle(int c) const;                // crank angle from the lobe centre
    double exCamAngle(int c) const;
    double inertia() const;
    double sampleT(int cell) const { return net.p[cell] / (kRgas * net.r[cell]); }

    // Crank-resolved traces for the indicator diagrams, one bin per crank degree of each cylinder's own cycle
    static constexpr int kBins = 720;
    float traceP[kCyl][kBins]{}, traceTorque[kBins]{}, tracePortIn[kCyl][kBins]{}, tracePortEx[kCyl][kBins]{};

private:
    // A dyno sweep follows the metal's steady temperature at every speed, as a point-by-point test does: cooler pipes
    // would shift the tuning.
    double heatRate() const { return ctl.mode == LoadMode::DynoSweep ? std::max(ctl.thermalRate, 25.0) : ctl.thermalRate; }
    void build();
    void gasStep(float h);
    void crankStep(double h);
    void cylinderStep(Cylinder& c, const EndFlow& in, const EndFlow& ex, double h);
    void slowStep(double h);
    void wallStep(double h);
    void mountStep(double h);
    void cycleEnd();
    double loadFrom(double h);
    EndFlow fIn_[kCyl], fEx_[kCyl];
    struct Coupling { int a, b; float area, loss, len; float m; };
    std::vector<Coupling> perf_, filter_, through_;      // sub muffler holes, air filters, holes inside the main silencer
    int across(int pipe, double x) const;                // cell of a transverse chamber, x metres right of its middle
    std::vector<int> silencers_;                         // pipes and chambers that a straight-piped car does without
    float radTip_[kTips]{}, radSn_[2]{}, radSn2_[2]{}, tankMean_ = 101325.0f;
    double k_[kMass - 1]{}, c_[kMass - 1]{};
    int slowCount_ = 0;
    double friction_[kCyl]{}, fricPistonE_ = 0, fricOilE_ = 0, pistonP_ = 0, oilP_ = 0;
    double dynoI_ = 0;
    // 720-degree accumulators
    double accT_ = 0, accL_ = 0, accF_ = 0, accAngle_ = 0, accTime_ = 0, accAir_ = 0, accFuel_ = 0, accExH_ = 0, accExM_ = 0, om0_ = 0, accWall_ = 0;
    double qPortE_[kCyl]{};
    double muBearing_ = 0.01, muLiner_[kCyl]{};
    double valveFriction_ = 0;
    double lastP_[kCyl]{};
    double sweepSettle_ = 0;
    double clutchFoot_ = 0;                              // s until the automatic may choose gears after the driver used the clutch
    struct TracePoint { double deg = 0; float p = 0, in = 0, ex = 0, torque = 0; } last_[kCyl];
    friend struct Ecu;
};

}  // namespace v10
