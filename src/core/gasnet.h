#pragma once
#include <string>
#include <vector>
#include "util.h"

// One-dimensional unsteady compressible flow in a network of pipes and chambers.
//
// Solves the quasi-1D Euler equations with wall friction, wall heat transfer, area change and two
// transported species (burned products, fuel) using a MUSCL-Hancock scheme (second order in space
// and time, monotonized-central limiter) with HLLC fluxes. Every pipe lives in one structure of
// arrays, separated by ghost cells, so each sweep is a single vectorisable loop.
namespace v10 {

constexpr float kRgas = 287.0f;

enum class PipeKind : uint8_t { Snorkel, Airbox, Duct, Plenum, Trumpet, Port, Primary, Exhaust, SubMuffler, Muffler, Inner, Tip, Test };

struct AreaKnot { double x, area; };

struct PipeDef {
    std::string name;
    PipeKind kind = PipeKind::Test;
    int bank = -1, index = -1;
    double length = 1.0;
    std::vector<AreaKnot> area;   // piecewise linear in diameter
    double dx = 0.02;             // target cell size
    double gamma = 1.4;
    double T = 298.15, Twall = 298.15;
    double friction = 0.006;      // Fanning friction factor
    double heat = 1.0;            // multiplier on Reynolds-analogy heat transfer
};

struct Pipe {
    PipeDef def;
    int o = 0, n = 0;             // first cell and number of cells
    float dx = 0;
    int leftFace() const { return o; }
    int rightFace() const { return o + n; }
};

// One end of a pipe seen from outside. w is the velocity INTO the pipe.
struct PipeEnd {
    int cell = 0, face = 0, ghost = 0;
    float s = 1.0f;               // +1: left end (pipe runs towards +x), -1: right end
    float A = 0.0f;
    int slot = 0;
};

struct EndState { float rho, w, p, y1, y2, c, z, g; };   // z = rho * c

// Flow through an end, positive INTO the pipe.
struct EndFlow { float mdot = 0, T0 = 298.15f, y1 = 0, y2 = 0, pFace = 101325.0f, vel = 0; };

class GasNet {
public:
    // Deliberately not a power of two: some 30 arrays are streamed at once, and equal power-of-two
    // spacing would map them all onto the same L1 cache sets.
    static constexpr int kMax = 1360;

    int addPipe(const PipeDef& d);
    void finalize(float pInit);
    void resample(const GasNet& o);        // takes over the gas of a network with the same pipes and other cells
    void fill(int pipe, float p0, float T0);       // still air

    // --- one step: primitives -> predict -> fluxes -> (boundaries) -> update ---------------
    void primitives();
    void predict(float dt);
    void fluxes();
    void update(float dt);
    float maxCfl(float dt) const;

    // --- boundaries --------------------------------------------------------------------------
    PipeEnd left(int pipe) const;
    PipeEnd right(int pipe) const;
    EndState state(const PipeEnd& e) const;
    void setFlow(const PipeEnd& e, const EndState& st, float mdot, float pFace, float T0up, float y1up, float y2up);
    void setWall(const PipeEnd& e);
    // Pipe end opening into a chamber cell with stagnation pressure = cell pressure.
    EndFlow connectVolume(const PipeEnd& e, int hostCell, float areaFrac, float kIn, float kOut, float dt);
    // Pipe end opening to atmosphere, including the radiation impedance of an unflanged pipe.
    EndFlow connectAtmosphere(const PipeEnd& e, float pAtm, float TAtm, float areaFrac, float kIn, float& radState, float dt);
    // Pipe end facing a cylinder through a poppet valve of effective area Ae (compressible, choked when it should be).
    EndFlow connectCylinder(const PipeEnd& e, float pc, float Tc, float y1c, float y2c, float gc, float Ae);
    // Orifice or throttle between the right end of pipe a and the left end of pipe b.
    EndFlow connectThrottle(const PipeEnd& a, const PipeEnd& b, float areaFrac);
    // Several right ends merging into the left end of one pipe, conserving axial momentum.
    void connectMerge(const PipeEnd* in, int n, const PipeEnd& out);
    void connectSplit(const PipeEnd& in, const PipeEnd* out, int n);      // and the right end of one forking into several left ends
    // The right end of one pipe against the left end of the next, both inside a chamber, with a gap between them. Shut, one
    // runs on into the other; open, each breathes from the chamber through a mouth of its own; in between, some of both.
    void connectGap(const PipeEnd& a, const PipeEnd& b, int hostCell, float open, float kIn, float dt);
    // Short orifice path between two cells (perforations, filters, internal tubes) with gas inertia.
    void connectCells(int a, int b, float area, float loss, float inertLen, float& mdotState, float dt, float resist = 0);      // resist: flow resistance of packing, Pa s/m

    void addSource(int cell, float m, float e, float m1, float m2) { sM[cell] += m; sE[cell] += e; sY1[cell] += m1; sY2[cell] += m2; }
    void setGamma(int pipe, float g);
    void setWallLoss(int pipe);            // follows the temperature and density of the gas
    float T(int i) const { return p[i] / (kRgas * rho[i]); }
    float cs(int i) const { return c[i]; }

    std::vector<Pipe> pipes;
    int ncell = 0;

    // Conservative state (per unit volume)
    alignas(64) float rho[kMax]{}, mom[kMax]{}, E[kMax]{}, ry1[kMax]{}, ry2[kMax]{};
    // Primitive state
    alignas(64) float r[kMax]{}, u[kMax]{}, p[kMax]{}, y1[kMax]{}, y2[kMax]{};
    // Per-cell properties (gi = 1/(g - 1))
    alignas(64) float g[kMax]{}, gm1[kMax]{}, gi[kMax]{}, idx[kMax]{}, vol[kMax]{}, aL[kMax]{}, aR[kMax]{}, ga[kMax]{};
    alignas(64) float fr[kMax]{}, lin[kMax]{}, ht[kMax]{}, Tw[kMax]{}, qw[kMax]{}, burn[kMax]{};
    alignas(64) float ivol[kMax]{};     // 1/volume for real cells, 0 for ghosts
    // Sound rubs off on the thin layer of gas that sticks to the wall, the more the faster it swings (Kirchhoff). The
    // loss follows the half derivative of the velocity, made up of its differences from three running means; a steady
    // flow equals its means and is left to the ordinary friction.
    float wallLoss = 1.0f;              // 1 = a smooth pipe, 0 = none
    alignas(64) float vis[kMax]{}, lag1[kMax]{}, lag2[kMax]{}, lag3[kMax]{};
    alignas(64) float ir[kMax]{};       // 1/rho
    alignas(64) float c[kMax]{};        // speed of sound

private:
    alignas(64) float rm_[kMax]{}, um_[kMax]{}, pm_[kMax]{}, y1m_[kMax]{}, y2m_[kMax]{};
    alignas(64) float rp_[kMax]{}, up_[kMax]{}, pp_[kMax]{}, y1p_[kMax]{}, y2p_[kMax]{};
    alignas(64) float fM_[kMax]{}, fP_[kMax]{}, fE_[kMax]{}, f1_[kMax]{}, f2_[kMax]{};
    alignas(64) float sM[kMax]{}, sE[kMax]{}, sY1[kMax]{}, sY2[kMax]{};
    struct Ghost { int ghost, cell; float r, u, p, y1, y2; };
    std::vector<Ghost> ghosts_;   // two per pipe: left, right
};

}  // namespace v10
