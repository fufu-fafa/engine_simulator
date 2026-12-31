#include "gasnet.h"
#include <cassert>
#include <cstring>

#define VLOOP _Pragma("clang loop vectorize(enable) interleave(enable)")

namespace v10 {

int GasNet::addPipe(const PipeDef& d) {
    Pipe q;
    q.def = d;
    q.n = std::max(1, int(std::lround(d.length / d.dx)));
    q.dx = float(d.length / q.n);
    q.o = ncell + 1;                    // one ghost cell on each side
    ncell = q.o + q.n + 1;
    assert(ncell < kMax);
    pipes.push_back(q);
    return int(pipes.size()) - 1;
}

static double areaAt(const std::vector<AreaKnot>& k, double x) {
    if (x <= k.front().x) return k.front().area;
    for (size_t i = 1; i < k.size(); ++i)
        if (x < k[i].x) {
            const double f = (x - k[i - 1].x) / (k[i].x - k[i - 1].x);
            return circArea(lerpv(areaDia(k[i - 1].area), areaDia(k[i].area), f));
        }
    return k.back().area;
}

void GasNet::finalize(float pInit) {
    for (int i = 0; i < ncell; ++i) {   // harmless values so ghost slots never produce NaNs
        r[i] = rho[i] = 1.2f; p[i] = pInit; g[i] = 1.4f; gm1[i] = 0.4f; gi[i] = 2.5f; E[i] = pInit / 0.4f;
        vol[i] = 1.0f; ivol[i] = 0.0f; idx[i] = 0.0f; Tw[i] = 298.15f; ir[i] = 1.0f / 1.2f;
    }
    ghosts_.clear();
    for (auto& q : pipes) {
        const PipeDef& d = q.def;
        for (int k = 0; k < q.n; ++k) {
            const int i = q.o + k;
            const double a0 = areaAt(d.area, k * q.dx), a1 = areaAt(d.area, (k + 1) * q.dx), am = 0.5 * (a0 + a1);
            const double D = areaDia(am);
            g[i] = float(d.gamma); gm1[i] = g[i] - 1.0f; gi[i] = 1.0f / gm1[i];
            idx[i] = 1.0f / q.dx;
            aL[i] = float(a0); aR[i] = float(a1);
            vol[i] = float(am * q.dx);
            ivol[i] = 1.0f / vol[i];
            ga[i] = float((a1 - a0) / (am * q.dx));
            fr[i] = float(2.0 * d.friction / D);
            const double cp = d.gamma / (d.gamma - 1.0) * kRgas;
            ht[i] = float(4.0 / D * 0.5 * d.friction * cp * d.heat);
            Tw[i] = float(d.Twall);
            r[i] = rho[i] = float(pInit / (kRgas * d.T));
            u[i] = mom[i] = 0.0f;
            p[i] = pInit;
            E[i] = pInit / gm1[i];
            y1[i] = y2[i] = ry1[i] = ry2[i] = 0.0f;
        }
        const int a = q.o, b = q.o + q.n - 1;
        ghosts_.push_back({a - 1, a, r[a], 0, p[a], 0, 0});
        ghosts_.push_back({b + 1, b, r[b], 0, p[b], 0, 0});
    }
    for (size_t k = 0; k < pipes.size(); ++k) setWallLoss(int(k));
}

void GasNet::resample(const GasNet& o) {
    for (size_t k = 0; k < pipes.size(); ++k) {
        const Pipe &a = o.pipes[k], &b = pipes[k];
        for (int i = 0; i < b.n; ++i) {
            const int d = b.o + i;
            g[d] = o.g[a.o]; gm1[d] = o.gm1[a.o]; gi[d] = o.gi[a.o];
            // Averages over the overlap, so that mass, momentum and energy per unit length are kept
            const float x0 = float(i) * float(a.n) / float(b.n), x1 = float(i + 1) * float(a.n) / float(b.n);
            constexpr int kF = 9;
            float w = 0, q[kF]{};
            const float* src[kF] = {o.rho, o.mom, o.E, o.ry1, o.ry2, o.Tw, o.lag1, o.lag2, o.lag3};
            for (int j = int(x0); j < a.n && float(j) < x1; ++j) {
                const float f = std::min(x1, float(j + 1)) - std::max(x0, float(j));
                if (f <= 0) continue;
                // Cells are sloped (monotonised central), or a finer grid would inherit a staircase and hiss
                const int c0 = a.o + j; const float at = 0.5f * (std::min(x1, float(j + 1)) + std::max(x0, float(j))) - (float(j) + 0.5f);
                for (int z = 0; z < kF; ++z) {
                    float slope = 0;
                    if (j > 0 && j + 1 < a.n) {
                        const float l = src[z][c0] - src[z][c0 - 1], r = src[z][c0 + 1] - src[z][c0];
                        if (l * r > 0) slope = std::copysign(std::min({2 * std::fabs(l), 2 * std::fabs(r), 0.5f * std::fabs(l + r)}), l);
                    }
                    q[z] += f * (src[z][c0] + slope * at);
                }
                w += f;
            }
            const float v = 1.0f / w;
            rho[d] = q[0] * v; mom[d] = q[1] * v; E[d] = q[2] * v; ry1[d] = q[3] * v; ry2[d] = q[4] * v; Tw[d] = q[5] * v;
            lag1[d] = q[6] * v; lag2[d] = q[7] * v; lag3[d] = q[8] * v;
        }
    }
    for (size_t k = 0; k < ghosts_.size() && k < o.ghosts_.size(); ++k) { Ghost& n = ghosts_[k]; const Ghost& m = o.ghosts_[k]; n.r = m.r; n.u = m.u; n.p = m.p; n.y1 = m.y1; n.y2 = m.y2; }
    primitives();
    for (size_t k = 0; k < pipes.size(); ++k) setWallLoss(int(k));
}

void GasNet::fill(int k, float p0, float T0) {
    const Pipe& q = pipes[size_t(k)];
    const float d = p0 / (kRgas * T0);
    for (int i = q.o; i < q.o + q.n; ++i) { rho[i] = d; E[i] = p0 * gi[i]; mom[i] = ry1[i] = ry2[i] = lag1[i] = lag2[i] = lag3[i] = 0; }
    for (int s = 0; s < 2; ++s) { Ghost& h = ghosts_[size_t(2 * k + s)]; h.r = d; h.p = p0; h.u = h.y1 = h.y2 = 0; }
}

void GasNet::primitives() {
    const int N = ncell;
    VLOOP for (int i = 0; i < N; ++i) {
        const float rr = rho[i] > 1e-3f ? rho[i] : 1e-3f;
        const float inv = 1.0f / rr;
        const float ui = mom[i] * inv;
        const float pi = gm1[i] * (E[i] - 0.5f * mom[i] * ui);
        r[i] = rr;
        ir[i] = inv;
        u[i] = ui;
        const float pc = pi > 500.0f ? pi : 500.0f;
        p[i] = pc;
        c[i] = std::sqrt(g[i] * pc * inv);
        y1[i] = ry1[i] * inv;
        y2[i] = ry2[i] * inv;
    }
    // Ghost value chosen so that the mean of ghost and end cell equals the last boundary state.
    for (const Ghost& h : ghosts_) {
        const int c = h.cell, q = h.ghost;
        this->c[q] = this->c[c];
        r[q] = std::max(0.3f * r[c], 2.0f * h.r - r[c]);
        p[q] = std::max(0.3f * p[c], 2.0f * h.p - p[c]);
        u[q] = 2.0f * h.u - u[c];
        y1[q] = clampv(2.0f * h.y1 - y1[c], 0.0f, 1.0f);
        y2[q] = clampv(2.0f * h.y2 - y2[c], 0.0f, 1.0f);
    }
}

static inline float limited(float a, float b) {   // monotonized central
    const float aa = std::fabs(a), ab = std::fabs(b);
    const float lo = 2.0f * (aa < ab ? aa : ab);
    const float c = 0.5f * (a + b), ac = std::fabs(c);
    const float m = lo < ac ? lo : ac;
    const float s = c < 0.0f ? -m : m;
    return a * b > 0.0f ? s : 0.0f;
}

void GasNet::predict(float dt) {
    const int N = ncell - 1;
    VLOOP for (int i = 1; i < N; ++i) {
        const float sr = limited(r[i] - r[i - 1], r[i + 1] - r[i]);
        const float su = limited(u[i] - u[i - 1], u[i + 1] - u[i]);
        const float sp = limited(p[i] - p[i - 1], p[i + 1] - p[i]);
        const float s1 = limited(y1[i] - y1[i - 1], y1[i + 1] - y1[i]);
        const float s2 = limited(y2[i] - y2[i - 1], y2[i + 1] - y2[i]);
        const float h = 0.5f * dt * idx[i], ug = 0.5f * dt * u[i] * ga[i], gp = g[i] * p[i];
        float rs = r[i] - h * (u[i] * sr + r[i] * su) - r[i] * ug;
        const float us = u[i] - h * (u[i] * su + sp * ir[i]);
        float ps = p[i] - h * (gp * su + u[i] * sp) - gp * ug;
        rs = rs > 0.2f * r[i] ? rs : 0.2f * r[i];
        ps = ps > 0.2f * p[i] ? ps : 0.2f * p[i];
        const float y1s = y1[i] - h * u[i] * s1, y2s = y2[i] - h * u[i] * s2;
        const float rlo = 0.1f * rs, plo = 0.1f * ps;
        const float ra = rs - 0.5f * sr, rb = rs + 0.5f * sr, pa = ps - 0.5f * sp, pb = ps + 0.5f * sp;
        rm_[i] = ra > rlo ? ra : rlo;  rp_[i] = rb > rlo ? rb : rlo;
        pm_[i] = pa > plo ? pa : plo;  pp_[i] = pb > plo ? pb : plo;
        um_[i] = us - 0.5f * su;       up_[i] = us + 0.5f * su;
        y1m_[i] = y1s - 0.5f * s1;     y1p_[i] = y1s + 0.5f * s1;
        y2m_[i] = y2s - 0.5f * s2;     y2p_[i] = y2s + 0.5f * s2;
    }
}

struct Flux { float m, p, e, y1, y2; };

// HLLC flux. The signal speeds use the cell-centred sound speeds, which saves a square root per side.
// iL and iR are 1/(gamma - 1).
static inline Flux hllc(float rL, float uL, float pL, float aL, float bL, float iL, float cL,
                        float rR, float uR, float pR, float aR, float bR, float iR, float cR) {
    const float a = uL - cL, b = uR - cR, c = uL + cL, d = uR + cR;
    const float SL = a < b ? a : b, SR = c > d ? c : d;
    const float mL = rL * (SL - uL), mR = rR * (SR - uR);
    const float SM = (pR - pL + uL * mL - uR * mR) / (mL - mR);
    const bool lf = SM >= 0.0f;
    const float r = lf ? rL : rR, u = lf ? uL : uR, p = lf ? pL : pR, S = lf ? SL : SR, ig = lf ? iL : iR;
    const float y1 = lf ? aL : aR, y2 = lf ? bL : bR;
    const float SK = lf ? (SL < 0.0f ? SL : 0.0f) : (SR > 0.0f ? SR : 0.0f);
    const float E = p * ig + 0.5f * r * u * u;
    const float chi = (S - u) / (S - SM), rs = r * chi;
    const float Es = chi * (E + (SM - u) * (r * SM + p / (S - u)));
    const float fm = r * u + SK * (rs - r);
    return {fm, r * u * u + p + SK * (rs * SM - r * u), u * (E + p) + SK * (Es - E), fm * y1, fm * y2};
}

void GasNet::fluxes() {
    const int N = ncell;
    VLOOP for (int f = 1; f < N; ++f) {
        const int l = f - 1;     // both cells of an interior face belong to one pipe and share gamma
        const Flux x = hllc(rp_[l], up_[l], pp_[l], y1p_[l], y2p_[l], gi[f], c[l], rm_[f], um_[f], pm_[f], y1m_[f], y2m_[f], gi[f], c[f]);
        fM_[f] = x.m; fP_[f] = x.p; fE_[f] = x.e; f1_[f] = x.y1; f2_[f] = x.y2;
    }
}

void GasNet::update(float dt) {
    const int N = ncell - 1;
    VLOOP for (int i = 1; i < N; ++i) {
        const float k = dt * ivol[i], l = aL[i], q = aR[i];
        rho[i] += k * (fM_[i] * l - fM_[i + 1] * q + sM[i]);
        ry1[i] += k * (f1_[i] * l - f1_[i + 1] * q + sY1[i]);
        ry2[i] += k * (f2_[i] * l - f2_[i + 1] * q + sY2[i]);
        sM[i] = sY1[i] = sY2[i] = 0.0f;
    }
    // sqrt(d/dt) as a sum of three high-passes, within 3 % from 50 Hz to 4 kHz
    constexpr float b1 = 180.2f, b2 = 1867.0f, b3 = 15454.0f, a1 = 15.70f, a2 = 28.44f, a3 = 91.21f;
    const float c1 = 1.0f - std::exp(-b1 * dt), c2 = 1.0f - std::exp(-b2 * dt), c3 = 1.0f - std::exp(-b3 * dt);
    VLOOP for (int i = 1; i < N; ++i) {
        const float e1 = u[i] - lag1[i], e2 = u[i] - lag2[i], e3 = u[i] - lag3[i];
        mom[i] -= dt * r[i] * vis[i] * (a1 * e1 + a2 * e2 + a3 * e3);
        lag1[i] += c1 * e1; lag2[i] += c2 * e2; lag3[i] += c3 * e3;
    }
    VLOOP for (int i = 1; i < N; ++i) {
        const float k = dt * ivol[i], l = aL[i], q = aR[i];
        const float au = std::fabs(u[i]);
        const float hk = dt * ht[i] * (r[i] * au + 2.0f);        // W/(m^3 K) * dt; the constant is natural convection
        const float Tg = p[i] * ir[i] * (1.0f / kRgas);
        const float d1 = 1.0f + dt * (fr[i] * au + lin[i]);      // implicit friction
        const float d2 = 1.0f + hk * ir[i] * gm1[i] * (1.0f / kRgas);
        const float inv = 1.0f / (d1 * d2);
        const float dq = hk * (Tw[i] - Tg) * inv * d1;
        mom[i] = (mom[i] + k * (fP_[i] * l - fP_[i + 1] * q + p[i] * (q - l))) * inv * d2;
        E[i] += k * (fE_[i] * l - fE_[i + 1] * q + sE[i]) + dq + dt * burn[i];
        qw[i] -= dq * vol[i];
        sE[i] = 0.0f;
    }
}

float GasNet::maxCfl(float dt) const {
    float m = 0.0f;
    const int N = ncell;
    VLOOP for (int i = 0; i < N; ++i) {
        const float v = (std::fabs(u[i]) + c[i]) * idx[i];
        m = v > m ? v : m;
    }
    return m * dt;
}

PipeEnd GasNet::left(int k) const {
    const Pipe& q = pipes[k];
    return {q.o, q.o, q.o - 1, 1.0f, aL[q.o], 2 * k};
}
PipeEnd GasNet::right(int k) const {
    const Pipe& q = pipes[k];
    const int c = q.o + q.n - 1;
    return {c, c + 1, c + 1, -1.0f, aR[c], 2 * k + 1};
}

EndState GasNet::state(const PipeEnd& e) const {
    const int i = e.cell;
    EndState s;
    if (e.s > 0) { s.rho = rm_[i]; s.w = um_[i]; s.p = pm_[i]; s.y1 = y1m_[i]; s.y2 = y2m_[i]; }
    else         { s.rho = rp_[i]; s.w = -up_[i]; s.p = pp_[i]; s.y1 = y1p_[i]; s.y2 = y2p_[i]; }
    s.g = g[i];
    s.c = std::sqrt(s.g * s.p / s.rho);
    s.z = s.rho * s.c;
    return s;
}

void GasNet::setFlow(const PipeEnd& e, const EndState& st, float mdot, float pf, float T0, float y1u, float y2u) {
    const float G = mdot / e.A;                       // mass flux into the pipe
    const float cp = st.g / (st.g - 1.0f) * kRgas;
    float rf, h0;
    if (mdot >= 0.0f) {
        const float k = G * kRgas / (2.0f * cp * pf), v0 = G * kRgas * T0 / pf;      // k w^2 + w = v0
        const float w0 = 2.0f * v0 / (1.0f + std::sqrt(1.0f + 4.0f * k * v0));
        rf = pf / (kRgas * (T0 - 0.5f * w0 * w0 / cp));
        h0 = cp * T0;
    } else {
        rf = st.rho * std::max(0.2f, 1.0f + (pf - st.p) / (st.g * st.p));
        h0 = st.g / (st.g - 1.0f) * st.p / st.rho + 0.5f * st.w * st.w;
        y1u = st.y1; y2u = st.y2;
    }
    const float w = G / rf;
    const int f = e.face;
    fM_[f] = e.s * G;
    fP_[f] = pf + G * w;
    fE_[f] = e.s * G * h0;
    f1_[f] = fM_[f] * y1u;
    f2_[f] = fM_[f] * y2u;
    Ghost& q = ghosts_[e.slot];
    q.r = rf; q.u = e.s * w; q.p = pf; q.y1 = y1u; q.y2 = y2u;
}

void GasNet::setWall(const PipeEnd& e) {
    const EndState s = state(e);
    const float pf = std::max(0.1f * s.p, s.p - s.z * s.w);
    setFlow(e, s, 0.0f, pf, 300.0f, s.y1, s.y2);
}

EndFlow GasNet::connectVolume(const PipeEnd& e, int host, float frac, float kIn, float kOut, float dt) {
    const EndState s = state(e);
    const float ph = p[host], Th = ph / (kRgas * r[host]);
    const float a = s.p - s.z * s.w;                  // face pressure if the end were closed
    // The chamber pressure moves during the step as this pipe drains or fills it. Taking that implicitly matters:
    // used one step late, it feeds energy into the pipe on every reflection and closed runners start to whistle.
    const float Z = s.z + r[host] * c[host] * c[host] * e.A * dt * ivol[host];
    EndFlow fl;
    if (ph > a) {                                     // chamber -> pipe: accelerate from rest
        const float rf = r[host], k = (1.0f + kIn) / (frac * frac);
        const float q = 0.5f * k * rf;
        const float w = std::min(s.c, 2.0f * (ph - a) / (Z + std::sqrt(Z * Z + 4.0f * q * (ph - a))));
        fl.pFace = std::max(0.5f * ph, a + s.z * w);
        fl.mdot = rf * w * e.A;
        fl.T0 = Th; fl.y1 = y1[host]; fl.y2 = y2[host];
    } else {                                          // pipe -> chamber: jet, no pressure recovery
        const float k = kOut + (1.0f / (frac * frac) - 1.0f);
        const float q = 0.5f * k * s.rho;
        const float w = 2.0f * (a - ph) / (Z + std::sqrt(Z * Z + 4.0f * q * (a - ph)));
        fl.pFace = a - s.z * w;
        fl.mdot = -s.rho * w * e.A;
        const float cp = s.g / (s.g - 1.0f) * kRgas;
        fl.T0 = s.p / (kRgas * s.rho) + 0.5f * s.w * s.w / cp;
        fl.y1 = s.y1; fl.y2 = s.y2;
    }
    setFlow(e, s, fl.mdot, fl.pFace, fl.T0, fl.y1, fl.y2);
    const float cph = g[host] / gm1[host] * kRgas;
    addSource(host, -fl.mdot, -fl.mdot * cph * fl.T0, -fl.mdot * fl.y1, -fl.mdot * fl.y2);
    return fl;
}

EndFlow GasNet::connectAtmosphere(const PipeEnd& e, float pa, float Ta, float frac, float kIn, float& uL, float dt) {
    const EndState s = state(e);
    const float ra = pa / (kRgas * Ta), ca = std::sqrt(1.4f * kRgas * Ta);
    const float rad = std::sqrt(e.A / float(kPi));
    const float R = 1.504f * ra * ca, L = ra * 0.6133f * rad;   // unflanged-end radiation impedance as R || L
    EndFlow fl;
    // Outward velocity v = -w. Outside pressure at the mouth: pa + R (v - uL).
    const float a = s.p - s.z * s.w;
    const float pStill = pa - R * uL;
    float v;
    if (a >= pStill) {
        const float k = 1.0f / (frac * frac) - 1.0f, q = 0.5f * k * s.rho, Z = s.z + R;
        v = 2.0f * (a - pStill) / (Z + std::sqrt(Z * Z + 4.0f * q * (a - pStill)));
        fl.pFace = a - s.z * v;
        fl.mdot = -s.rho * v * e.A;
        const float cp = s.g / (s.g - 1.0f) * kRgas;
        fl.T0 = s.p / (kRgas * s.rho) + 0.5f * s.w * s.w / cp;
        fl.y1 = s.y1; fl.y2 = s.y2;
    } else {
        const float k = (1.0f + kIn) / (frac * frac), q = 0.5f * k * ra, Z = s.z + R;
        const float w = 2.0f * (pStill - a) / (Z + std::sqrt(Z * Z + 4.0f * q * (pStill - a)));
        v = -w;
        fl.pFace = std::max(0.3f * pa, a + s.z * w);
        fl.mdot = ra * w * e.A;
        fl.T0 = Ta;
    }
    uL += dt * R * (v - uL) / L;
    fl.vel = -v;
    setFlow(e, s, fl.mdot, fl.pFace, fl.T0, fl.y1, fl.y2);
    return fl;
}

// Isentropic nozzle written as an incompressible orifice times an expansion factor:
// psi^2 = 2 x Y2(x), x = 1 - p/p0. Fits the exact function to better than 0.2 % up to choking.
static inline float expansion2(float x, float g) { return 1.0f - 1.5f / g * x + (0.0689f - 0.582f * (g - 1.3f)) * x * x; }
static inline float critX(float g) { return 0.4543f + 0.1745f * (g - 1.3f); }
static inline float psiMax(float g) { return 0.66726f + 0.1747f * (g - 1.3f); }

// Mean impedance of the wave between states p and pf: shock relation when compressing, chord of the
// isentrope when expanding.
static inline float waveZ(const EndState& s, float pf) {
    const float x = pf / s.p - 1.0f;
    return x > 0 ? s.z * std::sqrt(1.0f + 0.5f * (s.g + 1.0f) / s.g * x) : s.z * std::max(0.3f, 1.0f + 0.435f * x);
}

// Finds the root of f in [lo, hi], where f(lo) < 0 < f(hi), with the Illinois variant of regula falsi.
template <class F> static inline float bracketed(F f, float lo, float hi, float flo, float fhi, int n) {
    float x = hi;
    int side = 0;
    for (int i = 0; i < n; ++i) {
        x = (lo * fhi - hi * flo) / (fhi - flo);
        const float fx = f(x);
        if (fx > 0) { hi = x; fhi = fx; if (side == 1) flo *= 0.5f; side = 1; }
        else        { lo = x; flo = fx; if (side == -1) fhi *= 0.5f; side = -1; }
    }
    return x;
}

EndFlow GasNet::connectCylinder(const PipeEnd& e, float pc, float Tc, float y1c, float y2c, float gc, float Ae) {
    const EndState s = state(e);
    EndFlow fl;
    if (Ae < 2e-8f) {
        fl.pFace = std::max(0.1f * s.p, s.p - s.z * s.w);
        fl.y1 = s.y1; fl.y2 = s.y2;
        setFlow(e, s, 0.0f, fl.pFace, 300.0f, s.y1, s.y2);
        return fl;
    }
    float m = 0.0f, pf = s.p;
    const float Z = waveZ(s, ghosts_[e.slot].p);                        // impedance at the last face pressure
    {
        const float a = s.p - Z * s.w;                                  // face pressure with the valve shut
        if (pc > a) {
            // Cylinder -> pipe. The face pressure follows from mass flux G and the pipe characteristic,
            // pf (pf - a) = Z G R T0, and G from the valve as a nozzle. Unique root between crit and pc.
            const float rc = pc / (kRgas * Tc), xc = critX(gc), ar = Ae / e.A;
            const auto face = [&](float G) { return 0.5f * (a + std::sqrt(a * a + 4.0f * Z * kRgas * Tc * G)); };
            const float gCh = ar * pc / std::sqrt(kRgas * Tc) * psiMax(gc), pCh = face(gCh);
            float G;
            if (pCh <= pc * (1.0f - xc)) { G = gCh; pf = pCh; }
            else {
                const auto flux = [&](float q) { return ar * q * std::sqrt(2.0f * rc * expansion2(q * q / pc, gc)); };   // q = sqrt(pc - pf)
                const float qMax = std::sqrt(pc * xc);
                const float q = bracketed([&](float v) { return face(flux(v)) - (pc - v * v); }, 0.0f, qMax, std::max(a, 0.0f) - pc, pCh - pc * (1.0f - xc), 4);
                G = flux(q); pf = face(G);
            }
            // The mean flow behind the valve cannot be faster than sound.
            pf = std::max(pf, G * std::sqrt(kRgas * Tc * 2.0f / ((gc + 1.0f) * gc)));
            m = G * e.A;
            fl.T0 = Tc; fl.y1 = y1c; fl.y2 = y2c;
        } else {
            // Pipe -> cylinder, driven by the stagnation pressure that the pipe can offer at that velocity.
            const float cp = s.g / (s.g - 1.0f) * kRgas, xc = critX(s.g);
            fl.T0 = s.p / (kRgas * s.rho) + 0.5f * s.w * s.w / cp;
            const float rt = std::sqrt(kRgas * fl.T0);
            const auto dens = [&](float q) { return s.rho * std::max(0.3f, 1.0f + (q - s.p) / (s.g * s.p)); };
            const auto valve = [&](float v) {
                const float q = a - Z * v, p0 = q + 0.5f * dens(q) * v * v, x = 1.0f - pc / p0;
                if (x <= 0.0f) return 0.0f;
                return Ae * p0 / rt * (x >= xc ? psiMax(s.g) : std::sqrt(2.0f * x * expansion2(x, s.g)));
            };
            const auto f = [&](float v) { return dens(a - Z * v) * v * e.A - valve(v); };
            float vMax = std::min((a - pc) / Z, s.c), fHi = f(vMax);
            const float v = fHi > 0 ? bracketed(f, 0.0f, vMax, -valve(0.0f), fHi, 4) : vMax;
            pf = a - Z * v;
            m = -dens(pf) * v * e.A;
            fl.y1 = s.y1; fl.y2 = s.y2;
        }
    }
    fl.mdot = m;
    fl.pFace = std::max(0.1f * s.p, pf);
    setFlow(e, s, fl.mdot, fl.pFace, fl.T0, fl.y1, fl.y2);
    return fl;
}

EndFlow GasNet::connectThrottle(const PipeEnd& ea, const PipeEnd& eb, float frac) {
    // Positive flow runs a -> b. Total-pressure loss K = (1/frac - 1)^2 dynamic heads, choked at the vena contracta.
    const EndState a = state(ea), b = state(eb);
    const float pa = a.p - a.z * a.w, pb = b.p - b.z * b.w;     // closed-plate face pressures
    const float dp = pa - pb;
    const bool fwd = dp >= 0.0f;
    const EndState& up = fwd ? a : b;
    const float A = std::min(ea.A, eb.A);
    frac = clampv(frac, 1e-4f, 0.98f);
    const float K = sqr(1.0f / frac - 1.0f);
    const float za = a.z / (a.rho * ea.A), zb = b.z / (b.rho * eb.A);
    const float adp = std::fabs(dp);
    const float pu = up.p + 0.5f * up.rho * up.w * up.w;
    float q = K / (2.0f * up.rho * A * A);
    float m = 0.0f;
    for (int it = 0; it < 2; ++it) {
        const float B = za + zb;
        m = 2.0f * adp / (B + std::sqrt(B * B + 4.0f * q * adp));
        // Expansion factor for compressible orifice flow, from the drop that is actually left over the plate.
        const float x = clampv(q * m * m / pu, 0.0f, 0.5f);
        q = K / (2.0f * up.rho * A * A * sqr(1.0f - 0.45f * x));
    }
    const float mMax = 0.6847f * pu / std::sqrt(kRgas * up.p / (kRgas * up.rho)) * A * frac;
    m = std::min(m, mMax);
    const float cp = up.g / (up.g - 1.0f) * kRgas;
    const float T0 = up.p / (kRgas * up.rho) + 0.5f * up.w * up.w / cp;
    const float mdot = fwd ? m : -m;
    const float pfa = std::max(0.05f * a.p, pa - za * mdot), pfb = std::max(0.05f * b.p, pb + zb * mdot);
    setFlow(ea, a, -mdot, pfa, T0, up.y1, up.y2);
    setFlow(eb, b, mdot, pfb, T0, up.y1, up.y2);
    return {mdot, T0, up.y1, up.y2, pfb};
}

void GasNet::connectMerge(const PipeEnd* in, int n, const PipeEnd& out) {
    const int c = out.cell, f = out.face;
    float m = 0, mp = 0, me = 0, m1 = 0, m2 = 0, As = 0;
    for (int k = 0; k < n; ++k) {
        const PipeEnd& e = in[k];
        const int i = e.cell;
        const Flux x = hllc(rp_[i], up_[i], pp_[i], y1p_[i], y2p_[i], gi[i], this->c[i], rm_[c], um_[c], pm_[c], y1m_[c], y2m_[c], gi[c], this->c[c]);
        fM_[e.face] = x.m; fP_[e.face] = x.p; fE_[e.face] = x.e; f1_[e.face] = x.y1; f2_[e.face] = x.y2;
        Ghost& q = ghosts_[e.slot];
        q.r = rm_[c]; q.u = um_[c]; q.p = pm_[c]; q.y1 = y1m_[c]; q.y2 = y2m_[c];
        m += x.m * e.A; mp += x.p * e.A; me += x.e * e.A; m1 += x.y1 * e.A; m2 += x.y2 * e.A; As += e.A;
    }
    const float pw = std::max(0.1f * pm_[c], pm_[c] - rm_[c] * std::sqrt(g[c] * pm_[c] / rm_[c]) * um_[c]);
    const float inv = 1.0f / out.A;
    fM_[f] = m * inv; fE_[f] = me * inv; f1_[f] = m1 * inv; f2_[f] = m2 * inv;
    fP_[f] = (mp + pw * std::max(0.0f, out.A - As)) * inv;
    Ghost& q = ghosts_[out.slot];
    q.r = rm_[c]; q.u = um_[c]; q.p = pm_[c]; q.y1 = y1m_[c]; q.y2 = y2m_[c];
}

// The mirror image of connectMerge: one pipe forks into several
void GasNet::connectSplit(const PipeEnd& in, const PipeEnd* out, int n) {
    const int i = in.cell, f = in.face;
    float m = 0, mp = 0, me = 0, m1 = 0, m2 = 0, As = 0;
    for (int k = 0; k < n; ++k) {
        const PipeEnd& e = out[k];
        const int c = e.cell;
        const Flux x = hllc(rp_[i], up_[i], pp_[i], y1p_[i], y2p_[i], gi[i], this->c[i], rm_[c], um_[c], pm_[c], y1m_[c], y2m_[c], gi[c], this->c[c]);
        fM_[e.face] = x.m; fP_[e.face] = x.p; fE_[e.face] = x.e; f1_[e.face] = x.y1; f2_[e.face] = x.y2;
        Ghost& q = ghosts_[e.slot];
        q.r = rp_[i]; q.u = up_[i]; q.p = pp_[i]; q.y1 = y1p_[i]; q.y2 = y2p_[i];
        m += x.m * e.A; mp += x.p * e.A; me += x.e * e.A; m1 += x.y1 * e.A; m2 += x.y2 * e.A; As += e.A;
    }
    const float pw = std::max(0.1f * pp_[i], pp_[i] + rp_[i] * std::sqrt(g[i] * pp_[i] / rp_[i]) * up_[i]);
    const float inv = 1.0f / in.A;
    fM_[f] = m * inv; fE_[f] = me * inv; f1_[f] = m1 * inv; f2_[f] = m2 * inv;
    fP_[f] = (mp + pw * std::max(0.0f, in.A - As)) * inv;
    Ghost& q = ghosts_[in.slot];
    q.r = rp_[i]; q.u = up_[i]; q.p = pp_[i]; q.y1 = y1p_[i]; q.y2 = y2p_[i];
}

void GasNet::connectGap(const PipeEnd& a, const PipeEnd& b, int host, float open, float kIn, float dt) {
    if (open <= 0.0f) { connectMerge(&a, 1, b); return; }
    float* const flux[5] = {fM_, fP_, fE_, f1_, f2_};
    float* const store[4] = {sM, sE, sY1, sY2};
    float through[2][5], before[4];
    Ghost ga, gb;
    const bool part = open < 1.0f;
    if (part) {
        connectMerge(&a, 1, b);
        for (int k = 0; k < 5; ++k) { through[0][k] = flux[k][a.face]; through[1][k] = flux[k][b.face]; }
        ga = ghosts_[a.slot]; gb = ghosts_[b.slot];
        for (int k = 0; k < 4; ++k) before[k] = store[k][host];
    }
    connectVolume(a, host, 1.0f, 0.5f, 0.0f, dt);
    connectVolume(b, host, 1.0f, kIn, 0.0f, dt);
    if (!part) return;
    for (int k = 0; k < 5; ++k) { flux[k][a.face] = lerpv(through[0][k], flux[k][a.face], open); flux[k][b.face] = lerpv(through[1][k], flux[k][b.face], open); }
    for (int k = 0; k < 4; ++k) store[k][host] = lerpv(before[k], store[k][host], open);
    const auto mix = [open](Ghost& g, const Ghost& was) { g.r = lerpv(was.r, g.r, open); g.u = lerpv(was.u, g.u, open); g.p = lerpv(was.p, g.p, open); g.y1 = lerpv(was.y1, g.y1, open); g.y2 = lerpv(was.y2, g.y2, open); };
    mix(ghosts_[a.slot], ga); mix(ghosts_[b.slot], gb);
}

void GasNet::connectCells(int a, int b, float area, float loss, float len, float& md, float dt, float resist) {
    const bool fwd = md >= 0.0f;
    const int up = fwd ? a : b;
    // len/A dm/dt = dp - R m / (rho A) - K m|m| / (2 rho A^2), solved implicitly for the losses.
    const float I = len / (area * dt), q = loss / (2.0f * r[up] * area * area), B = I + resist / (r[up] * area);
    const float rhs = (p[a] - p[b]) + I * md;
    const float m = 2.0f * std::fabs(rhs) / (B + std::sqrt(B * B + 4.0f * q * std::fabs(rhs)));
    const float lim = 0.6f * r[up] * std::sqrt(g[up] * p[up] / r[up]) * area;
    md = clampv(rhs >= 0 ? m : -m, -lim, lim);
    const int s = md >= 0.0f ? a : b;
    const float T0 = p[s] / (kRgas * r[s]);
    const float ca = g[a] / gm1[a] * kRgas, cb = g[b] / gm1[b] * kRgas;
    addSource(a, -md, -md * ca * T0, -md * y1[s], -md * y2[s]);
    addSource(b, md, md * cb * T0, md * y1[s], md * y2[s]);
}

void GasNet::setWallLoss(int k) {
    const Pipe& q = pipes[size_t(k)];
    for (int i = q.o; i < q.o + q.n; ++i) {
        const float mu = 1.82e-5f * std::pow(T(i) / 293.0f, 0.69f), R = 0.5f * float(areaDia(vol[i] / q.dx));
        vis[i] = wallLoss * 1.42f * 2.0f * std::sqrt(mu / rho[i]) / R;       // 1.42: heat conduction adds to viscosity
    }
}

void GasNet::setGamma(int k, float gn) {
    const Pipe& q = pipes[k];
    for (int i = q.o; i < q.o + q.n; ++i) {   // keep pressure and velocity, change the caloric reference
        const float ke = 0.5f * mom[i] * mom[i] / rho[i];
        const float pr = gm1[i] * (E[i] - ke);
        g[i] = gn; gm1[i] = gn - 1.0f; gi[i] = 1.0f / gm1[i];
        E[i] = pr / gm1[i] + ke;
    }
}

}  // namespace v10
