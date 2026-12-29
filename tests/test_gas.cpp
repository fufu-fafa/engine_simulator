// Verification of the gas-dynamics solver and thermodynamic tables against exact solutions.
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include "../src/core/gas.h"
#include "../src/core/gasnet.h"
using namespace v10;

static int fails = 0;
static void check(const char* name, double got, double want, double tol, const char* unit = "") {
    const bool ok = std::fabs(got - want) <= tol;
    if (!ok) ++fails;
    std::printf("  %s %-52s got %12.5g  want %12.5g  tol %.3g %s\n", ok ? "PASS" : "FAIL", name, got, want, tol, unit);
}

static PipeDef tube(double L, double D, double dx, double g = 1.4, double T = 300) {
    PipeDef d; d.length = L; d.area = {{0, circArea(D)}}; d.dx = dx; d.gamma = g; d.T = T; d.Twall = T; d.friction = 0; d.heat = 0;
    return d;
}

int main() {
    std::printf("Thermodynamics\n");
    const Thermo& th = Thermo::get();
    auto cp = [&](double T, int s) { auto q = th.at(T); return s == 0 ? q.cA + kRAir : q.cP + q.rP; };
    check("cp air 300 K", cp(300, 0), 1005, 8, "J/kgK");
    check("cp air 1000 K", cp(1000, 0), 1142, 12, "J/kgK");
    check("cp stoich products 1000 K", cp(1000, 1), 1260, 40, "J/kgK");
    {   // Constant-volume adiabatic flame of a stoichiometric mixture from 298 K, 1 atm (ends near 9 atm)
        double r, T = 2500; const double yF = 1 / (1 + kAFs), u0 = productsEnergy(298.15, 9, r);
        const double U = (1 - yF) * th.at(298.15).uA + yF * th.at(298.15).uF;
        for (int i = 0; i < 80; ++i) { const double u = productsEnergy(T, 9, r) - u0, c = (productsEnergy(T + 5, 9, r) - u0 - u) / 5; T -= (u - U) / c; }
        check("adiabatic flame temperature, constant volume", T, 2620, 60, "K");
    }

    std::printf("Sod shock tube (exact Riemann solution)\n");
    {
        auto n = std::make_unique<GasNet>();
        n->addPipe(tube(1.0, 0.05, 0.005));
        n->finalize(1e5f);
        const Pipe& q = n->pipes[0];
        for (int k = 0; k < q.n; ++k) {
            const int i = q.o + k; const bool l = k < q.n / 2;
            n->rho[i] = l ? 1.0f : 0.125f; n->mom[i] = 0; n->E[i] = (l ? 1e5f : 1e4f) / 0.4f;
        }
        const float dt = 1e-6f; double t = 0;
        while (t < 6.0e-4) { n->primitives(); n->predict(dt); n->fluxes(); n->setWall(n->left(0)); n->setWall(n->right(0)); n->update(dt); t += dt; }
        n->primitives();
        auto at = [&](double x) { return q.o + int(x / q.dx); };
        // Star-region values for p 1e5/1e4, rho 1/0.125, scaled from the classic solution
        check("star pressure", n->p[at(0.60)], 30313, 300, "Pa");
        check("star velocity", n->u[at(0.60)], 0.92745 * std::sqrt(1e5), 3, "m/s");
        check("density left of contact", n->r[at(0.60)], 0.42632, 0.004);
        check("density right of contact", n->r[at(0.76)], 0.26557, 0.004);
        double xs = 0; for (int k = q.n - 2; k > 0; --k) if (n->p[q.o + k] > 2.0e4f) { xs = (k + 1) * q.dx; break; }
        check("shock position", xs, 0.5 + 1.75216 * std::sqrt(1e5) * t, 0.008, "m");
    }

    std::printf("Organ-pipe resonance (closed-open pipe, end-corrected quarter wave)\n");
    {
        auto n = std::make_unique<GasNet>();
        const double L = 0.60, D = 0.044, c = std::sqrt(1.4 * kRgas * 300);
        n->addPipe(tube(L, D, 0.02));
        n->finalize(101325.0f);
        const Pipe& q = n->pipes[0];
        for (int k = 0; k < q.n; ++k) n->E[q.o + k] += float(400 * std::cos(0.5 * kPi * (k + 0.5) / q.n) / 0.4);
        const float dt = 1.0f / 48000; float rad = 0; double prev = 0, first = -1, last = 0; int nz = 0;
        for (int s = 0; s < 4800; ++s) {
            n->primitives(); n->predict(dt); n->fluxes();
            n->setWall(n->left(0)); n->connectAtmosphere(n->right(0), 101325, 300, 1, 0.05f, rad, dt);
            const double v = n->p[q.o] - 101325.0;
            if (prev < 0 && v >= 0) { const double z = (s - v / (v - prev)) * dt; if (first < 0) first = z; else { last = z; ++nz; } }
            prev = v; n->update(dt);
        }
        check("fundamental frequency", nz / (last - first), c / (4 * (L + 0.6133 * D / 2)), 1.5, "Hz");
    }

    std::printf("Sound dying away in a closed pipe (Kirchhoff's wall loss)\n");
    for (int mode : {1, 4}) {
        const double L = 1.0, D = 0.066, c = std::sqrt(1.4 * kRgas * 300), w = kPi * mode * c / L;
        double rate[2];
        for (int on = 0; on < 2; ++on) {        // the grid damps a little by itself: what counts is the difference
            auto n = std::make_unique<GasNet>();
            n->wallLoss = float(on);
            n->addPipe(tube(L, D, 0.01));
            n->finalize(101325.0f);
            const Pipe& q = n->pipes[0];
            const auto shape = [&](int k) { return std::cos(kPi * mode * (k + 0.5) / q.n); };
            for (int k = 0; k < q.n; ++k) n->E[q.o + k] += float(300 * shape(k) / 0.4);
            const float dt = 1.0f / 96000; const int M = int(0.02 * 96000);
            double a[2]{};
            for (int s = 0; s < 6 * M; ++s) {
                n->primitives(); n->predict(dt); n->fluxes(); n->setWall(n->left(0)); n->setWall(n->right(0));
                double p = 0; for (int k = 0; k < q.n; ++k) p += (n->p[q.o + k] - 101325.0) * shape(k);
                if (s / M == 1) a[0] += p * p; else if (s / M == 5) a[1] += p * p;
                n->update(dt);
            }
            rate[on] = 0.5 * std::log(a[0] / a[1]) / 0.08;
        }
        const double nu = 1.57e-5, want = std::sqrt(nu * w / 2) / (0.5 * D) * (1 + 0.4 / std::sqrt(0.71));
        check(mode == 1 ? "decay rate at 174 Hz" : "decay rate at 694 Hz", rate[1] - rate[0], want, 0.1 * want, "1/s");
    }

    std::printf("Conservation in a closed, tapered, merging network\n");
    {
        auto n = std::make_unique<GasNet>();
        for (int k = 0; k < 5; ++k) { auto d = tube(0.5, 0.044, 0.025, 1.33, 700 + 120 * k); n->addPipe(d); }
        PipeDef o = tube(1.0, 0.1, 0.022, 1.33, 600); o.area = {{0, 5 * circArea(0.044)}, {0.16, circArea(0.066)}, {1.0, circArea(0.066)}};
        n->addPipe(o); n->finalize(101325.0f);
        for (int k = 0; k < 5; ++k) for (int i = 0; i < 8; ++i) n->E[n->pipes[k].o + i] *= 1.0f + 0.35f * k;
        auto total = [&](double& m, double& e) { m = e = 0; for (auto& q : n->pipes) for (int i = q.o; i < q.o + q.n; ++i) { m += double(n->rho[i]) * n->vol[i]; e += double(n->E[i]) * n->vol[i]; } };
        double m0, e0, m1, e1; total(m0, e0);
        const float dt = 1.0f / 48000;
        for (int s = 0; s < 9600; ++s) {
            n->primitives(); n->predict(dt); n->fluxes();
            PipeEnd in[5]; for (int k = 0; k < 5; ++k) { n->setWall(n->left(k)); in[k] = n->right(k); }
            n->connectMerge(in, 5, n->left(5)); n->setWall(n->right(5)); n->update(dt);
        }
        total(m1, e1);
        check("relative mass drift after 0.2 s", m1 / m0 - 1, 0, 2e-4);
        check("relative energy drift after 0.2 s", e1 / e0 - 1, 0, 2e-4);
    }

    std::printf("Solver speed\n");
    {
        auto n = std::make_unique<GasNet>();
        for (int k = 0; k < 45; ++k) n->addPipe(tube(0.4, 0.05, 0.02));
        n->finalize(101325.0f);
        const float dt = 1.0f / 48000; const int S = 48000;
        auto t0 = std::chrono::steady_clock::now();
        for (int s = 0; s < S; ++s) { n->primitives(); n->predict(dt); n->fluxes(); n->update(dt); }
        const double el = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        std::printf("  %d cells: %.3f s per simulated second at 48 kHz (%.2f ns per cell step)\n", n->ncell, el, el / S / n->ncell * 1e9);
    }
    std::printf(fails ? "\n%d FAILED\n" : "\nAll gas tests passed\n", fails);
    return fails ? 1 : 0;
}
