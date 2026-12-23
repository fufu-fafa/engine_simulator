#include "cylinder.h"

namespace v10 {

double flameArea(double r, double Rb, double h) {
    const double lo = r > Rb ? std::sqrt(r * r - Rb * Rb) : 0.0, hi = std::min(r, h);
    return hi > lo ? 2.0 * kPi * r * (hi - lo) : 0.0;
}

double flameVolume(double r, double Rb, double h) {
    const double lo = r > Rb ? std::sqrt(r * r - Rb * Rb) : 0.0, hi = std::min(r, h);
    if (hi <= lo) return kPi * Rb * Rb * h;
    return kPi * Rb * Rb * lo + kPi * (r * r * (hi - lo) - (hi * hi * hi - lo * lo * lo) / 3.0);
}

void Cylinder::init(double p0, double T0, double V0) {
    V = V0; p = p0; T = T0;
    ma = p0 * V0 / (kRAir * T0); mf = mp = 0;
    U = ma * Thermo::get().at(T0).uA;
    Tu = Tb = T0;
}

void Cylinder::solveT(const Thermo& th) {
    const double m = mass();
    Thermo::Point q{};
    for (int it = 0; it < 3; ++it) {
        q = th.at(T);
        const double f = ma * q.uA + mf * q.uF + mp * q.uP - U, c = ma * q.cA + mf * q.cF + mp * q.cP;
        const double d = f / c;
        T -= d;
        if (std::fabs(d) < 0.02) break;
    }
    T = clampv(T, 210.0, 3800.0);
    mR = ma * kRAir + mf * kRFuel + mp * q.rP;
    heatCap = std::max(ma * q.cA + mf * q.cF + mp * q.cP, 1e-9 * m);
    p = mR * T / V;
    gamma = 1.0 + mR / heatCap;
}

void Cylinder::spark(const SliderCrank& sc, const CombustionModel& cm, double now, Rng& rng) {
    sparked = true;
    m0 = mass();
    resid = mp / m0;
    phiEq = mf * kAFs / std::max(1e-9, ma);
    Tu = T; pPrev = p; t0 = now;
    ru0 = m0 / V;
    burnFuel = std::min(mf, ma / kAFs) * (1.0 - cm.crevice);
    knockI = 0; knocked = false; heatRate = 0;
    ca10 = ca50 = ca90 = 0;
    const double sl = laminarSpeed(phiEq, T, p, resid);
    // Outside the flammable window, or so dilute that the kernel is quenched, the cycle is lost.
    misfire = phiEq < 0.55 || phiEq > 2.1 || resid > 0.52 || sl < 0.035 || p < 1.2e5;
    burning = !misfire;
    kTurb = clampv(1.0 + cm.cyclic * (1.0 + 3.0 * resid) * rng.gauss(), 0.6, 1.4);
    L0 = clampv(cm.scale * V / sc.Ap, 0.0012, 0.006);
    const double r0 = 1.6e-3;
    mb = me = ru0 * 2.0 / 3.0 * kPi * r0 * r0 * r0;
    flameR = r0;
}

void Cylinder::burn(const SliderCrank& sc, const CombustionModel& cm, double Sp, double now, double dt, double ron) {
    // Unburned zone: squeezed by piston and flame, losing heat to the walls in proportion to the space it fills.
    const double mu = std::max(0.0, m0 - mb), Rg = p * V / (mass() * T);
    if (mu > 1e-3 * m0) {
        const double Tw = 0.5 * (TwHead + TwPiston), fill = clampv(mu * Rg * Tu / (p * V), 0.0, 1.0);
        const double loss = qWall * fill * clampv((Tu - Tw) / std::max(50.0, T - Tw), 0.0, 1.0);
        Tu += Tu * 0.252 * std::log(p / pPrev) - loss * dt / (mu * 1130.0);
        Tu = clampv(Tu, 250.0, T);
    }
    pPrev = p;
    const double ru = p / (Rg * Tu);
    // Burned volume. Once a tenth of the charge has burned it follows from the energy balance; before that the
    // balance is a small difference of large numbers, so the kernel expands at its adiabatic flame temperature.
    const double Tad = Tu + 2250.0 * std::min(phiEq, std::pow(phiEq, -0.3)) * (1.0 - 1.3 * std::min(resid, 0.6));
    const double wE = smooth01(mb / (0.1 * m0));
    const double Vb = clampv((1.0 - wE) * mb * Rg * Tad / p + wE * (V - mu / ru), 0.0, V);
    const double Rb = 0.5 * std::sqrt(sc.Ap * 4 / kPi), h = V / sc.Ap;
    // Flame radius from the entrained volume (Newton from the previous radius).
    const double Ve = std::min(0.9999 * V, Vb + std::max(0.0, me - mb) / ru);
    const double rMax = std::sqrt(Rb * Rb + h * h);
    for (int it = 0; it < 3; ++it) {
        const double A = std::max(flameArea(flameR, Rb, h), 1e-7);
        flameR = clampv(flameR + clampv((Ve - flameVolume(flameR, Rb, h)) / A, -0.004, 0.004), 0.8e-3, rMax * 0.9995);
    }
    Tb = burning && mb < 0.1 * m0 ? Tad : clampv((mass() * T - mu * Tu) / std::max(1e-9, mass() - mu), T, 3200.0);

    if (burning) {
        const double A = flameArea(flameR, Rb, h);
        const double k = std::cbrt(ru / ru0);                          // rapid distortion of the eddies
        const double uT = cm.turb * kTurb * Sp * k + 0.25, L = L0 / k;
        const double nu = 4.6e-7 * std::pow(Tu, 0.66) / ru;
        const double lam = L * std::sqrt(15.0 * nu / (uT * L));        // Taylor microscale
        const double sl = std::max(0.02, laminarSpeed(phiEq, Tu, p, resid));
        const double dev = 1.0 - std::exp(-(now - t0) * uT / L * cm.develop); // young flames feel only the small eddies
        me = std::min(m0, me + dt * ru * A * (uT * dev + sl));
        const double dm = std::min(m0 - mb, dt * (ru * A * sl + (me - mb) * sl / lam));

        // Autoignition of the end gas: Livengood-Wu integral with the Douaud-Eyzat delay.
        const double tauMs = 17.68 * std::pow(ron / 100.0, 3.402) * std::pow(p / 101325.0, -1.7) * std::exp(3800.0 / Tu);
        knockI += dt * 1e3 / tauMs;
        double add = dm;
        if (knockI >= 1.0 && !knocked && mb < 0.96 * m0) {
            knocked = true;
            knockAmp = std::min(4.0e6, 0.35 * (gamma - 1.0) * burnFuel * kLHV * (m0 - mb) / m0 / V);
            knockT = 0;
        }
        if (knocked) add = std::max(add, (m0 - mb) * std::min(1.0, dt / 6e-5));

        const double x0 = mb / m0;
        mb = std::min(m0, mb + add);
        const double df = std::min({burnFuel * (mb / m0 - x0), mf, ma / kAFs});
        mf -= df; ma -= df * kAFs; mp += df * (1.0 + kAFs);
        heatRate = df * kLHV / dt;
        const double x1 = mb / m0, deg = wrapSym(phi, 4 * kPi) / kDeg;
        if (x0 < 0.1 && x1 >= 0.1) ca10 = deg;
        if (x0 < 0.5 && x1 >= 0.5) ca50 = deg;
        if (x0 < 0.9 && x1 >= 0.9) ca90 = deg;
        if (mb >= 0.9985 * m0) burning = false;
    } else {
        heatRate = 0;
    }
}

double Cylinder::wallHeat(const SliderCrank& sc, const CombustionModel& cm, double Sp, double dt) {
    const double deg = phi / kDeg;
    const bool closed = deg > 580 || deg < 130;
    double w = (closed ? 2.28 : 6.18) * Sp;
    if (deg < 130 && pIvc > 1e4) {
        const double pm = pIvc * std::pow(VIvc / V, 1.32);
        w += 3.24e-3 * sc.Ap * 2 * sc.R * TIvc / (pIvc * VIvc) * std::max(0.0, p - pm);
    }
    const double B = std::sqrt(sc.Ap * 4 / kPi);
    // Woschni: h = 3.26 B^-0.2 p^0.8 T^-0.55 w^0.8 with p in kPa, evaluated in logarithms
    const double h = cm.woschni * 3.26 * std::exp(0.8 * std::log(p * 1e-3 * (w + 0.5)) - 0.55 * std::log(T) - 0.2 * std::log(B));
    const double aHead = 0.80 * sc.Ap, aEx = 0.30 * sc.Ap, aPist = 1.08 * sc.Ap, aLin = kPi * B * (0.0065 + x);
    const double qh = h * aHead * (T - TwHead), qe = h * aEx * (T - TwExV), qp = h * aPist * (T - TwPiston), ql = h * aLin * (T - TwLiner);
    qHead += qh * dt; qExV += qe * dt; qPiston += qp * dt; qLiner += ql * dt;
    return qWall = qh + qe + qp + ql;
}

}  // namespace v10
