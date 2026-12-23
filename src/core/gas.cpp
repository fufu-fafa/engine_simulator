#include "gas.h"

namespace v10 {
namespace {

constexpr double kRu = 8.314462;

// NASA seven-coefficient polynomials: [0..6] for 200-1000 K, [7..13] for 1000-3500 K.
struct Nasa { double M; double a[14]; };
const Nasa kN2{28.0134e-3, {3.298677e+00, 1.4082404e-03, -3.963222e-06, 5.641515e-09, -2.444854e-12, -1.0208999e+03, 3.950372e+00,
                            2.92664e+00, 1.4879768e-03, -5.68476e-07, 1.0097038e-10, -6.753351e-15, -9.227977e+02, 5.980528e+00}};
const Nasa kO2{31.9988e-3, {3.78245636e+00, -2.99673416e-03, 9.84730201e-06, -9.68129509e-09, 3.24372837e-12, -1.06394356e+03, 3.65767573e+00,
                            3.28253784e+00, 1.48308754e-03, -7.57966669e-07, 2.09470555e-10, -2.16717794e-14, -1.08845772e+03, 5.45323129e+00}};
const Nasa kCO2{44.0095e-3, {2.35677352e+00, 8.98459677e-03, -7.12356269e-06, 2.45919022e-09, -1.43699548e-13, -4.83719697e+04, 9.90105222e+00,
                             3.85746029e+00, 4.41437026e-03, -2.21481404e-06, 5.23490188e-10, -4.72084164e-14, -4.87591660e+04, 2.27163806e+00}};
const Nasa kH2O{18.0153e-3, {4.19864056e+00, -2.03643410e-03, 6.52040211e-06, -5.48797062e-09, 1.77197817e-12, -3.02937267e+04, -8.49032208e-01,
                             3.03399249e+00, 2.17691804e-03, -1.64072518e-07, -9.70419870e-11, 1.68200992e-14, -3.00042971e+04, 4.96677010e+00}};
const Nasa kCO{28.0101e-3, {3.57953347e+00, -6.10353680e-04, 1.01681433e-06, 9.07005884e-10, -9.04424499e-13, -1.43440860e+04, 3.50840928e+00,
                            2.71518561e+00, 2.06252743e-03, -9.98825771e-07, 2.30053008e-10, -2.03647716e-14, -1.41518724e+04, 7.81868772e+00}};
const Nasa kH2{2.01588e-3, {2.34433112e+00, 7.98052075e-03, -1.94781510e-05, 2.01572094e-08, -7.37611761e-12, -9.17935173e+02, 6.83010238e-01,
                            3.33727920e+00, -4.94024731e-05, 4.99456778e-07, -1.79566394e-10, 2.00255376e-14, -9.50158922e+02, -3.20502331e+00}};

const Nasa kOH{17.0073e-3, {3.99201543e+00, -2.40131752e-03, 4.61793841e-06, -3.88113333e-09, 1.36411470e-12, 3.61508056e+03, -1.03925458e-01,
                            3.09288767e+00, 5.48429716e-04, 1.26505228e-07, -8.79461556e-11, 1.17412376e-14, 3.85865700e+03, 4.47669610e+00}};
const Nasa kNO{30.0061e-3, {4.21847630e+00, -4.63897600e-03, 1.10410220e-05, -9.33613540e-09, 2.80357700e-12, 9.84462300e+03, 2.28084640e+00,
                            3.26060560e+00, 1.19110430e-03, -4.29170480e-07, 6.94576690e-11, -4.03360990e-15, 9.92097460e+03, 6.36930270e+00}};

double hMol(const Nasa& s, double T) {   // J/mol, formation enthalpy included
    const double* a = T < 1000.0 ? s.a : s.a + 7;
    return kRu * T * (a[0] + T * (a[1] / 2 + T * (a[2] / 3 + T * (a[3] / 4 + T * a[4] / 5))) + a[5] / T);
}
double gMol(const Nasa& s, double T) {   // standard Gibbs energy at 1 atm
    const double* a = T < 1000.0 ? s.a : s.a + 7;
    const double sR = a[0] * std::log(T) + T * (a[1] + T * (a[2] / 2 + T * (a[3] / 3 + T * a[4] / 4))) + a[6];
    return hMol(s, T) - T * kRu * sR;
}

// Gasoline vapour heat capacity, J/(kg K).
double cpFuel(double T) {
    const double t = clampv(T, 250.0, 1500.0) / 1000.0;
    return (-24.078 + 256.63 * t - 201.68 * t * t + 64.75 * t * t * t + 0.5808 / (t * t)) * 4.184 / 0.1148;
}

}  // namespace

const Thermo& Thermo::get() { static const Thermo t; return t; }

double productsEnergy(double T, double atm, double& R) {
    // C8H15 + 11.75 (O2 + 3.773 N2) burned to equilibrium between CO2, CO, H2O, H2, OH, NO, O2 and N2.
    const double nC = 8.0, nW = 7.5, nN = 11.75 * 3.773, nO = 2 * nC + nW;
    const double mass = nC * kCO2.M + nW * kH2O.M + nN * kN2.M;
    double co = 0, w = nW, h2 = 0, oh = 0, no = 0, o2 = 0, N = nC + nW + nN;
    if (T > 1200.0) {
        const auto K = [&](double dG) { return std::exp(-dG / (kRu * T)); };
        const double gO2 = gMol(kO2, T), gH2 = gMol(kH2, T), gW = gMol(kH2O, T);
        const double k1 = K(gMol(kCO, T) + 0.5 * gO2 - gMol(kCO2, T));      // CO2 = CO + 1/2 O2
        const double k2 = K(gH2 + 0.5 * gO2 - gW);                          // H2O = H2 + 1/2 O2
        const double k3 = K(gMol(kOH, T) + 0.5 * gH2 - gW);                 // H2O = OH + 1/2 H2
        const double k4 = K(gMol(kNO, T) - 0.5 * gMol(kN2, T) - 0.5 * gO2); // 1/2 N2 + 1/2 O2 = NO
        double lo = 0.0, hi = 8.0;
        for (int it = 0; it < 60; ++it) {
            o2 = std::max(1e-12, 0.5 * (lo + hi));
            const double s = atm / N, x = std::sqrt(o2 * s);
            co = nC * k1 / (k1 + x);
            const double r2 = k2 / x, b = 0.5 * k3 / std::sqrt(r2 * s);     // hydrogen balance is quadratic in sqrt(H2O)
            const double q = (-b + std::sqrt(b * b + 4 * (1 + r2) * nW)) / (2 * (1 + r2));
            w = q * q; h2 = r2 * w; oh = 2 * b * q;
            no = k4 * std::sqrt(nN * o2);
            N = (nC - co) + co + w + h2 + oh + no + o2 + nN - 0.5 * no;
            (2 * (nC - co) + co + w + oh + no + 2 * o2 < nO ? lo : hi) = o2;
        }
    }
    R = N * kRu / mass;
    const double H = (nC - co) * hMol(kCO2, T) + co * hMol(kCO, T) + w * hMol(kH2O, T) + h2 * hMol(kH2, T) + oh * hMol(kOH, T) +
                     no * hMol(kNO, T) + (nN - 0.5 * no) * hMol(kN2, T) + o2 * hMol(kO2, T);
    return (H - N * kRu * T) / mass;
}

Thermo::Thermo() {
    double r0;
    const double uP0 = productsEnergy(298.15, 40.0, r0);
    auto air = [](double T) {
        const double n2 = 0.7905, o2 = 0.2095, m = n2 * kN2.M + o2 * kO2.M;
        return (n2 * hMol(kN2, T) + o2 * hMol(kO2, T) - kRu * T) / m;
    };
    const double uA0 = air(298.15);
    double uF = 0.0;   // integrate the fuel from kTmin and re-reference afterwards
    double fuelU[kN];
    for (int i = 0; i < kN; ++i) {
        fuelU[i] = uF;
        uF += (cpFuel(kTmin + (i + 0.5) * kDT) - kRFuel) * kDT;
    }
    const double x0 = (298.15 - kTmin) / kDT;
    const double uF0 = lerpv(fuelU[int(x0)], fuelU[int(x0) + 1], x0 - int(x0));
    for (int i = 0; i < kN; ++i) {
        const double T = kTmin + i * kDT;
        t_[i].uA = air(T) - uA0;
        t_[i].uP = productsEnergy(T, 40.0, t_[i].rP) - uP0;   // 40 atm: representative burned-gas pressure
        t_[i].uF = fuelU[i] - uF0 + kLHV;
    }
}

double nozzlePsi(double pr, double g) {
    const double crit = std::pow(2.0 / (g + 1.0), g / (g - 1.0));
    pr = clampv(pr, crit, 1.0);
    return std::sqrt(std::max(0.0, 2.0 * g / (g - 1.0) * (std::pow(pr, 2.0 / g) - std::pow(pr, (g + 1.0) / g))));
}

double laminarSpeed(double phi, double Tu, double p, double residual) {
    const double s0 = std::max(0.02, 0.305 - 0.549 * sqr(phi - 1.21));
    const double a = 2.18 - 0.8 * (phi - 1.0), b = -0.16 + 0.22 * (phi - 1.0);
    const double dil = std::max(0.0, 1.0 - 2.06 * std::pow(clampv(residual, 0.0, 0.6), 0.77));
    return s0 * std::pow(Tu / 298.0, a) * std::pow(p / 101325.0, b) * dil;
}

}  // namespace v10
