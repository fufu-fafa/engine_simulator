#include "thermal.h"

namespace v10 {

void RadiatorCore::reset(double T) {
    for (auto& row : Tc) for (float& t : row) t = float(T);
    for (auto& row : Ta) for (float& t : row) t = float(T);
    Tout = airOut = T; heat = 0; fan = 0;
}

void RadiatorCore::step(const EngineSpec& s, double dt, double Q, double Tin, double Tamb, double ram, double rhoC) {
    const double face = s.radWidth * s.radHeight, cellV = 1.6e-3 / (kNX * kNY), aCell = face / (kNX * kNY);
    const double rhoCpAir = 353.0 / Tamb * 1006.0;
    const double vFan = 5.8 * fan;
    double qSum = 0, tSum = 0, aSum = 0, vSum = 0, tAir = 0;
    const double qr = Q / kNY;
    for (int j = 0; j < kNY; ++j) {
        double up = Tin;
        for (int i = 0; i < kNX; ++i) {
            // The fan only pulls through the disc it covers; ram air is uniform.
            const double x = (i + 0.5) / kNX - 0.5, y = ((j + 0.5) / kNY - 0.5) * s.radHeight / s.radWidth;
            const double r = std::sqrt(x * x + y * y) * s.radWidth;
            const double cover = clampv((0.5 * s.radHeight - r) / 0.02 + 0.5, 0.0, 1.0) * clampv((r - 0.045) / 0.02, 0.15, 1.0);
            const double vf = vFan * (0.25 + 1.0 * cover), v = std::sqrt(ram * ram + vf * vf) + 0.12;
            const double C = rhoCpAir * v * aCell, ntu = 1.38 * std::pow(8.0 / v, 0.45);
            const double e = 1.0 - std::exp(-ntu);
            const double T = Tc[j][i], q = C * e * (T - Tamb);
            Ta[j][i] = float(Tamb + e * (T - Tamb));
            const double Tn = T + dt * (qr / cellV * (up - T) - q / (rhoC * cellV));
            up = T;
            Tc[j][i] = float(Tn);
            qSum += q; vSum += v; tAir += Ta[j][i] * v; aSum += v;
        }
        tSum += up;
    }
    Tout = tSum / kNY; heat = qSum; faceVel = vSum / (kNX * kNY); airOut = tAir / aSum;
}

void ThermalSystem::reset(double Tc, double To, double Ta) {
    for (int i = 0; i < kCyl; ++i) {
        head[i] = Tc + 8; piston[i] = Tc + 15; liner[i] = Tc + 4; exValve[i] = Tc + 20;
        if (Tc < 300) head[i] = piston[i] = liner[i] = exValve[i] = Tc;
    }
    for (int b = 0; b < 2; ++b)
        for (int j = 0; j < kThrows; ++j) blockC[b][j] = headC[b][j] = Tc;
    for (int k = 0; k < kLine; ++k) { hotLine[k] = Ta + 0.97 * (Tc - Ta); coldLine[k] = Ta + 0.80 * (Tc - Ta); }
    mixT = pumpIn = wax = Tc;
    thermostat = clampv((Tc - s_.thermostatOpen) / (s_.thermostatFull - s_.thermostatOpen), 0.0, 1.0);
    for (auto& r : rad) r.reset(Ta + 0.80 * (Tc - Ta));
    oilTank = oilGallery = oilReturn = To;
    pressure = 101325; boil = coolantLost = 0; flow = radFlow = 0;
}

void ThermalSystem::step(const ThermalInputs& in, double dt) {
    const int n = std::max(1, int(std::ceil(dt / 0.008)));
    for (int k = 0; k < n; ++k) sub(in, dt / n);
}

void ThermalSystem::sub(const ThermalInputs& in, double dt) {
    const double rc = rhoC();
    // --- Pump against system resistance (all terms quadratic, so the operating point is closed form) ---
    const double nr = in.rpm / 9000.0, s = thermostat;
    const double rEng = 1.0, gRad = s / std::sqrt(0.8), gByp = (1.0 - 0.9 * s) / std::sqrt(1.1);
    const double rPar = 1.0 / sqr(std::max(0.05, gRad + gByp));
    const double rRef = 1.0 / sqr(1.0 / std::sqrt(0.8) + 0.1 / std::sqrt(1.1));
    flow = 7.2e-3 * nr * std::sqrt((0.8 + rEng + rRef) / (0.8 + rEng + rPar)) * (1.0 - 0.7 * boil) + 2e-6;
    radFlow = flow * gRad / (gRad + gByp);

    // --- Metal and engine-side coolant, one cell per cylinder, block front->rear then head rear->front ---
    const double qf = 0.35 + 0.65 * std::pow(clampv(flow / 7.2e-3, 0.0, 1.2), 0.6);
    const double vB = 0.35e-3, vH = 0.25e-3, qb = 0.5 * flow;
    qCoolant = 0;
    double qPistOil = 0;
    double outMix = 0;
    for (int b = 0; b < 2; ++b) {
        double up = pumpIn;
        for (int j = 0; j < kThrows; ++j) {
            const int i = 2 * j + b;
            const double fr = in.frictionPiston / kCyl;
            const double gL = 150.0 * qf, qLC = gL * (liner[i] - blockC[b][j]);
            const double qPL = 28.0 * (piston[i] - liner[i]);
            const double qPO = 15.0 * clampv(in.oilFlow / 9e-4, 0.05, 1.4) * (piston[i] - oilGallery);
            const double qVH = 3.4 * (exValve[i] - head[i]);
            const double gH = 95.0 * qf * (1.0 - 0.65 * boil), qHC = gH * (head[i] - headC[b][j]);
            piston[i] += dt * (in.qPiston[i] - qPL - qPO) / 270.0;
            liner[i] += dt * (in.qLiner[i] + 0.55 * fr + qPL - qLC) / 320.0;
            exValve[i] += dt * (in.qExV[i] - qVH) / 31.0;
            head[i] += dt * (in.qHead[i] + in.qPort[i] + qVH - qHC) / 900.0;
            const double t = blockC[b][j];
            blockC[b][j] += dt * (qb / vB * (up - t) + qLC / (rc * vB));
            up = t;
            qCoolant += qLC + qHC;
            qPistOil += qPO + 0.45 * fr;
            // The head cell of the same cylinder is updated in the return pass below.
            headC[b][j] += dt * qHC / (rc * vH);
        }
        for (int j = kThrows - 1; j >= 0; --j) {
            const double t = headC[b][j];
            headC[b][j] += dt * qb / vH * (up - t);
            up = t;
        }
        outMix += 0.5 * up;
    }
    mixT += (outMix - mixT) * (1.0 - std::exp(-dt * flow / 0.4e-3));

    // --- Thermostat: wax element with thermal lag and hysteresis-free linear lift ---
    wax += (mixT - wax) * (1.0 - std::exp(-dt / 7.0));
    thermostat = clampv((wax - s_.thermostatOpen) / (s_.thermostatFull - s_.thermostatOpen), 0.0, 1.0);

    // --- Long transfer pipes to the rear-mounted radiators ---
    const double vLine = 3.2e-3 / kLine;
    double up = mixT;
    for (double& t : hotLine) { const double o = t; t += dt * (radFlow / vLine * (up - t) - 0.35 * (t - in.Tamb) / (rc * vLine)); up = o; }
    double ret = 0;
    const double ram = 0.16 * in.airSpeed;
    qRad = 0;
    for (int k = 0; k < 2; ++k) {
        rad[k].fan = lag(rad[k].fan, in.fanCmd[k], dt, 0.7);
        rad[k].step(s_, dt, 0.5 * radFlow, up, in.Tamb, ram, rc);
        ret += 0.5 * rad[k].Tout;
        qRad += rad[k].heat;
    }
    up = ret;
    for (double& t : coldLine) { const double o = t; t += dt * (radFlow / vLine * (up - t) - 0.35 * (t - in.Tamb) / (rc * vLine)); up = o; }

    // --- Oil: tank -> heat exchanger in the vee -> gallery -> engine -> scavenge -> air cooler -> tank ---
    const double cOil = 850.0 * 2150.0, qo = std::max(1e-6, in.oilFlow);
    const double heatIn = in.frictionOil + qPistOil;
    qOil = heatIn;
    const double cq = cOil * qo;
    const double tMix = pumpIn + (mixT - pumpIn) * 0.2;                      // coolant seen by the exchanger
    const double eHx = 1.0 - std::exp(-1250.0 * std::pow(qo / 1.3e-3, 0.3) / cq);
    const double tHx = oilTank - eHx * (oilTank - tMix);
    qHx = cq * (oilTank - tHx);
    oilGallery += dt * (qo / 1.2e-3 * (tHx - oilGallery));
    oilReturn += dt * (qo / 3.0e-3 * (oilGallery - oilReturn) + heatIn / (cOil * 3.0e-3));
    const double uaAir = 90.0 + 950.0 * std::pow(clampv(in.airSpeed / 60.0, 0.0, 1.6), 0.6);
    const double open = clampv((oilReturn - 368.0) / 22.0, 0.03, 1.0);        // wax thermostat: oil below 95 C skips the cooler
    const double tAc = oilReturn - open * (1.0 - std::exp(-uaAir / (cq * open))) * (oilReturn - in.Tamb);
    qOilAir = cq * (oilReturn - tAc);
    oilTank += dt * (qo / 7.5e-3 * (tAc - oilTank));

    // --- Mix at the pump inlet: bypass flow, radiator return and heat from the oil exchanger ---
    const double fRad = radFlow / flow;
    const double tin = (1.0 - fRad) * mixT + fRad * up + qHx / (rc * std::max(flow, 1e-4));
    pumpIn += (tin - pumpIn) * (1.0 - std::exp(-dt * flow / 0.5e-3));

    // --- System pressure from coolant expansion against the gas cushion, relieved by the cap ---
    double mean = 0;
    for (int b = 0; b < 2; ++b) for (int j = 0; j < kThrows; ++j) mean += (blockC[b][j] + headC[b][j]) * 0.05;
    const double avg = 0.45 * mean + 0.3 * hotLine[kLine / 2] + 0.25 * coldLine[kLine / 2];
    const double dV = 5.0e-4 * (s_.coolantVol - coolantLost / 1040.0) * (avg - 293.15), gas = 1.6e-3 + coolantLost / 1040.0;
    pressure = in.pAmb * gas / std::max(0.3e-3, gas - dV) * (avg / 293.15);
    tsat = 380.9 + 9.2 * std::log(pressure / 101325.0) / std::log(1.35);
    if (pressure > in.pAmb + s_.capPressure) {
        pressure = in.pAmb + s_.capPressure;
        if (boil > 0.05) coolantLost = std::min(6.0, coolantLost + dt * 0.08 * boil);
    }
    double worst = -100;
    for (int b = 0; b < 2; ++b) for (int j = 0; j < kThrows; ++j) worst = std::max(worst, headC[b][j] - tsat);
    boil = lag(boil, clampv(worst / 8.0, 0.0, 1.0), dt, 1.5);
}

}  // namespace v10
