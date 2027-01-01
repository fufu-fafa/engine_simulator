#include "engine.h"

namespace v10 {

const EcuMap kLfaMap = {
    // Air measured by tools/airmap.cpp. At the smallest openings above 2,000 rpm the engine misfires and the reading counts
    // unburned air twice, so those corner values are smoothed by hand.
    false, {700, 1000, 1500, 2200, 3200, 4500, 6000, 7500, 9000},
    {0.0, 0.004, 0.010, 0.022, 0.045, 0.085, 0.15, 0.28, 0.55, 1.0},
    {{0.119, 0.190, 0.267, 0.336, 0.491, 0.749, 0.822, 0.824, 0.825, 0.825},
     {0.090, 0.136, 0.218, 0.297, 0.403, 0.615, 0.804, 0.814, 0.814, 0.813},
     {0.064, 0.093, 0.150, 0.261, 0.343, 0.489, 0.743, 0.835, 0.840, 0.840},
     {0.066, 0.086, 0.106, 0.197, 0.300, 0.400, 0.582, 0.840, 0.845, 0.845},
     {0.060, 0.082, 0.098, 0.130, 0.259, 0.342, 0.474, 0.785, 0.893, 0.897},
     {0.055, 0.072, 0.088, 0.112, 0.201, 0.302, 0.408, 0.643, 0.983, 0.970},
     {0.060, 0.076, 0.089, 0.102, 0.152, 0.272, 0.350, 0.533, 0.955, 1.021},
     {0.070, 0.080, 0.090, 0.104, 0.130, 0.239, 0.315, 0.490, 0.890, 1.058},
     {0.066, 0.076, 0.086, 0.098, 0.130, 0.207, 0.286, 0.438, 0.795, 1.007}},
    {500, 1000, 2000, 3000, 4500, 6000, 7500, 9000, 11000}, {8, 14, 20, 23, 25, 27, 29, 31, 32},
    // Lobe centres from tools/calibrate.cpp
    {1000, 2000, 3000, 4000, 5000, 6000, 7000, 8000, 9000}, {112, 108, 98, 92, 92, 100, 108, 113, 118}, {120, 120, 119, 114, 110, 117, 116, 108, 108},
    7500, 1.0, 1.0};

const EcuMap kMiataMap = {
    // Air measured by tools/airmap.cpp; smoothed by hand at the smallest openings at 8,000 rpm
    true, {700, 1000, 1500, 2200, 3200, 4500, 5800, 6600, 8000},
    {0.10, 0.18, 0.28, 0.40, 0.52, 0.64, 0.75, 0.85, 0.94, 1.0},
    {{0.048, 0.104, 0.190, 0.296, 0.412, 0.529, 0.641, 0.748, 0.880, 0.963},
     {0.039, 0.105, 0.198, 0.308, 0.422, 0.543, 0.657, 0.765, 0.869, 0.930},
     {0.032, 0.114, 0.209, 0.331, 0.457, 0.572, 0.684, 0.799, 0.910, 0.999},
     {0.033, 0.112, 0.213, 0.331, 0.456, 0.563, 0.670, 0.792, 0.918, 1.010},
     {0.019, 0.096, 0.204, 0.330, 0.470, 0.588, 0.706, 0.832, 0.954, 1.028},
     {0.035, 0.137, 0.243, 0.370, 0.505, 0.648, 0.783, 0.926, 1.046, 1.116},
     {0.011, 0.144, 0.264, 0.426, 0.571, 0.723, 0.863, 0.990, 1.105, 1.178},
     {0.004, 0.133, 0.266, 0.426, 0.574, 0.726, 0.865, 0.990, 1.102, 1.173},
     {0.004, 0.120, 0.240, 0.380, 0.515, 0.650, 0.774, 0.882, 0.979, 1.041}},
    {500, 1000, 2000, 3000, 4500, 5400, 6600, 8000, 9000}, {8, 14, 20, 23, 25, 26, 28, 30, 31},
    // Lobe centres from tools/calibrate.cpp; the small lobes hand over to the big ones at 4,500 rpm
    {1000, 2000, 3000, 4000, 4450, 4550, 5300, 6800, 7700}, {100, 90, 88, 88, 90, 86, 97, 115, 121}, {113, 113, 113, 113, 113, 113, 113, 113, 113},
    6800, 1.7, 0.3};      // a wide throttle needs little opening at idle; and the air follows its throttle a third of a second late at idle: learning any faster, it hunts

const EcuMap kV4rMap = {
    // Air measured by tools/airmap.cpp; smoothed by hand at the smallest openings, as above
    false, {1200, 2000, 3500, 5500, 7500, 9500, 11500, 14000, 16500},
    {0.0, 0.004, 0.010, 0.022, 0.045, 0.085, 0.15, 0.28, 0.55, 1.0},
    {{0.110, 0.210, 0.370, 0.474, 0.609, 0.763, 0.791, 0.801, 0.806, 0.806},
     {0.090, 0.160, 0.260, 0.420, 0.516, 0.681, 0.804, 0.808, 0.809, 0.809},
     {0.075, 0.115, 0.173, 0.293, 0.453, 0.553, 0.738, 0.818, 0.818, 0.819},
     {0.068, 0.095, 0.134, 0.197, 0.374, 0.503, 0.648, 0.897, 0.897, 0.897},
     {0.065, 0.085, 0.108, 0.175, 0.296, 0.472, 0.577, 0.843, 0.945, 0.945},
     {0.065, 0.082, 0.103, 0.150, 0.241, 0.438, 0.537, 0.763, 1.019, 1.057},
     {0.064, 0.075, 0.088, 0.130, 0.198, 0.380, 0.483, 0.660, 1.040, 1.176},
     {0.068, 0.078, 0.090, 0.124, 0.200, 0.339, 0.490, 0.651, 1.050, 1.204},
     {0.070, 0.080, 0.092, 0.127, 0.205, 0.375, 0.520, 0.649, 0.984, 1.170}},
    {500, 1500, 3000, 5000, 7500, 10000, 12500, 15000, 17000}, {8, 14, 24, 36, 44, 46, 47, 50, 52},
    // The camshafts are fixed; the phasers that this table steers are not there
    {1000, 3000, 5000, 7000, 9000, 11000, 13000, 15000, 17000}, {110, 110, 110, 110, 110, 110, 110, 110, 110}, {106, 106, 106, 106, 106, 106, 106, 106, 106},
    13000, 0.30, 0.35};

const EcuMap kS1000rrMap = {
    // Air measured by tools/airmap.cpp; smoothed by hand at the smallest openings, as above
    false, {1200, 2000, 3500, 5500, 7500, 9500, 11000, 13000, 14600},
    {0.0, 0.004, 0.010, 0.022, 0.045, 0.085, 0.15, 0.28, 0.55, 1.0},
    {{0.120, 0.192, 0.319, 0.434, 0.548, 0.768, 0.915, 0.928, 0.930, 0.930},
     {0.090, 0.135, 0.206, 0.360, 0.469, 0.621, 0.882, 0.971, 0.981, 0.982},
     {0.082, 0.104, 0.170, 0.228, 0.401, 0.498, 0.676, 0.969, 0.992, 0.990},
     {0.072, 0.094, 0.131, 0.190, 0.300, 0.437, 0.546, 0.832, 1.016, 0.996},
     {0.064, 0.079, 0.096, 0.130, 0.223, 0.406, 0.496, 0.714, 1.084, 1.147},
     {0.066, 0.079, 0.094, 0.124, 0.246, 0.351, 0.466, 0.659, 1.053, 1.148},
     {0.066, 0.078, 0.090, 0.112, 0.193, 0.313, 0.435, 0.587, 0.986, 1.212},
     {0.064, 0.074, 0.084, 0.102, 0.175, 0.268, 0.409, 0.542, 0.952, 1.213},
     {0.062, 0.071, 0.081, 0.098, 0.160, 0.248, 0.419, 0.540, 0.863, 1.142}},
    {500, 1500, 3000, 5000, 7500, 10000, 12000, 13500, 15000}, {8, 14, 22, 32, 40, 43, 45, 47, 49},
    // Neither camshaft can be turned against the crank; the phasers that this table steers are not there
    {1000, 3000, 5000, 7000, 9000, 11000, 13000, 14000, 15000}, {101, 101, 101, 101, 101, 101, 101, 101, 101}, {109, 109, 109, 109, 109, 109, 109, 109, 109},
    // Much air for a late spark and for thick oil; and with so little flywheel, gone after any harder the speed hunts. In the
    // cold there is little old gas about to slow the burning: a spark as early as the warm engine likes would hold the crank back
    12500, 0.80, 0.60, 0.25, 0.04, true, true, true};

const EcuMap kCa2006Map = {
    // Air measured by tools/airmap.cpp; smoothed by hand at the smallest openings, as above
    false, {2500, 4000, 6000, 8500, 11000, 13500, 16000, 18000, 19900},
    {0.0, 0.004, 0.010, 0.022, 0.045, 0.085, 0.15, 0.28, 0.55, 1.0},
    {{0.120, 0.150, 0.200, 0.305, 0.424, 0.578, 0.804, 0.853, 0.854, 0.854},
     {0.095, 0.120, 0.155, 0.220, 0.371, 0.456, 0.594, 0.681, 0.639, 0.637},
     {0.080, 0.100, 0.125, 0.165, 0.280, 0.392, 0.497, 0.733, 0.740, 0.723},
     {0.072, 0.082, 0.100, 0.145, 0.213, 0.375, 0.470, 0.717, 0.915, 0.888},
     {0.068, 0.076, 0.092, 0.140, 0.233, 0.334, 0.456, 0.672, 1.035, 1.058},
     {0.066, 0.074, 0.088, 0.125, 0.211, 0.290, 0.432, 0.608, 1.040, 1.202},
     {0.066, 0.074, 0.086, 0.115, 0.200, 0.250, 0.391, 0.503, 0.889, 1.267},
     {0.066, 0.074, 0.084, 0.105, 0.180, 0.250, 0.393, 0.523, 0.920, 1.247},
     {0.066, 0.074, 0.083, 0.100, 0.165, 0.262, 0.380, 0.509, 0.841, 1.254}},
    {1000, 3000, 5000, 8000, 11000, 14000, 16500, 18500, 20000}, {10, 30, 47, 45, 45, 48, 48.5, 49.5, 50.5},
    // No camshaft of that year may be turned; the phasers that this table steers are not there
    {1000, 3000, 5000, 7000, 9000, 11000, 14000, 17000, 20000}, {113, 113, 113, 113, 113, 113, 113, 113, 113}, {113, 113, 113, 113, 113, 113, 113, 113, 113},
    // Next to no flywheel, and camshafts that let a third of the old gas back in: a late spark holds the torque that catches it when the revs sag
    15000, 1.60, 0.40, 0.30, 0.0, true, true};

// Headers and maps to match each exhaust: the stock one, the racing one, the straight pipes. All of it from tools/match.cpp, which looks at
// full load only; headers within what can be laid out around the engine
const ExhaustMatch kLfaMatch[3] = {
    {0.7714, 0.04200, 0.00000, 0.0000, 0.00000, 0, 0, {1.000, 1.000, 0.966, 0.980, 0.970, 0.979, 0.947, 0.977, 0.964},
     {{1000, 1500, 2000, 2500, 3000, 3500, 4000, 4500, 5000, 5500, 6000, 6500, 7000, 7500, 8000, 8500, 9000},
      {112, 104, 98, 98, 98, 88, 88, 88, 98, 98, 98, 99, 108, 108, 109, 118, 117},
      {120, 120, 119, 118, 116, 104, 104, 104, 116, 116, 117, 116, 115, 104, 104, 104, 104}}},
    {0.6366, 0.04300, 0.00000, 0.0000, 0.00000, 0, 0, {1.000, 1.000, 1.019, 1.031, 1.055, 1.000, 1.007, 0.996, 0.979},
     {{1000, 1500, 2000, 2500, 3000, 3500, 4000, 4500, 5000, 5500, 6000, 6500, 7000, 7500, 8000, 8500, 9000},
      {112, 98, 88, 88, 88, 88, 88, 88, 88, 88, 88, 96, 100, 102, 108, 108, 110},
      {120, 116, 92, 96, 92, 104, 104, 92, 104, 104, 103, 104, 104, 104, 104, 104, 104}}},
    {0.7459, 0.04200, 0.00000, 0.0000, 0.00000, 0, 0, {1.000, 1.000, 1.035, 1.015, 1.044, 1.001, 1.043, 0.992, 0.974},
     {{1000, 1500, 2000, 2500, 3000, 3500, 4000, 4500, 5000, 5500, 6000, 6500, 7000, 7500, 8000, 8500, 9000},
      {112, 88, 88, 108, 88, 88, 88, 88, 88, 88, 88, 98, 98, 100, 110, 118, 118},
      {120, 93, 99, 128, 104, 92, 96, 110, 92, 96, 105, 104, 104, 104, 104, 104, 104}}}};
const ExhaustMatch kMiataMatch[3] = {
    {0.4300, 0.03950, 0.03950, 0.3179, 0.06060, 4500, 0, {1.000, 1.000, 1.018, 0.987, 0.947, 0.956, 0.966, 0.981, 0.989},
     {{1000, 1500, 2000, 2500, 3000, 3500, 4000, 4450, 4550, 5000, 5500, 6000, 6500, 7000, 7500, 8000, 8500},
      {100, 80, 80, 91, 92, 86, 83, 82, 84, 90, 98, 105, 109, 115, 122, 122, 122},
      {113, 113, 113, 113, 113, 113, 113, 113, 113, 113, 113, 113, 113, 113, 113, 113, 113}}},
    {0.4300, 0.03950, 0.03950, 0.2900, 0.06200, 4500, 0, {1.000, 1.000, 1.006, 0.984, 0.953, 0.941, 0.968, 0.983, 0.990},
     {{1000, 1500, 2000, 2500, 3000, 3500, 4000, 4450, 4550, 5000, 5500, 6000, 6500, 7000, 7500, 8000, 8500},
      {100, 80, 80, 86, 89, 86, 86, 86, 91, 93, 98, 104, 108, 115, 122, 122, 122},
      {113, 113, 113, 113, 113, 113, 113, 113, 113, 113, 113, 113, 113, 113, 113, 113, 113}}},
    {0.4385, 0.03950, 0.03950, 0.3143, 0.06200, 4500, 0, {1.000, 1.000, 0.967, 1.019, 0.930, 0.962, 0.955, 0.986, 0.988},
     {{1000, 1500, 2000, 2500, 3000, 3500, 4000, 4450, 4550, 5000, 5500, 6000, 6500, 7000, 7500, 8000, 8500},
      {100, 80, 80, 81, 98, 86, 81, 80, 84, 92, 98, 105, 107, 115, 122, 122, 122},
      {113, 113, 113, 113, 113, 113, 113, 113, 113, 113, 113, 113, 113, 113, 113, 113, 113}}}};
const ExhaustMatch kV4rMatch[3] = {
    {0.4310, 0.03213, 0.00000, 0.4302, 0.05895, 0, 13300, {1.000, 1.000, 0.966, 0.983, 0.944, 0.940, 0.933, 0.939, 0.952}},
    {0.4349, 0.03274, 0.00000, 0.4874, 0.05486, 0, 13300, {1.000, 1.000, 1.069, 0.961, 0.917, 0.941, 0.941, 0.951, 0.955}},
    {0.4760, 0.03591, 0.00000, 0.4703, 0.05900, 0, 12900, {1.000, 1.000, 1.003, 0.983, 0.947, 0.901, 0.915, 0.938, 0.948}}};
const ExhaustMatch kS1000rrMatch[3] = {
    {0.4695, 0.03153, 0.00000, 0.3078, 0.05376, 9375, 10875, {1.000, 1.000, 0.989, 0.983, 0.947, 1.028, 0.977, 0.957, 0.980}},
    {0.4400, 0.03581, 0.00000, 0.2943, 0.05900, 9375, 10875, {1.000, 1.000, 0.976, 0.995, 0.958, 1.033, 0.979, 0.976, 0.992}},
    {0.4418, 0.03368, 0.00000, 0.2907, 0.05900, 9375, 12375, {1.000, 1.000, 0.966, 0.988, 0.969, 1.008, 0.998, 0.975, 0.987}}};

double Ecu::plateArea(double open) {
    // Butterfly in a round bore: closed at 7 degrees, shaft and plate block part of the bore when open.
    const double a = (7.0 + 81.0 * clampv(open, 0.0, 1.0)) * kDeg;
    return 0.0007 + 0.905 * std::max(0.0, 1.0 - std::cos(a) / std::cos(7.0 * kDeg));
}

double Ecu::airMap(const EcuMap& map, double load, double rpm) {
    const auto& R = map.airRpm;
    const auto& O = map.airLoad;
    const auto& M = map.air;
    const double below = map.byPressure ? clampv(load / O[0], 0.0, 1.0) : 1.0;       // less pressure than any in the table: in proportion
    rpm = clampv(rpm, R[0], R[8] - 1e-6);
    load = clampv(load, O[0], 1.0 - 1e-9);
    int i = 0, j = 0;
    while (rpm >= R[i + 1]) ++i;
    while (load >= O[j + 1]) ++j;
    const double u = (rpm - R[i]) / (R[i + 1] - R[i]), v = (load - O[j]) / (O[j + 1] - O[j]);
    return below * lerpv(lerpv(M[i][j], M[i][j + 1], v), lerpv(M[i + 1][j], M[i + 1][j + 1], v), u);
}

double Ecu::airOf(const EngineSpec& s, double load, double rpm) {
    const double a = airMap(*s.map, load, rpm);
    // Behind nearly closed throttles an engine draws the same air whatever its exhaust
    return s.match ? a * lerpv(1.0, interp(s.map->airRpm, s.match->air, rpm), smooth01((load - 0.15) / 0.45)) : a;
}

double Ecu::speed(const Engine& e) const {
    const double now = e.rpm();
    if (!e.spec.lightCrank() || now < 700 || now > std::max(5000.0, 2.0 * e.spec.idleRpm)) return now;
    const int n = e.spec.evenBangs();
    const double span = fired[0] - fired[n];
    return fired[n] <= 0 || e.time - fired[0] > 0.75 * span ? now : 120.0 * n / e.spec.cylinders / std::max(span, 1e-3);
}

double Ecu::plannedFuel(const Engine& e, int c) const {
    if (fuelCut || !e.ctl.ignition || e.ctl.cylOff[c]) return 0.0;
    const double full = e.ctl.pAmb / (kRAir * e.ctl.Tamb) * e.spec.sweptVol(), rpm = std::max(120.0, speed(e));
    const EcuMap& map = *e.spec.map;
    // Where will the plates be, or the pressure in the manifold, when this cylinder's intake valves close?
    const double t = wrapPos(555.0 * kDeg - e.cyl[c].phi, 4 * kPi) / kDeg / (6.0 * rpm);
    const double move = (throttleCmd - throttle) * (1.0 - std::exp(-t / 0.018));
    double ahead = throttle + clampv(move, -t / 0.085, t / 0.085);
    if (map.byPressure) {        // the sensor is late to tell of a throttle snapped open, but the ECU knows where its plate is going
        const double plate = 1.5 * clampv(move, 0.0, t / 0.085) * std::min(1.0, 2500.0 / rpm);
        ahead = manifold + clampv(std::max(manifoldRate * std::min(t, 0.05), plate), -0.25, std::max(0.0, 1.0 - manifold));
    }
    double air = full * airOf(e.spec, ahead, rpm) * (map.idleApart ? lerpv(airLearn[c], airLearnIdle[c], nearIdle(ahead)) : airLearn[c]);
    if (cranking > 0) air = 0.85 * full * std::min(1.0, airMap(map, ahead, 700) + 0.35);
    const double cold = clampv((330.0 - e.thermal.head[c]) / 60.0, 0.0, 1.0);
    const double want = air / (kAFs * lambdaTarget) * lambdaTrim[e.cyl[c].bank];
    // Film compensation: deposit fraction X, evaporation already on its way out of the film.
    const double X = 0.10 + 0.22 * cold, period = 120.0 / rpm, tau = 0.09 + 0.5 * cold;
    const double evap = e.film[c] * (1.0 - std::exp(-period / tau));
    // The film term above already covers wall wetting, so cranking needs only a little extra, soon withdrawn.
    const double prime = cranking > 0 ? 1.10 + 0.20 * cold * std::exp(-crankTime / 0.7) : 1.0;
    return clampv((want * prime - evap) / (1.0 - X), 0.0, 90e-6);
}

void Ecu::onCycle(Engine& e, int i) {
    const auto& L = e.cyl[i].last;
    // Every cylinder in its turn passes here at the same crank angle: time enough between two of them for a steady reading. Eight around a light crank
    // follow each other so closely that it matters which part of a divided step this is
    const bool close = e.spec.lightCrank() && e.spec.cylinders >= 8;
    const double at = e.time - (close ? e.unfinished : 0.0) - wrapSym(e.cyl[i].phi - 180.0 * kDeg, 4 * kPi) / std::max(e.omega, 1.0), took = std::max(at - strideAt, 1e-4), was = strideRpm;
    strideRpm = 120.0 / e.spec.cylinders / took;
    strideClimb = (strideRpm - was) / took;
    strideAt = at;
    if (e.spec.lightCrank()) {
        // Every bang jerks a crank this light along. What it is really doing only shows over a stretch in which they even out:
        // the last whole cycle, and the one before, if they come in pairs; the last two turns if they are evenly spread
        const int n = e.spec.evenBangs();
        for (int k = 2 * n; k > 0; --k) fired[k] = fired[k - 1];
        fired[0] = at;
        const double whole = 120.0 * n / e.spec.cylinders, now = std::max(fired[0] - fired[n], 1e-4), before = std::max(fired[n] - fired[2 * n], 1e-4);
        strideRpm = whole / now;
        strideClimb = (strideRpm - whole / before) / (0.5 * (now + before));
    }
    // (Air left over from a misfire brings its fuel with it: nothing to be learned from that)
    if (running && std::fabs(throttleCmd - throttle) < 0.004 && std::fabs(rpmRate) < 1500 * e.spec.jitter && L.air > 0 && !(L.misfire && (e.spec.map->byPressure || e.spec.map->idleApart))) {
        const double full = e.ctl.pAmb / (kRAir * e.ctl.Tamb) * e.spec.sweptVol();
        double& learned = e.spec.map->idleApart && nearIdle(throttle) > 0.5 ? airLearnIdle[i] : airLearn[i];
        learned += 0.12 * (clampv(L.air / (full * airOf(e.spec, e.spec.map->byPressure ? manifold : throttle, e.rpm())), 0.6, 1.6) - learned);
    }
    bestSpark[i] = !L.misfire && L.ca50 != 0 ? spark[i] + L.ca50 - 8.0 : 60.0;
    if (L.knock) knockRetard[i] = std::min(14.0, knockRetard[i] + 1.6);
    else knockRetard[i] = std::max(0.0, knockRetard[i] - 0.035);
    // Hold combustion phasing: 50 % burned near 8 degrees after TDC gives best torque.
    if (!L.misfire && L.ca50 != 0 && running && L.fuel > 0) {
        const double target = 8.0 + (load < 0.32 ? 20.0 * (0.32 - load) / 0.32 : 0.0) + (idles ? e.spec.idleLate : 0.0);
        double nudge = 0.16 * clampv(L.ca50 - target, -12.0, 12.0);
        // As long as the spark is held back against knock, nothing may advance it again
        if (e.spec.knockLimited && knockRetard[i] > 0.0) nudge = std::min(nudge, 0.0);
        trim[i] = clampv(trim[i] + nudge, -25.0, 25.0);
    } else if (L.misfire && e.spec.map->byPressure) {
        trim[i] -= 0.1 * std::max(0.0, trim[i]);       // a spark too early to find anything dense enough to light would stay so for good
    }
}

void Ecu::step(Engine& e, double dt) {
    const Controls& u = e.ctl;
    const EngineSpec& s = e.spec;
    const EcuMap& map = *s.map;
    const double rpm = Ecu::speed(e), Tc = e.thermal.mixT, idleAir = map.idleAir;
    const double cold = clampv((345.0 - Tc) / 55.0, 0.0, 1.0), frost = clampv((295.0 - Tc) / 25.0, 0.0, 1.0);
    running = u.ignition && rpm > s.selfRpm;
    cranking = u.starter && rpm < s.selfRpm ? 1 : 0;
    crankTime = cranking ? crankTime + dt : 0.0;
    if (running) sinceStart += dt;
    else if (rpm < 250 || cranking || !u.ignition) sinceStart = 0.0;       // an engine that is lugged down and recovers was not started anew

    // --- Limiter and overrun fuel cut ----------------------------------------------------------
    const bool last = u.mode == LoadMode::DynoHold || u.mode == LoadMode::DynoSweep || (u.mode == LoadMode::Road && e.car.gear == s.gearCount);
    const double lim = (u.limiter > 0 ? u.limiter : s.fuelCut) + (s.topCut > 0 && last ? s.topCut - s.fuelCut : 0.0);
    double smooth = 0.006 * (10.0 / s.cylinders);             // s; fewer cylinders, longer waves in the crank's speed
    if (s.lightCrank()) smooth *= 3.0;                        // and longer still with next to no flywheel
    rpmRate = lag(rpmRate, (rpm - rpmPrev) / dt, dt, smooth);
    rpmPrev = rpm;
    trend = lag(trend, rpmRate, dt, 0.12);
    // Fuel already in the ports burns for another cycle or two, so the cut anticipates the overshoot.
    // Few cylinders jerk the crank along so hard that it has to be timed from one firing to the next.
    const bool few = s.cylinders < 8 || s.lightCrank();
    double speed = rpm, climb = rpmRate, behind = 0.0;
    const double most = s.quickest;
    if (few) { speed = strideRpm; climb = strideClimb; behind = (s.lightCrank() ? 60.0 * s.evenBangs() / s.cylinders : 120.0 / s.cylinders) / std::max(rpm, 1000.0); }      // a mean over some stretch is half of that stretch old
    const double ahead = speed + clampv(climb, 0.0, most) * (s.cutLead + 150.0 / std::max(rpm, 1000.0) + behind);
    // The harder it climbed, the further the revs have to drop before the fuel returns, or it overshoots at every bounce.
    if (ahead > lim && !limiter) { limiter = true; limiterBand = few ? 60.0 + 0.020 * clampv(climb - 3000.0, 0.0, most) : 160.0; }
    else if (few) limiterBand = lag(limiterBand, 60.0, dt, 0.5);
    if ((few ? ahead : rpm) < lim - limiterBand) limiter = false;
    const bool closed = u.pedal < 0.012 && (u.mode == LoadMode::Neutral || u.mode == LoadMode::Road);
    // Fuel returns early enough for the air and the wall film to recover before the engine reaches idle speed. A plenum that
    // has been sucked empty takes longest, so there the throttle hardly closes below its idle position either.
    const double resume = s.idleRpm + 400.0 + 450 * cold + 0.24 * clampv(-rpmRate, 0.0, 6000.0);
    // Behind a single throttle a light pedal at speed can leave so little air in the cylinders that nothing would burn either.
    const bool starved = map.byPressure && manifold < (overrun ? 0.215 : 0.195), coast = closed || starved;
    if (coast && rpm > resume + 450 && sinceStart > 1.0) overrun = true;
    if (!coast || rpm < resume) overrun = false;
    // Changing down with the clutch open and the throttle shut there is no torque to cut, and an engine on its way to idle needs its fuel.
    // Once it is nearly there it has none to spare either, whatever gearbox or slip controller ask for
    if (map.idleApart && ((closed && e.car.clutch < 0.05) || rpm < idleTarget + 900.0)) torqueCut = 1.0;
    fuelCut = limiter || overrun || torqueCut < 0.05;

    // --- Throttles --------------------------------------------------------------------------------
    idleTarget = s.idleRpm + 620.0 * cold + 350.0 * std::exp(-sinceStart / 1.5) * (sinceStart > 0 ? 1 : 0);
    const double err = idleTarget - rpm;
    const bool idling = idles = closed && running && rpm < idleTarget + 900 && !overrun;
    // Once the clutch bites, the wheels have a say in the revs, and only what holds steady is worth learning from.
    const bool dragged = u.mode == LoadMode::Road && e.car.gear > 0 && e.car.clutch > 0.02;
    const bool settled = idling && std::fabs(trend) < (dragged ? 40.0 : err > -260.0 ? 900.0 : 200.0);     // a steady high idle must come down too
    // Integral action sets the air; a term on acceleration damps the lag between air and torque.
    // Revs already on their way down need no less air: learned away here, it is missing when they arrive.
    const bool falling = err < 0 && trend < -200.0;
    // Nor do revs hold steady that are just passing the crest of a blip
    shutFor = closed ? shutFor + dt : 0.0;
    const bool crest = map.careful && err < 0 && shutFor < 0.6;
    if (settled && !falling && !crest) idleTrim = clampv(idleTrim + map.idleLearn * 9.0e-5 * clampv(err, -250.0, 250.0) * dt, 0.001, 0.16);
    // Air against the drag of the clutch is lent, not learned: it goes back as soon as the revs are up again, or the
    // engine would drive the car on by itself.
    if (dragged && running) idleLoan = clampv(idleLoan + idleAir * (err > 0 ? 9.0e-5 : 3.0e-4) * clampv(err, -250.0, 250.0) * dt, 0.0, 0.05 * idleAir);
    else idleLoan = lag(idleLoan, 0.0, dt, 0.10);
    // A plenum takes a while to fill, so there the drag of a slipping clutch calls for air at once.
    const bool slips = dragged && e.car.wheel * e.car.ratio(s) < 0.9 * e.omega;
    const double bite = map.byPressure && slips ? 0.030 * std::min(1.5, e.car.clutchTorque / 30.0) * clampv(1.0 + err / 150.0, 0.0, 1.0) : 0.0;
    // Thick oil needs air of its own: feed-forward from the viscosity on the cylinder walls.
    const double thick = 0.052 * std::min(1.0, std::sqrt(e.thermal.viscosity(e.thermal.liner[s.cylinders / 2 - 1]) / 2.4)) - 0.004;
    // Few cylinders make the revs ripple. Well above idle that is no business of the throttle's.
    const double hold = (map.byPressure ? idleAir * clampv((idleTarget + 900.0 - rpm) / 400.0, 0.0, 1.0) : idleAir) * lerpv(map.idleEager, 1.0, frost);
    // The first turns fire on what the cylinders drew in while standing still. After that thick oil brakes harder than they can pull
    const double afterStart = map.startAir * frost * std::exp(-sinceStart);
    const double idleOpen = clampv(idleAir * (std::max(0.0, thick) + afterStart) + idleTrim + idleLoan + bite + hold * 2.6e-5 * clampv(err, map.byPressure ? -25.0 : -110.0, 700.0) - hold * 3.0e-6 * clampv(rpmRate, -2000.0, 2000.0), 0.0, 0.25);
    const double pedal = clampv(u.pedal, 0.0, 1.0);
    double cmd = cranking || (sinceStart < 0.12 && running) ? idleAir * (0.055 + 0.05 * cold) : idleOpen;
    cmd = std::max(cmd, idleOpen + (1.0 - idleOpen) * std::pow(pedal, 1.75));
    if (u.mode == LoadMode::DynoSweep) cmd = 1.0;
    if (!u.ignition) cmd = 0.0;
    // The slip controller may take away what the driver asks for, but not what the engine needs to run by itself
    const double least = map.careful ? std::min(cmd, idleOpen) : 0.0;
    if (u.mode == LoadMode::Road && torqueCut < 0.99) cmd = e.car.shifting() ? std::min(cmd, 0.10 + cmd * 0.5) : std::max(least, cmd * lerpv(0.12, 1.0, std::pow(torqueCut, 1.6)));
    if (u.throttleHold >= 0) cmd = u.throttleHold;
    throttleCmd = cmd;
    const double rateMax = dt / 0.085;            // full stroke in 85 ms
    throttle += clampv((throttleCmd - throttle) * (1.0 - std::exp(-dt / 0.018)), -rateMax, rateMax);

    // --- Load and mixture ---------------------------------------------------------------------------
    {   // the pressure sensor is read over a firing interval, or the ECU would chase the pulses
        const double was = manifold, tau = 0.5 * 120.0 / s.cylinders / std::max(rpm, 200.0);
        manifold = lag(manifold, 1.0 + e.src.plenumP / u.pAmb, dt, tau);
        manifoldRate = lag(manifoldRate, (manifold - was) / dt, dt, 2.0 * tau);
    }
    double air = 0;
    for (const auto& c : e.cylinders()) air += c.last.air / s.cylinders;
    const double full = u.pAmb / (kRAir * u.Tamb) * s.sweptVol();
    load = lag(load, air / full, dt, 0.03);
    double lt = 1.0;
    if (load > 0.72) lt = 1.0 - 0.125 * smooth01((load - 0.72) / 0.16);
    if (rpm > map.richRpm && load > 0.6) lt -= 0.015 * smooth01((rpm - map.richRpm) / 1000);
    lt -= 0.10 * cold;
    if (idles && s.idleLate > 0) lt -= 0.07;      // with so much old gas about, a little more fuel keeps the flame going
    lambdaTarget = u.lambda > 0 ? u.lambda : lt;
    for (int b = 0; b < s.banks; ++b) {
        // Oxygen sensors: closed loop once hot and in steady running.
        double m = 0; int n = 0;
        for (const auto& c : e.cylinders()) if (c.bank == b && c.last.fuel > 1e-7) { m += c.last.lambda; ++n; }
        if (n) lambdaMeas[b] = lag(lambdaMeas[b], m / n, dt, 0.06);
        if (running && !fuelCut && n == s.throws && sinceStart > 2.0 && std::fabs(throttleCmd - throttle) < 0.01 && std::fabs(rpmRate) < 2500 * s.jitter)
            lambdaTrim[b] = clampv(lambdaTrim[b] + dt * 1.1 * clampv(lambdaMeas[b] - lambdaTarget, -0.15, 0.15), 0.75, 1.3);
        else lambdaTrim[b] = lag(lambdaTrim[b], 1.0, dt, 3.0);
    }

    // --- Ignition --------------------------------------------------------------------------------------
    sparkBase = interp(map.sparkRpm, map.spark, rpm) + 16.0 * clampv(0.75 - load, 0.0, 0.6);
    for (int i = 0; i < s.cylinders; ++i) {
        double a = sparkBase + trim[i] - knockRetard[i] + u.sparkTrim;
        if (idling) {
            // The air already in a plenum cannot be taken back: a late spark is all that keeps it from running the revs up
            const double late = map.byPressure ? 0.15 * clampv(err + 60.0, -300.0, 0.0) : 0.0;
            a = clampv(a + 0.045 * clampv(err, -300.0, 300.0) - 0.0035 * clampv(rpmRate, -3000.0, 3000.0) + late, late < 0 ? -12.0 : 0.0, 42.0);
            if (map.idleBest) a = std::min(a, std::max(bestSpark[i], 0.0));
        }
        if (map.careful) {
            // Far more in this cylinder than the last time, because the throttle was snapped open, burns far quicker. Lit as early as the thin charges
            // of an idling engine, it is burned out before dead centre, and throws a crank back that is down to a few hundred rpm from squeezing it
            const double own = e.cyl[i].airTrap / full, more = clampv((own - e.cyl[i].last.air / full - 0.10) / 0.20, 0.0, 1.0);
            a = lerpv(a, std::min(a, interp(map.sparkRpm, map.spark, rpm) + 16.0 * clampv(0.75 - own, 0.0, 0.6) + std::min(trim[i], 0.0) - knockRetard[i] + u.sparkTrim), more);
        }
        if (cranking) a = clampv(-3.0 + 0.045 * (rpm - 80.0), -3.0, 10.0);       // at cranking speed the charge burns within a few degrees
        else if (s.jitter > 1.0 && rpm < s.kickRpm) a = std::min(a, std::max(-3.0, 0.024 * (rpm - 550.0)));                                     // a crank this light would be thrown back at any speed near this
        else if (map.byPressure && rpm < 800) a = std::min(a, std::max(-3.0, 0.030 * (rpm - 150.0)));      // lugged down that far, an early spark would throw the crank back
        if (torqueCut < 1.0) a = lerpv(-10.0, a, 0.3 + 0.7 * torqueCut);
        spark[i] = clampv(a, -15.0, 58.0);
        fuelCmd[i] = plannedFuel(e, i);
    }

    // --- VTEC: comes in on revs once the engine is warm and pulling, and lets go a little lower. ShiftCam goes by the revs alone ---
    if (s.shiftCam) vtec = running && rpm > s.vtecRpm - (vtec ? 150.0 : 0.0);
    else if (s.vtecRpm > 0) vtec = running && Tc > 333.0 && e.oilPressure > 1.8e5 && rpm > s.vtecRpm - (vtec ? 150.0 : 0.0) && load > (vtec ? 0.25 : 0.40);

    // --- Cam timing: hydraulic phasers need oil pressure and slew at a finite rate --------------------------
    const double hi = smooth01((load - 0.25) / 0.35);
    inTarget = lerpv(s.inPhaseMax - 4, s.match && s.match->turnsCams() ? interp(s.match->cams.rpm, s.match->cams.in, rpm) : interp(map.camRpm, map.inCam, rpm), hi);
    exTarget = lerpv(s.exPhaseMax - 4, s.match && s.match->turnsCams() ? interp(s.match->cams.rpm, s.match->cams.ex, rpm) : interp(map.camRpm, map.exCam, rpm), hi);
    if (rpm < 1300) { inTarget = lerpv(s.inPhaseMax, inTarget, hi); exTarget = lerpv(s.exPhaseMax, exTarget, hi); }
    if (u.inPhase > 0) inTarget = u.inPhase;
    if (u.exPhase > 0) exTarget = u.exPhase;
    inTarget = clampv(inTarget, s.inPhaseMin, s.inPhaseMax);
    exTarget = clampv(exTarget, s.exPhaseMin, s.exPhaseMax);
    const double slew = 230.0 * clampv((e.oilPressure - 0.8e5) / 2.0e5, 0.0, 1.0) * dt;
    inPhase += clampv(inTarget - inPhase, -slew, slew);
    exPhase += clampv(exTarget - exPhase, -slew, slew);

    // --- Flaps ------------------------------------------------------------------------------------------
    const double inletRpm = s.hornRpm > 0 ? s.hornRpm : s.secondaryPortRpm;     // the motorcycles have horns to raise instead
    double fx = exhaustFlap > 0.5 ? (rpm > s.exhaustValveRpm - 250) : (rpm > s.exhaustValveRpm);
    double fi = intakeFlap > 0.5 ? (rpm > inletRpm - 250) : (rpm > inletRpm);
    if (u.exhaustFlap >= 0) fx = u.exhaustFlap;
    exhaustFlap = clampv(exhaustFlap + clampv(fx - exhaustFlap, -dt / 0.25, dt / 0.25), 0.0, 1.0);
    intakeFlap = clampv(intakeFlap + clampv(fi - intakeFlap, -dt / 0.25, dt / 0.25), 0.0, 1.0);

    // --- Fans, secondary air --------------------------------------------------------------------------
    const double fc = u.fans >= 0 ? double(u.fans) : smooth01((Tc - s.fanOn) / 9.0);
    fanCmd[0] = fanCmd[1] = u.ignition || u.fans == 1 ? fc : 0.0;
    airPump = running && cold > 0.3 && sinceStart < 40.0 ? s.airPump : 0.0;
}

}  // namespace v10
