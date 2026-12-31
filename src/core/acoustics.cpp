#include "acoustics.h"

namespace v10 {

namespace { constexpr double kC0 = 343.0, kRho0 = 1.2; }

void Acoustics::Biquad::bandpass(double f, double q, double fs) {
    const double w = 2 * kPi * f / fs, a = std::sin(w) / (2 * q), d = 1 + a;
    b0 = float(a / d); b1 = 0; b2 = float(-a / d); a1 = float(-2 * std::cos(w) / d); a2 = float((1 - a) / d);
}
void Acoustics::Biquad::lowpass(double f, double q, double fs) {
    const double w = 2 * kPi * f / fs, a = std::sin(w) / (2 * q), d = 1 + a, c = std::cos(w);
    b0 = float((1 - c) / 2 / d); b1 = float((1 - c) / d); b2 = b0; a1 = float(-2 * c / d); a2 = float((1 - a) / d);
}
void Acoustics::Biquad::highpass(double f, double q, double fs) {
    const double w = 2 * kPi * f / fs, a = std::sin(w) / (2 * q), d = 1 + a, c = std::cos(w);
    b0 = float((1 + c) / 2 / d); b1 = float(-(1 + c) / d); b2 = b0; a1 = float(-2 * c / d); a2 = float((1 - a) / d);
}

Acoustics::Acoustics(const EngineSpec& s, double rate) : rate_(rate), buf_(size_t(kCount) * kLen, 0.0f), tankVoice_(float(s.tankVoice)), blockVoice_(float(s.blockVoice)) {
    const Layout L(s);
    out_ = L.out;
    for (int k = 0; k < kMaxTips; ++k) pos_[kTip0 + k] = L.outlet(k, s.straightPipe);
    pos_[kSnorkR] = L.snorkel[0]; pos_[kSnorkL] = L.snorkel[1];
    pos_[kPlenum] = L.plenum; pos_[kBlock] = L.block;
    pos_[kFanR] = L.radiator[0]; pos_[kFanL] = L.radiator[1];
    const double pf[3] = {300, 450, 600}, bf[4] = {820, 1650, 2700, 5200}, vf[3] = {3100, 4700, 7200};
    for (int i = 0; i < 3; ++i) panel_[i].bandpass(pf[i], 2.2, rate);
    for (int i = 0; i < 4; ++i) block_[i].bandpass(bf[i], 2.5, rate);
    for (int i = 0; i < 3; ++i) valve_[i].bandpass(vf[i], 9.0, rate);
    for (auto& j : jet_) j.bandpass(1500, 0.5, rate);
    hiss_.bandpass(3800, 0.6, rate);
    for (auto& n : fanN_) n.bandpass(650, 0.5, rate);
    for (auto& d : dc_) d.highpass(18, 0.707, rate);
    static const int len[8] = {1367, 1613, 1879, 2131, 2399, 2671, 2903, 3163};
    for (int i = 0; i < 8; ++i) fdn_[size_t(i)].assign(size_t(len[i] * rate / 48000), 0.0f);
    cur_ = target_;
    updatePaths();
}

void Acoustics::adopt(const Acoustics& o) {
    const double q = o.rate_ / rate_;                       // old samples per new one
    for (int s = 0; s < kCount; ++s) {                      // what each source sent out during the last tenths of a second
        float* n = &buf_[size_t(s) * kLen]; const float* p = &o.buf_[size_t(s) * kLen];
        for (int k = 1; k < kLen && k * q < kLen - 2; ++k) {
            const int i = int(k * q); const float f = float(k * q - i);
            n[(w_ - k) & (kLen - 1)] = lerpv(p[(o.w_ - i) & (kLen - 1)], p[(o.w_ - i - 1) & (kLen - 1)], f);
        }
    }
    for (int s = 0; s < kCount; ++s) hold_[s] = o.buf_[size_t(s) * kLen + size_t((o.w_ - 1) & (kLen - 1))];
    glide_ = glideLen_ = int(0.002 * rate_);
    for (size_t i = 0; i < 8; ++i) {                        // the room's reverberation
        const size_t m = fdn_[i].size(), n = o.fdn_[i].size();
        for (size_t k = 0; k < m; ++k) fdn_[i][(size_t(fi_[i]) + k) % m] = o.fdn_[i][(size_t(o.fi_[i]) + std::min(n - 1, size_t(double(k) * q))) % n];
    }
    fl_ = o.fl_; solo = o.solo; cur_ = o.cur_; target_ = o.target_; room = o.room; levelDb = o.levelDb; meanSq_ = o.meanSq_; rng_ = o.rng_; chain_ = o.chain_;
    std::copy(std::begin(o.qPrev_), std::end(o.qPrev_), qPrev_); std::copy(std::begin(o.fanPh_), std::end(o.fanPh_), fanPh_);
    for (int s = 0; s < kCount; ++s) for (int e = 0; e < 2; ++e) lpEar_[s][e] = o.lpEar_[s][e];
    updatePaths();
}

void Acoustics::updatePaths() {
    const double f = 0.04;     // glide, so camera moves do not click
    auto mix = [&](double& a, double b) { a += (b - a) * f; };
    mix(cur_.pos.x, target_.pos.x); mix(cur_.pos.y, target_.pos.y); mix(cur_.pos.z, target_.pos.z);
    mix(cur_.right.x, target_.right.x); mix(cur_.right.y, target_.right.y); mix(cur_.right.z, target_.right.z);
    const double floorY = -0.56;
    for (int s = 0; s < kCount; ++s)
        for (int ear = 0; ear < 2; ++ear) {
            const double o = ear ? 0.09 : -0.09;
            const P3 e{cur_.pos.x + o * cur_.right.x, cur_.pos.y + o * cur_.right.y, cur_.pos.z + o * cur_.right.z};
            for (int g = 0; g < 2; ++g) {
                const double sy = g ? 2 * floorY - pos_[s].y : pos_[s].y;
                const double dx = pos_[s].x - e.x, dy = sy - e.y, dz = pos_[s].z - e.z, r = std::sqrt(dx * dx + dy * dy + dz * dz);
                path_[s][ear][g].delay = float(clampv(r / kC0 * rate_, 1.0, double(kLen - 4)));
                path_[s][ear][g].gain = float((g ? 0.72 : 1.0) / std::max(r, 0.6));
                if (!g) {      // head shadow: the far ear loses treble
                    const double side = (dx * cur_.right.x + dy * cur_.right.y + dz * cur_.right.z) / std::max(r, 1e-3) * (ear ? 1 : -1);
                    double fc = side > 0 ? 18000.0 : 18000.0 * std::pow(0.16, -side);
                    if (s <= kTip2) {   // outlets beam high frequencies the way they point
                        const double back = ((e.x - pos_[s].x) * out_.x + (e.y - pos_[s].y) * out_.y + (e.z - pos_[s].z) * out_.z) / std::max(r, 1e-3);
                        fc = std::min(fc, 2600.0 + 13000.0 * smooth01(0.5 + 0.5 * back));
                    }
                    lpCoef_[s][ear] = float(1.0 - std::exp(-2 * kPi * fc / rate_));
                }
            }
        }
}

void Acoustics::process(const SourceFrame& f, const Engine& e, float& left, float& right) {
    if ((tick_++ & 63) == 0) updatePaths();
    float x[kCount]{};
    const float k = float(kRho0 / (4 * kPi) * rate_);
    for (int i = 0; i < kMaxTips; ++i) {
        const float d = f.tipQ[i] - qPrev_[i];
        qPrev_[i] = f.tipQ[i];
        const float U = std::fabs(f.tipU[i]) * (1.0f / 150.0f);
        x[kTip0 + i] = k * d + jet_[i](rng_.bi()) * 3.2f * U * U * U;       // turbulent flow noise rides on the pulses
    }
    for (int i = 0; i < 2; ++i) {
        const float d = f.snorkQ[i] - qPrev_[3 + i];
        qPrev_[3 + i] = f.snorkQ[i];
        x[kSnorkR + i] = k * d;
    }
    // Induction hiss: the power of a jet's noise goes with its cross-section, so the thin fast jets past nearly closed
    // plates stay well below the roar of open ones.
    const float ut = f.throttleU * (1.0f / 150.0f), jets = float(std::sqrt(Ecu::plateArea(e.ecu.throttle) / Ecu::plateArea(1.0)));
    x[kPlenum] = 0.0025f * tankVoice_ * (0.9f * panel_[0](f.plenumP) + panel_[1](f.plenumP) + 0.9f * panel_[2](f.plenumP)) + 0.25f * jets * hiss_(rng_.bi()) * std::min(2.0f, ut * ut);

    // Structure-borne noise: cylinder pressure rise and valve impacts exciting block, head and cover modes.
    const float cp = f.combustion * 0.18e-9f;     // block noise as it is heard through the insulation around a road car's engine
    float b = 0.55f * block_[0](cp) + 0.35f * block_[1](cp) + 0.20f * block_[2](cp) + 0.06f * block_[3](cp);       // insulation stops the high ones best
    const float hit = f.mechanical * 900.0f;
    b += 0.20f * valve_[0](hit) + 0.16f * valve_[1](hit) + 0.10f * valve_[2](hit);
    chain_ += e.omega / rate_ * 23.0;                                       // 23-tooth crank sprocket
    if (chain_ > 2 * kPi) chain_ -= 2 * kPi;
    const float n9 = float(e.omega / (9000 * kRpm));
    b += 0.035f * n9 * float(std::sin(chain_));
    if (e.starterTorque > 0) b += 0.22f * float(std::sin(chain_ * 5.0) + 0.5 * std::sin(chain_ * 10.0)) + 0.05f * rng_.bi();
    x[kBlock] = b * blockVoice_;
    for (int i = 0; i < 2; ++i) {
        const float fan = float(e.thermal.rad[i].fan);
        fanPh_[i] += 2 * kPi * 2600.0 / 60.0 * 9 * fan / rate_ * (i ? 1.013 : 1.0);
        if (fanPh_[i] > 2 * kPi) fanPh_[i] -= 2 * kPi;
        x[kFanR + i] = fan * fan * (0.10f * float(std::sin(fanPh_[i])) + 0.35f * fanN_[i](rng_.bi()));
    }

    float out[2]{}, send = 0;
    for (int s = 0; s < kCount; ++s) {
        float* q = &buf_[size_t(s) * kLen];
        if (glide_ > 0) x[s] = lerpv(x[s], hold_[s], float(glide_) / float(glideLen_));
        q[w_] = x[s];
        solo[size_t(s)] = x[s];
        send += x[s];
        for (int ear = 0; ear < 2; ++ear) {
            float v = 0;
            for (int g = 0; g < 2; ++g) {
                const Path& p = path_[s][ear][g];
                const int d = int(p.delay);
                const float fr = p.delay - float(d);
                const float a = q[(w_ - d) & (kLen - 1)], c = q[(w_ - d - 1) & (kLen - 1)];
                v += p.gain * (a + (c - a) * fr);
            }
            lpEar_[s][ear] += lpCoef_[s][ear] * (v - lpEar_[s][ear]);
            out[ear] += lpEar_[s][ear];
        }
    }
    if (glide_ > 0) --glide_;
    w_ = (w_ + 1) & (kLen - 1);

    // Room: eight delay lines with a Householder feedback matrix and treble damping.
    float t[8], sum = 0;
    for (size_t i = 0; i < 8; ++i) { t[i] = fdn_[i][size_t(fi_[i])]; fl_[i] += 0.32f * (t[i] - fl_[i]); sum += fl_[i]; }
    for (size_t i = 0; i < 8; ++i) {
        fdn_[i][size_t(fi_[i])] = 0.80f * (fl_[i] - 0.25f * sum) + 0.25f * send;
        if (++fi_[i] >= int(fdn_[i].size())) fi_[i] = 0;
    }
    const float wet = float(room) * 0.16f;
    out[0] += wet * (t[0] - t[2] + t[4] - t[6]);
    out[1] += wet * (t[1] - t[3] + t[5] - t[7]);
    left = dc_[0](out[0]);
    right = dc_[1](out[1]);
    meanSq_ += (0.5 * (left * left + right * right) - meanSq_) / (0.125 * rate_);
    if ((tick_ & 255) == 0) levelDb = 20 * std::log10(std::sqrt(meanSq_) / 20e-6 + 1e-9);
}

void LoudnessRider::process(float& l, float& r, double rate, double volume) {
    const double p = 0.5 * (double(l) * l + double(r) * r);
    env += (p - env) * (p > env ? 1.0 / (0.030 * rate) : 1.0 / (0.2 * rate));
    // Sound level, dB SPL. Below 65 dB the fader stays where it is: turned up further in the silence before a start, it
    // would bring out the noise of the still air and make a thump of the first turn of the starter.
    const double db = std::max(65.0, 10 * std::log10(env / 4e-10 + 1e-12));
    // Above 100 dB, where hardly anything but open pipes plays, there is little room left: more would only be clipped off.
    const double ride = -22.0 + 0.42 * (std::min(db, 100.0) - 80.0) + 0.20 * clampv(db - 100.0, 0.0, 35.0);
    const double want = level ? ride : std::min(db, loudest) - loudest - 9.0;       // dBFS
    const double g = std::pow(10.0, (want - db) / 20.0) / 20e-6;
    gain += float((g - gain) * 0.004);
    auto soft = [](float x) { const float a = std::fabs(x); return a < 0.6f ? x : std::copysign(0.6f + 0.38f * std::tanh((a - 0.6f) / 0.38f), x); };
    l = soft(l * gain * float(volume));
    r = soft(r * gain * float(volume));
}

}  // namespace v10
