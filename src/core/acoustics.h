#pragma once
#include <array>
#include <vector>
#include "engine.h"
#include "layout.h"

namespace v10 {

struct Listener { P3 pos{-4.2, 0.9, 2.2}, right{0, 0, 1}; };

// Turns the simulated flows into sound at the listener.
//
// Every opening is a monopole: p(r, t) = rho0 / (4 pi r) dQ/dt (t - r / c0). The surge tank radiates through
// three panel modes at the frequencies the maker quotes for it (300, 450 and 600 Hz). Combustion and valve
// impacts reach the air through the ringing block. Sources are delayed, attenuated and reflected off the floor
// separately for each ear, so moving the camera changes the mix the way walking around the engine does.
class Acoustics {
public:
    Acoustics(const EngineSpec& s, double rate);
    // One solver step in, one stereo sample (pascals at the ears) out.
    void process(const SourceFrame& f, const Engine& e, float& left, float& right);
    void setListener(const Listener& l) { target_ = l; }
    void adopt(const Acoustics& o);        // takes over the sound still in the air from a model at another sample rate
    double room = 0.35;        // reverberant level of the test cell, 0..1
    double levelDb = 0;        // slow sound level at the listener, dB SPL

    enum Src { kTip0, kTip1, kTip2, kSnorkR, kSnorkL, kPlenum, kBlock, kFanR, kFanL, kCount };
    std::array<float, kCount> solo{};   // instantaneous source pressure at 1 m, for the meters

private:
    static constexpr int kLen = 8192;
    struct Biquad {
        float b0 = 0, b1 = 0, b2 = 0, a1 = 0, a2 = 0, z1 = 0, z2 = 0;
        void bandpass(double f, double q, double fs);
        void lowpass(double f, double q, double fs);
        void highpass(double f, double q, double fs);
        float operator()(float x) { const float y = b0 * x + z1; z1 = b1 * x - a1 * y + z2; z2 = b2 * x - a2 * y; return y; }
    };
    struct Path { float delay = 0, gain = 0; };
    double rate_;
    P3 pos_[kCount], out_;
    std::vector<float> buf_;                 // kCount rings of kLen samples
    int w_ = 0;
    float qPrev_[5]{};
    float hold_[kCount]{}; int glide_ = 0, glideLen_ = 1;      // after adopt(): sources glide from their last value
    Biquad panel_[3], block_[4], valve_[3], jet_[kMaxTips], hiss_, fanN_[2], dc_[2], shadow_[2];
    float tankVoice_, blockVoice_;
    Listener cur_, target_;
    Path path_[kCount][2][2];                // source, ear, direct / floor reflection
    float lpEar_[kCount][2]{}, lpCoef_[kCount][2]{};
    int tick_ = 0;
    double meanSq_ = 0;
    Rng rng_;
    double chain_ = 0, fanPh_[2]{};
    // Feedback delay network for the room
    std::array<std::vector<float>, 8> fdn_;
    std::array<int, 8> fi_{};
    std::array<float, 8> fl_{};
    void updatePaths();
};

// Maps sound pressure to digital full scale the way a sound engineer rides the fader: 60 dB of level range is
// squeezed into about 30. It gives way within 30 ms and recovers in 0.2 s: any slower, and whatever follows a loud pull
// swells up by itself. Switched off, the gain stays put, and only what is louder than the loudest is held back.
struct LoudnessRider {
    bool level = true;
    double loudest = 97;       // dB SPL that the fixed gain has room for: a full pull heard from beside the engine
    double env = 1e-3;
    float gain = 0;
    void process(float& l, float& r, double rate, double volume);
};

}  // namespace v10
