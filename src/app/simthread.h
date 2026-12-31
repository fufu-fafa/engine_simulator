#pragma once
#include <SDL3/SDL.h>
#include <atomic>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>
#include "snapshot.h"

namespace app {

// Runs the engine on its own thread. The audio queue is the clock: whenever less than ~45 ms of sound is waiting,
// another block is simulated, so picture and sound stay locked to the physics.
class SimThread {
public:
    explicit SimThread(const v10::EngineSpec& spec);
    ~SimThread();
    SimThread(const SimThread&) = delete;
    SimThread& operator=(const SimThread&) = delete;

    void start(bool audio);
    void stop();

    // Everything the user can set. Copied into the engine once per block.
    struct Settings {
        v10::Controls ctl;
        double timeScale = 1;          // 1 = real time, 0 = paused
        double volume = 0.7;
        bool leveler = true;           // off: one fixed gain, so that every change in loudness is the engine's own
        double room = 0.35;
        v10::Listener ear;
        double cyclic = 0.055, octane = 100;
        int solver = 0;                // 0 automatic, 1 full (48 kHz), 2 light (32 kHz)
        v10::ExhaustFit exhaust = v10::ExhaustFit::Stock;
        bool matched = false;          // with headers and a map made for that exhaust
    };
    void set(const Settings& s) { std::lock_guard<std::mutex> l(m_); set_ = s; }
    void crank();                       // turn the key: ignition on, starter until it fires
    void key(bool on);                  // ignition only
    void restart(bool warm);            // stop the engine and set all temperatures to warm or ambient
    void rebuild(const v10::EngineSpec& s);
    void shift(int gear);
    void startSweep();

    bool latest(std::unique_ptr<Snapshot>& s);         // swaps in the newest snapshot; false if nothing new
    std::vector<v10::DynoPoint> dyno() const { std::lock_guard<std::mutex> l(m_); return dyno_; }
    void waveform(std::vector<float>& out, size_t n) const;     // most recent mono samples in Pa
    bool ignition() const { return ignition_; }
    bool cranking() const { return cranking_; }
    bool hasAudio() const { return stream_ != nullptr; }
    double load() const { return load_; }
    bool light() const { return light_; }               // the 32 kHz solver is in use
    int underruns() const { return underruns_; }        // times the audio device ran dry

private:
    void run();
    void block();
    mutable std::mutex m_;
    Settings set_, s0_;                                 // as set by the window; as used in the last block
    std::unique_ptr<v10::Engine> eng_;
    std::unique_ptr<v10::Acoustics> ac_;
    v10::LoudnessRider ride_;
    SDL_AudioStream* stream_ = nullptr;
    std::thread th_;
    std::atomic<bool> quit_{false}, ignition_{false}, cranking_{false};
    std::atomic<double> load_{0};
    std::atomic<int> underruns_{0};
    std::atomic<bool> light_{false};
    int starved_ = 0;
    std::vector<v10::Pipe> ref_;                        // full-resolution pipe layout of the engine as sold, shared with the 3D model
    void create(const v10::EngineSpec& s, bool light);
    double duck_ = 0, duckTo_ = 1;                      // short fades around anything that interrupts the sound
    int hush_ = 0;                                      // blocks to stay silent after a change of exhaust
    v10::EngineSpec sold_;                              // the engine with the headers and the map it was sold with
    void refit(bool light, v10::ExhaustFit exhaust, bool matched);
    void queue(std::function<void()> f, bool quiet = false);
    std::vector<std::function<void()>> todo_, quiet_;   // commands, executed between blocks; quiet_ waits for a fade
    std::unique_ptr<Snapshot> ready_, spare_;
    bool fresh_ = false;
    std::vector<v10::DynoPoint> dyno_;
    std::vector<float> peak_;
    std::vector<float> ring_ = std::vector<float>(16384, 0.0f);
    size_t ringPos_ = 0;
    double phase_ = 0, crankT_ = 0;
    float a0_[2]{}, a1_[2]{};
    float smooth_[2]{};
    double fade_ = 0;
    int sinceSnap_ = 0;
};

}  // namespace app
