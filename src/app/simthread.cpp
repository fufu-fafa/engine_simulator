#include "simthread.h"
#include <chrono>
#ifdef __APPLE__
#include <pthread/qos.h>
#endif

namespace app {

using namespace v10;
constexpr int kBlock = 240;             // 5 ms at 48 kHz

SimThread::SimThread(const EngineSpec& spec) : ready_(std::make_unique<Snapshot>()), spare_(std::make_unique<Snapshot>()) {
    create(spec, false);
    capture(*eng_, *ready_, peak_, &ref_);
    fresh_ = true;
}

void SimThread::create(const EngineSpec& build, bool light) {
    sold_ = build.fitted(ExhaustFit::Stock, false);
    ref_ = Engine(sold_).net.pipes;
    const EngineSpec s = sold_.fitted(s0_.exhaust, s0_.matched);
    const double rate = light ? 32000.0 : 48000.0;
    eng_ = std::make_unique<Engine>(s, rate);
    ac_ = std::make_unique<Acoustics>(s, rate);
    light_ = light;
    phase_ = 0;
}

// Swaps the solver, the exhaust or headers and map in mid-run. The new one carries on from the very same state: gas in every pipe,
// cylinders, valves, crank angle, temperatures and the sound still in the air.
void SimThread::refit(bool light, ExhaustFit exhaust, bool matched) {
    const double rate = light ? 32000.0 : 48000.0;
    const EngineSpec s = sold_.fitted(exhaust, matched);
    if (s.exhaustFit != eng_->spec.exhaustFit || s.match != eng_->spec.match) {
        hush_ = 8;                                      // 40 ms, in which the gas and the leveler settle
        eng_->dyno.clear(); eng_->sweepRpm = 0;         // a power curve belongs to one exhaust: a sweep under way starts again
    }
    auto e = std::make_unique<Engine>(s, rate);
    e->adopt(*eng_);
    auto a = std::make_unique<Acoustics>(s, rate);
    a->adopt(*ac_);
    eng_ = std::move(e); ac_ = std::move(a);
    light_ = light;
    phase_ = 0;
}
SimThread::~SimThread() { stop(); }

void SimThread::start(bool audio) {
    if (audio && SDL_InitSubSystem(SDL_INIT_AUDIO)) {
        const SDL_AudioSpec sp{SDL_AUDIO_F32, 2, 48000};
        stream_ = SDL_OpenAudioDeviceStream(SDL_AUDIO_DEVICE_DEFAULT_PLAYBACK, &sp, nullptr, nullptr);
        if (stream_) SDL_ResumeAudioStreamDevice(stream_);
    }
    quit_ = false;
    th_ = std::thread([this] { run(); });
}

void SimThread::stop() {
    quit_ = true;
    if (th_.joinable()) th_.join();
    if (stream_) { SDL_DestroyAudioStream(stream_); stream_ = nullptr; }
}

// Commands run between blocks, in the order given: anything asked for after a command that waits for the sound to fade
// has to wait behind it.
void SimThread::queue(std::function<void()> f, bool quiet) {
    std::lock_guard<std::mutex> l(m_);
    (quiet || !quiet_.empty() ? quiet_ : todo_).push_back(std::move(f));
}
void SimThread::crank() { queue([this] { ignition_ = true; if (eng_->rpm() < 400) { cranking_ = true; crankT_ = 0; } }); }
void SimThread::key(bool on) { queue([this, on] { ignition_ = on; if (!on) cranking_ = false; }); }
void SimThread::restart(bool warm) {
    queue([this, warm] { ignition_ = cranking_ = false; const Controls c = eng_->ctl; eng_->reset(warm); eng_->ctl = c; peak_.clear(); }, true);
}
void SimThread::rebuild(const EngineSpec& s) {
    queue([this, s] {
        const Controls c = eng_->ctl; const double rpm = eng_->rpm(); const bool run = ignition_;
        create(s, light_);
        eng_->ctl = c; peak_.clear(); dyno_.clear();
        if (run && rpm > 400) for (double& o : eng_->om) o = std::min(rpm, std::max(s.idleRpm + 500.0, s.lightCrank() ? 3000.0 : 1500.0)) * kRpm;      // a light crank would not get past the first compression
    }, true);
}
void SimThread::shift(int g) { queue([this, g] { const int to = clampv(g, 0, eng_->spec.gearCount); if (!eng_->car.refuses(eng_->spec, to)) eng_->car.request(to); }); }
void SimThread::startSweep() { queue([this] { eng_->sweepRpm = 0; eng_->sweepDone = false; eng_->dyno.clear(); dyno_.clear(); }); }

bool SimThread::latest(std::unique_ptr<Snapshot>& s) {
    std::lock_guard<std::mutex> l(m_);
    if (!fresh_) return false;
    std::swap(s, ready_);
    if (!ready_) ready_ = std::make_unique<Snapshot>();
    fresh_ = false;
    return true;
}

void SimThread::waveform(std::vector<float>& out, size_t n) const {
    std::lock_guard<std::mutex> l(m_);
    out.resize(n);
    for (size_t k = 0; k < n; ++k) out[k] = ring_[(ringPos_ + ring_.size() - n + k) % ring_.size()];
}

void SimThread::block() {
    Settings s;
    std::vector<std::function<void()>> cmds;
    const bool wantLight = s0_.solver == 2 || (s0_.solver == 0 && (light_ || starved_ > 5));
    { std::lock_guard<std::mutex> l(m_); s = set_; s0_ = s; cmds.swap(todo_); if (duck_ <= 0) for (auto& f : quiet_) cmds.push_back(std::move(f)); if (duck_ <= 0) quiet_.clear(); duckTo_ = quiet_.empty() ? 1 : 0; }
    for (auto& f : cmds) f();
    const bool other = !eng_->spec.bare && (s.exhaust != eng_->spec.exhaustFit || s.matched != (eng_->spec.match != nullptr));      // one that raced with open pipes has no other
    if (wantLight != light_ || other) { if (duck_ > 0) duckTo_ = 0; else { refit(wantLight, s.exhaust, s.matched); starved_ = 0; } }
    if (hush_ > 0) { --hush_; duckTo_ = 0; }
    Engine& e = *eng_;
    s.ctl.ignition = ignition_;
    if (cranking_) { crankT_ += kBlock / 48000.0 * s.timeScale; if (e.rpm() > e.spec.startedRpm || crankT_ > 5.0) cranking_ = false; }
    s.ctl.starter = cranking_;
    e.ctl = s.ctl;
    e.comb.cyclic = s.cyclic;
    e.spec.fuelRON = s.octane;
    ac_->setListener(s.ear);
    ac_->room = s.room;
    ride_.level = s.leveler;
    const bool lfa = e.spec.machine == Machine::Lfa, bike = e.spec.motorcycle();       // the others are hardly silenced as they are
    ride_.loudest = e.spec.bare ? 133 : e.spec.straightPipe() ? (bike ? 126 : lfa ? 118 : 122) : e.spec.raceExhaust() ? (bike ? 120 : lfa ? 111 : 116) : lfa ? 97 : 112;

    float pcm[kBlock * 2], mono[kBlock];
    const double ts = s.timeScale, adv = ts * e.rate / 48000.0;       // solver steps per output sample
    // Slowed-down sound is played as it is, an octave lower per halving, and fades out once it falls below hearing.
    const double wantFade = ts <= 0 ? 0 : clampv((std::log2(ts) + 5.5) / 2.5, 0.0, 1.0);
    for (int i = 0; i < kBlock; ++i) {
        phase_ += adv;
        while (phase_ >= 1.0) {
            phase_ -= 1.0;
            e.step();
            a0_[0] = a1_[0]; a0_[1] = a1_[1];
            ac_->process(e.src, e, a1_[0], a1_[1]);
        }
        const float f = adv >= 1 ? 1.0f : float(phase_);
        float l = a0_[0] + (a1_[0] - a0_[0]) * f, r = a0_[1] + (a1_[1] - a0_[1]) * f;
        if (adv >= 1) { l = a1_[0]; r = a1_[1]; }
        else if (adv < 0.6) { smooth_[0] += 0.45f * (l - smooth_[0]); smooth_[1] += 0.45f * (r - smooth_[1]); l = smooth_[0]; r = smooth_[1]; }
        fade_ += (wantFade - fade_) * 0.0006;
        mono[i] = 0.5f * (l + r);
        ride_.process(l, r, 48000.0, s.volume * fade_);
        duck_ = clampv(duck_ + (duckTo_ - duck_ > 0 ? 1.0 : -1.0) / kBlock, 0.0, 1.0);
        l *= float(duck_); r *= float(duck_);
        pcm[2 * i] = l; pcm[2 * i + 1] = r;
    }
    if (stream_) SDL_PutAudioStreamData(stream_, pcm, sizeof pcm);

    // Hand a snapshot over about every 10 ms
    const bool snap = ++sinceSnap_ >= 2;
    if (snap) {
        sinceSnap_ = 0;
        capture(e, *spare_, peak_, &ref_);
        for (int k = 0; k < Acoustics::kCount; ++k) spare_->solo[k] = ac_->solo[size_t(k)];
        spare_->spl = ac_->levelDb;
        spare_->cpuLoad = load_;
    }
    std::lock_guard<std::mutex> l(m_);
    for (float v : mono) { ring_[ringPos_] = v; ringPos_ = (ringPos_ + 1) % ring_.size(); }
    if (e.dyno.size() != dyno_.size()) dyno_ = e.dyno;
    if (snap) { std::swap(ready_, spare_); if (!spare_) spare_ = std::make_unique<Snapshot>(); fresh_ = true; }
}

void SimThread::run() {
#ifdef __APPLE__
    pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);
#endif
    using clk = std::chrono::steady_clock;
    auto next = clk::now();
    double busy = 0;
    int n = 0;
    long fed = 0;
    while (!quit_) {
        if (stream_) {
            const int queued = SDL_GetAudioStreamQueued(stream_) / int(sizeof(float) * 2);
            if (queued == 0 && fed > 100) ++underruns_;
            ++fed;
            if (queued > 2160) { std::this_thread::sleep_for(std::chrono::microseconds(1500)); continue; }
        } else {
            const auto now = clk::now();
            if (now < next) { std::this_thread::sleep_for(std::min<clk::duration>(next - now, std::chrono::milliseconds(2))); continue; }
            next = std::max(next + std::chrono::microseconds(5000), now - std::chrono::milliseconds(50));
        }
        const auto t0 = clk::now();
        block();
        busy += std::chrono::duration<double>(clk::now() - t0).count();
        if (++n == 40) {
            load_ = busy / (40 * kBlock / 48000.0);
            busy = 0; n = 0;
            starved_ = load_ > 0.93 ? starved_ + 1 : 0;          // over a second of trouble switches to the light solver
        }
    }
}

}  // namespace app
