#include "hud.h"
#include <array>
#include <complex>
#include "widgets.h"

namespace app {

using namespace ui;
using v10::clampv;

static constexpr float kPi1 = 3.14159265f;

static bool miata(const v10::EngineSpec& s) { return s.machine == v10::Machine::Miata; }
static bool panigale(const v10::EngineSpec& s) { return s.machine == v10::Machine::V4r; }
static bool s1000rr(const v10::EngineSpec& s) { return s.machine == v10::Machine::S1000rr; }
static bool cosworth(const v10::EngineSpec& s) { return s.machine == v10::Machine::Ca2006; }
static std::string thousands(double x) { const int n = int(x); return strf("%d,%03d", n / 1000, n % 1000); }

// ---- Instrument cluster -----------------------------------------------------------------------------------
static void tachometer(ImDrawList* d, ImVec2 c, float r, const Snapshot& s, double limit) {
    const float a0 = 0.75f * kPi1, sw = 1.5f * kPi1;
    const int marks = 2 * int(std::ceil((s.spec.fuelCut + 400) / 1000));         // one every 500 rpm
    const double kRpmMax = 500.0 * marks;
    auto ang = [&](double rpm) { return a0 + sw * float(clampv(rpm / kRpmMax, 0.0, 1.0)); };
    d->PathArcTo(c, r, a0, a0 + sw, 64); d->PathStroke(rgb(0xffffff, 34), 0, 4);
    d->PathArcTo(c, r, ang(s.spec.redline), a0 + sw, 16); d->PathStroke(rgb(0xdc3c3d), 0, 4);
    if (s.rpm > 30) { d->PathArcTo(c, r, a0, ang(s.rpm), 64); d->PathStroke(s.rpm > s.spec.redline ? kBad : rgb(0xf2f3f5), 0, 4); }
    for (int k = 0; k <= marks; ++k) {
        const float a = ang(k * 500), q = std::cos(a), w = std::sin(a), in = k & 1 ? r - 10 : r - 14;
        d->AddLine({c.x + q * (r - 6), c.y + w * (r - 6)}, {c.x + q * in, c.y + w * in}, k * 500 >= s.spec.redline ? kBad : rgb(0xffffff, k & 1 ? 90 : 190), k & 1 ? 1.0f : 1.6f);
        if (k % (marks > 26 ? 4 : 2) == 0) { char b[8]; std::snprintf(b, sizeof b, "%d", k / 2); text(d, fonts.num, 13, {c.x + q * (r - 24), c.y + w * (r - 24) - 7}, kInk2, b, 0.5f); }
    }
    const float al = ang(limit); d->AddTriangleFilled({c.x + std::cos(al) * (r + 3), c.y + std::sin(al) * (r + 3)}, {c.x + std::cos(al - 0.05f) * (r + 10), c.y + std::sin(al - 0.05f) * (r + 10)}, {c.x + std::cos(al + 0.05f) * (r + 10), c.y + std::sin(al + 0.05f) * (r + 10)}, kInk2);
    const float a = ang(s.rpm);
    d->AddLine({c.x + std::cos(a) * r * 0.46f, c.y + std::sin(a) * r * 0.46f}, {c.x + std::cos(a) * (r + 2), c.y + std::sin(a) * (r + 2)}, kAccent, 3);
    const int n = int(s.rpm / 10 + 0.5) * 10;
    text(d, fonts.num, 30, {c.x, c.y - 19}, kInk, n >= 1000 ? strf("%d,%03d", n / 1000, n % 1000).c_str() : strf("%d", std::max(0, n)).c_str(), 0.5f);
    text(d, fonts.text, 11, {c.x, c.y + 11}, kInk3, "rpm", 0.5f);
}

static void stat(ImDrawList* d, ImVec2 p, const char* label, const std::string& v, const char* unit, int level = 0) {
    text(d, fonts.text, 11.5f, p, kInk3, label);
    if (level) d->AddTriangleFilled({p.x + textSize(fonts.text, 11.5f, label).x + 6, p.y + 11}, {p.x + textSize(fonts.text, 11.5f, label).x + 16, p.y + 11}, {p.x + textSize(fonts.text, 11.5f, label).x + 11, p.y + 2}, level > 1 ? kBad : kWarn);
    text(d, fonts.num, 21, {p.x, p.y + 14}, kInk, v.c_str());
    text(d, fonts.text, 11.5f, {p.x + textSize(fonts.num, 21, v.c_str()).x + 4, p.y + 21}, kInk3, unit);
}

static void cluster(HudState& h, SimThread& sim, const Snapshot& s, ImVec2 scr) {
    // Fits between the side panels; narrow windows keep the most important readings
    const float left = h.controls ? 300.0f : 14.0f, right = h.instruments ? 412.0f : 14.0f, avail = scr.x - left - right, H = 176;
    const int cols = std::clamp(int((avail - 386) / 98), 0, 3);
    const float dx = cols ? std::clamp((avail - 386) / float(cols), 98.0f, 116.0f) : 0, W = 386 + dx * float(cols), px = left + (avail - W) / 2;
    beginPanel("cluster", {px, scr.y - H - 14}, {W, H});
    ImDrawList* d = ImGui::GetWindowDrawList();
    const ImVec2 o = ImGui::GetWindowPos();
    const bool on = sim.ignition(), run = s.rpm > 400;
    ImGui::SetCursorPos({16, 18});
    if (sim.cranking()) button("Cranking", {112, 44});
    else if (!on || !run) { if (button("Start engine", {112, 44}, true)) sim.crank(); }
    else if (button("Stop engine", {112, 44})) sim.key(false);
    const bool vtec = run && s.ecu.vtec;
    const char* state = !on ? (run ? "Running down" : "Ignition off") : sim.cranking() ? "Starter engaged" : s.ecu.limiter ? "Fuel cut at the limiter" : s.ecu.overrun ? "Overrun, fuel cut" : vtec ? (s1000rr(s.spec) ? "Running on the full-load cam" : "Running on the big lobes") : run && s.spec.motorcycle() && s.ecu.intakeFlap > 0.5 ? "Running, horns raised" : run ? "Running" : "Ignition on";
    text(d, fonts.text, 11.5f, {o.x + 72, o.y + 68}, kInk2, state, 0.5f);
    ImGui::SetCursorPos({16, 92}); ImGui::BeginChild("slow", {112, 74});
    double inv = h.slow;
    if (slider("Speed", &inv, 1.0 / 500, 1.0, "", 1.0, true)) h.slow = inv;
    text(ImGui::GetWindowDrawList(), fonts.text, 13, {ImGui::GetWindowPos().x + 112, ImGui::GetWindowPos().y}, kInk, h.paused ? "paused" : h.slow > 0.97 ? "real time" : strf("1/%.0f", 1 / h.slow).c_str(), 1);
    ImGui::SetCursorPosY(40);
    if (button(h.paused ? "Resume" : "Pause", {112, 26})) h.paused = !h.paused;
    ImGui::EndChild();

    // Throttle: drag it, or hold Space
    const ImVec2 tp{o.x + 152, o.y + 20}; const float th = 118, tw = 26;
    ImGui::SetCursorScreenPos(tp); ImGui::InvisibleButton("throttle", {tw, th});
    if (ImGui::IsItemActive()) h.pedal = clampv(double((tp.y + th - ImGui::GetIO().MousePos.y) / th), 0.0, 1.0);
    d->AddRectFilled(tp, {tp.x + tw, tp.y + th}, kFill, 6);
    const float lv = float(h.sim.ctl.pedal) * th, pv = float(s.throttle) * th;
    if (lv > 1) d->AddRectFilled({tp.x, tp.y + th - lv}, {tp.x + tw, tp.y + th}, kAccent, 6);
    d->AddLine({tp.x - 4, tp.y + th - pv}, {tp.x + tw + 4, tp.y + th - pv}, kInk, 2);
    text(d, fonts.text, 11.5f, {tp.x + tw / 2, tp.y + th + 6}, kInk2, "Throttle", 0.5f);
    text(d, fonts.text, 11.5f, {tp.x + tw / 2, tp.y + th + 20}, kInk3, strf("%.0f%%", 100 * h.sim.ctl.pedal).c_str(), 0.5f);

    const bool last = h.load == 1 || h.load == 2 || (h.load == 3 && s.car.gear == s.spec.gearCount);      // the Ducati revs higher in its last gear
    tachometer(d, {o.x + 292, o.y + 94}, 76, s, (h.sim.ctl.limiter > 0 ? h.sim.ctl.limiter : s.spec.fuelCut) + (last ? s.spec.limit() - s.spec.fuelCut : 0.0));
    if (h.load == 3) {
        text(d, fonts.num, 24, {o.x + 278, o.y + 132}, kInk, s.car.gear ? strf("%d", s.car.gear).c_str() : "N", 0.5f);
        text(d, fonts.text, 11.5f, {o.x + 292, o.y + 140}, kInk2, strf("%.0f km/h", s.car.v * 3.6).c_str());
    }
    const v10::Metrics& m = s.metrics;
    const float x0 = o.x + 392, y0 = o.y + 16, dy = 50;
    auto at = [&](int c, int r) { return ImVec2{x0 + dx * float(c), y0 + dy * float(r)}; };
    auto stat = [&](ImDrawList* q, ImVec2 p, const char* l, const std::string& v, const char* u, int lev = 0) { if (p.x < o.x + W - 20) app::stat(q, p, l, v, u, lev); };
    const double Tc = s.thermal.mixT - 273.15, To = s.thermal.oilGallery - 273.15, late = cosworth(s.spec) ? 22 : 0;      // under 3.75 bar water may get that much hotter
    stat(d, at(0, 0), "Torque", strf("%.0f", run ? m.torque : 0.0), "N m");
    stat(d, at(1, 0), "Power", strf("%.0f", run ? m.powerKW : 0.0), "kW");
    stat(d, at(2, 0), "Cylinder filling", strf("%.0f", run ? 100 * m.ve : 0.0), "%");
    stat(d, at(0, 1), "Air to fuel, \xCE\xBB", run && !s.ecu.fuelCut ? strf("%.2f", std::min(m.lambda, 2.99)) : std::string("-"), "");
    stat(d, at(1, 1), "Fuel", strf("%.1f", m.fuelflow * 3600 / 0.745), "L/h");
    stat(d, at(2, 1), "Exhaust ports", strf("%.0f", run ? m.egt - 273.15 : h.pipes.empty() ? 25.0 : s.gas[h.pipes[size_t(h.exhaust[0][0])].o][1] - 273.15), "\xC2\xB0""C");
    stat(d, at(0, 2), "Coolant", strf("%.0f", Tc), "\xC2\xB0""C", Tc > 118 + late ? 2 : Tc > 108 + late ? 1 : 0);
    stat(d, at(1, 2), "Oil", strf("%.0f", To), "\xC2\xB0""C", To > 150 ? 2 : To > 138 ? 1 : 0);
    stat(d, at(2, 2), "Oil pressure", strf("%.1f", s.oilPressure * 1e-5), "bar", run && s.oilPressure < 0.8e5 ? 2 : 0);
    endPanel();

    // Warnings sit above the cluster, each with a symbol and words
    std::vector<std::pair<int, std::string>> warn;
    if (s.thermal.boil > 0.05) warn.push_back({2, "Coolant boiling"});
    if (s.thermal.coolantLost > 0.05) warn.push_back({1, strf("%.1f kg of coolant vented", s.thermal.coolantLost)});
    int knocks = 0, floats = 0, mis = 0;
    for (int i = 0; i < s.spec.cylinders; ++i) { const auto& c = s.cyl[i]; knocks += c.last.knock; floats += c.floating; mis += run && on && !s.ecu.fuelCut && c.last.misfire; }
    if (run && knocks) warn.push_back({1, strf("Knock in %d cylinder%s", knocks, knocks > 1 ? "s" : "")});
    if (floats) warn.push_back({2, "Valve float"});
    if (on && !run && !sim.cranking() && h.load == 3 && !h.sim.ctl.autoShift && s.car.gear > 0) warn.push_back({1, h.sim.ctl.clutch > 0.9 ? "Stalled: start it again" : "Stalled: press the clutch, then start"});
    h.misfireFor = mis ? h.misfireFor + ImGui::GetIO().DeltaTime * float(std::min(1.0, h.slow)) : 0;      // the weak cycles after a fuel cut are no fault
    if (h.misfireFor > 0.4f) warn.push_back({1, strf("Misfire in %d cylinder%s", mis, mis > 1 ? "s" : "")});
    if (run && s.afterfire > 45000) warn.push_back({1, "Fuel burning in the exhaust"});
    if (sim.load() > 1.05 && h.slow > 0.9 && !h.paused) {       // in automatic, the full solver gives way by itself
        if (sim.light()) warn.push_back({1, "The processor is too busy for real time"});
        else if (h.sim.solver == 1) warn.push_back({1, "Too slow for the full solver now: set it to automatic"});
    }
    ImDrawList* f = ImGui::GetBackgroundDrawList();
    float tw2 = 0; for (auto& w : warn) tw2 += textSize(fonts.text, 12.5f, w.second.c_str()).x + 44;
    float x = px + (W - tw2) / 2; const float y = scr.y - H - 50;
    for (auto& w : warn) {
        const float q = textSize(fonts.text, 12.5f, w.second.c_str()).x + 36;
        f->AddRectFilled({x, y}, {x + q, y + 26}, kPanel, 13);
        const ImU32 c = w.first > 1 ? kBad : kWarn;
        f->AddTriangleFilled({x + 10, y + 19}, {x + 24, y + 19}, {x + 17, y + 7}, c);
        text(f, fonts.text, 12.5f, {x + 29, y + 5}, kInk, w.second.c_str());
        x += q + 8;
    }
}

// ---- Left: controls --------------------------------------------------------------------------------------
static void controls(HudState& h, SimThread& sim, const Snapshot& s, ImVec2 scr) {
    v10::Controls& c = h.sim.ctl;
    beginPanel("controls", {14, 14}, {272, scr.y - 28}, true);
    const float halfW = (ImGui::GetContentRegionAvail().x - 8) / 2;
    const bool honda = miata(s.spec), ducati = panigale(s.spec), bmw = s1000rr(s.spec), bike = s.spec.motorcycle(), f1 = cosworth(s.spec);
    if (f1) { heading("Cosworth CA2006"); note("The 2.4-litre V8 of the 2006 Williams FW28 and the first Formula One engine to turn 20,000 rpm on the track: gas for valve springs, 755 hp at 19,250 rpm."); }
    if (bmw) { heading("BMW S 1000 RR"); note("The 999 cc in-line four of 2019 with ShiftCam: two lobes for every intake valve, 152 kW at 13,500 rpm."); }
    if (ducati) { heading("Ducati Panigale V4 R"); note("The 998 cc homologation special of 2019: desmodromic 90\xC2\xB0 V4, crank turning backwards, 162 kW at 15,250 rpm."); }
    if (honda) { heading("Mazda Miata K24"); note("A second-generation Miata with the engine of an Acura TSX: stock K24A2, KMiata manifold and 4-2-1 header. 223 hp at the wheels."); }
    heading("Load on the engine");
    segmented("load", {"Free", "Dyno", "Sweep", "Road"}, &h.load);
    static const v10::LoadMode modes[] = {v10::LoadMode::Neutral, v10::LoadMode::DynoHold, v10::LoadMode::DynoSweep, v10::LoadMode::Road};
    if (h.load == 0) note("Nothing connected. The throttle only has to spin the engine itself.");
    if (h.load == 1) { slider("Hold speed at", &h.dynoRpm, f1 ? 3000 : 800, s.spec.holdTop(), "%.0f rpm", f1 ? 12000 : 4000); note("The brake holds this speed. Open the throttle to load the engine."); }
    if (h.load == 2) { if (c.mode != v10::LoadMode::DynoSweep || s.sweepDone) { if (button("Run full-load sweep", {-1, 30}, true)) { h.wantSweep = true; h.tab = 2; h.instruments = true; } } else { row("Sweeping at", "%.0f rpm", s.sweepRpm); } note(strf("Full throttle from %s to %s rpm. The result appears under Dyno.", thousands(c.sweepFrom).c_str(), thousands(c.sweepTo).c_str()).c_str()); }
    if (h.load == 3) {
        row("Speed", "%.0f km/h", s.car.v * 3.6); row("Acceleration", "%.2f g", s.car.accel / 9.81); row("Rear wheel slip", "%.1f %%", 100 * s.car.slip);
        if (bike) row("Front wheel", "%s", s.car.wheelie ? "light, power held back" : "on the ground");
        slider("Brake", &c.brake, 0, 1, "%.2f", 0);
        // Shows the pedal where the gearbox has it. Out of gear there is nothing to disconnect, so it is up unless pressed.
        double foot = s.car.gear > 0 || s.car.shifting() ? 1 - s.car.clutch : c.clutch;
        if (slider("Clutch", &foot, 0, 1, "%.2f", 0)) c.clutch = foot;
        else if (c.autoShift) c.clutch = 0;                // let go of, it goes back to following the gearbox
        note(c.autoShift ? "Follows the automatic gearbox. Drag it to press the clutch yourself." : "Yours to work: let it in too fast, or stop in gear without it, and the engine stalls. It moves by itself only to change gear.");
        // Taking over at a standstill in gear, the driver's foot is already on the pedal that the gearbox was holding down
        if (toggle("Automatic shifting", &c.autoShift) && !c.autoShift) c.clutch = s.car.gear > 0 && !s.car.shifting() ? foot : 0;
        if (!c.autoShift) { if (button("Down", {halfW, 26})) sim.shift(s.car.gear - 1); ImGui::SameLine(); if (button("Up", {halfW, 26})) sim.shift(s.car.gear + 1); }
    }
    c.mode = modes[h.load]; c.dynoRpm = h.dynoRpm; c.manualClutch = !c.autoShift;

    heading("Exhaust");
    if (f1) note("Open pipes, as it raced: four into one on either side and out, with nothing to muffle them. There is no other exhaust to choose, and the headers were made for this one.");
    else {
    int ex = int(h.sim.exhaust); if (segmented("exhaust", {honda ? "Silenced" : "Stock", "Race", "Straight"}, &ex)) h.sim.exhaust = v10::ExhaustFit(ex);
    const bool race = h.sim.exhaust == v10::ExhaustFit::Race, straight = h.sim.exhaust == v10::ExhaustFit::Straight;
    if (honda) note(straight ? "Resonator and muffler are cut out: three metres of open three-inch pipe behind the header. No street would have it." : race ? "The resonator is gone, and one short straight-through can does the silencing alone." : "Header, resonator and muffler, no catalyst: a track car.");
    else if (ducati && race) note(strf("As the racing exhaust Ducati sells: no catalysts, and the pipe climbs up to two straight-through silencers under the seat.%s", h.sim.matched ? "" : " The headers are still the stock ones.").c_str());
    else if (ducati && straight) note("Catalysts and silencer are gone, and one open pipe leads out on the right.");
    else if (bmw && race) note(strf("In the manner of a full racing system: four into two into one, no catalysts, and a single packed silencer on the right.%s", h.sim.matched ? "" : " The header is still the stock one.").c_str());
    else if (bmw && straight) note("Catalysts and both silencers are gone, and one open pipe leads out on the right. No race track would let it in.");
    else if (race) note("Sport catalysts with a third of the cells, no sub muffler, and a straight-through silencer for each bank. The bypass valves are gone, so it is loud at any speed.");
    else if (straight) note("Catalysts, sub muffler and silencer are cut out. Each bank breathes through one open pipe: a little more power, and very loud.");
    else { int fl = c.exhaustFlap + 1; note(bike ? "Exhaust valve" : "Muffler bypass"); if (segmented("flap", {"Automatic", "Closed", "Open"}, &fl)) c.exhaustFlap = fl - 1; }
    toggle("Headers and map to match", &h.sim.matched);
    if (h.sim.matched) {
        // What was changed for this exhaust, against what the engine was sold with
        const v10::EngineSpec was = v10::specOf(s.spec.machine), now = was.fitted(h.sim.exhaust, true);
        std::string t = strf("Primaries of %.0f x %.1f mm instead of %.0f x %.1f", now.primaryLen * 1e3, now.primaryDia * 1e3, was.primaryLen * 1e3, was.primaryDia * 1e3);
        if (was.secondaryLen > 0) t += strf(", secondaries of %.0f x %.1f instead of %.0f x %.1f", now.secondaryLen * 1e3, now.secondaryDia * 1e3, was.secondaryLen * 1e3, was.secondaryDia * 1e3);
        if (bmw) t += strf(". ShiftCam changes over at %s rpm, the funnels lift at %s", thousands(now.vtecRpm).c_str(), thousands(now.hornRpm).c_str());
        else if (ducati) t += strf(". The horns are raised at %s rpm", thousands(now.hornRpm).c_str());
        else t += honda ? ". The intake cam is timed anew" : ". Both cams are timed anew";
        note((t + ", and the fuel follows the air.").c_str());
    }
    }

    heading("Engine management");
    bool autoL = c.lambda <= 0; if (toggle("Automatic mixture", &autoL)) c.lambda = autoL ? 0 : 1.0;
    if (!autoL) slider("Air to fuel, \xCE\xBB", &c.lambda, 0.70, 1.40, "%.2f", 1.0);
    slider("Ignition timing", &c.sparkTrim, -20, 20, "%+.0f\xC2\xB0", 0);
    slider("Fuel octane", &h.sim.octane, 80, 105, "%.0f RON", v10::specOf(s.spec.machine).fuelRON);
    if (c.limiter <= 0) c.limiter = s.spec.fuelCut;
    slider("Rev limiter", &c.limiter, f1 ? 12000 : bike ? 9000 : 6000, f1 ? 23500 : ducati ? 18000 : bmw ? 17500 : 14000, "%.0f rpm", s.spec.fuelCut);
    if (ducati) note("500 rpm more in sixth gear, and on the dyno.");
    slider("Cycle-to-cycle variation", &h.sim.cyclic, 0, 0.2, "%.3f", 0.055);
    int fn = c.fans + 1; ImGui::Dummy({0, 1}); note(f1 ? "Blowers at the radiators, as in the garage" : honda ? "Radiator fan" : "Radiator fans"); if (segmented("fans", {"Automatic", "Off", "Full"}, &fn)) c.fans = fn - 1;

    heading("Surroundings");
    double ta = c.Tamb - 273.15; if (slider("Air temperature", &ta, -20, 45, "%.0f \xC2\xB0""C", 25)) c.Tamb = ta + 273.15;
    double alt = 44330.0 * (1 - std::pow(c.pAmb / 101325.0, 0.1903)); if (slider("Altitude", &alt, 0, 4000, "%.0f m", 0)) c.pAmb = 101325.0 * std::pow(1 - alt / 44330.0, 5.255);
    bool aw = c.wind < 0; if (toggle("Cooling air follows the load", &aw)) c.wind = aw ? -1 : 20;
    if (!aw) slider("Air speed at the radiators", &c.wind, 0, 90, "%.0f m/s", 20);
    slider("Heat soak speed", &c.thermalRate, 1, 60, "%.0f\xC3\x97", 1, true);
    note("Speeds up warming and cooling of metal, water and oil only. Everything else stays true to life.");
    if (button("Cool to ambient", {halfW, 26})) sim.restart(false);
    ImGui::SameLine();
    if (button("Pre-warm", {halfW, 26})) sim.restart(true);

    heading("Sound");
    slider("Volume", &h.sim.volume, 0, 1, "%.2f", 0.7);
    toggle("Volume leveler", &h.sim.leveler);
    if (!h.sim.leveler) note("Off: the gain stays fixed, as if you stood there. Idling is far quieter than a full pull, and only the very loudest moments are held back.");
    slider("Room echo", &h.sim.room, 0, 1, "%.2f", 0.35);
    double sh = h.view.shake; if (slider("Mount movement", &sh, 0, 30, "%.0f\xC3\x97", 1)) h.view.shake = float(sh);
    heading("Solver");
    segmented("solver", {"Automatic", "Full", "Light"}, &h.sim.solver);
    note(sim.light() ? "Light solver in use: 32,000 steps a second with longer cells. Torque stays within about 1 %, the sound is slightly duller."
                     : "Full solver in use: 48,000 steps a second. Automatic falls back to a lighter one when the processor is busy.");
    endPanel();
}

// ---- Right: instruments ------------------------------------------------------------------------------------
static std::string degLabel(double x) { return strf("%+.0f\xC2\xB0 from firing TDC", x); }

static void tabCylinders(HudState& h, const Snapshot& s) {
    ImDrawList* d = ImGui::GetWindowDrawList();
    const int banks = s.spec.banks, throws = s.spec.throws, count = s.spec.cylinders;
    const bool ducati = panigale(s.spec);
    note(cosworth(s.spec) ? "Pick a cylinder. Cosworth counts 1 to 4 down the right bank, front to rear, and 5 to 8 down the left. They fire 1-5-2-6-4-8-3-7." : ducati ? "Pick a cylinder. 1 and 3 are the front ones, 2 and 4 behind them, as the rider sees them." : s1000rr(s.spec) ? "Pick a cylinder. Number 1 is next to the timing chain, on the right of the bike. They are shown as seen from ahead." : banks > 1 ? "Pick a cylinder. Odd numbers are the right bank, front to rear." : "Pick a cylinder. Number 1 is next to the timing chain, at the front of the car.");
    const float w = ImGui::GetContentRegionAvail().x, q = (w - float(throws - 1) * 6) / float(throws);
    const ImVec2 o = ImGui::GetCursorScreenPos();
    double top = 1e5; for (int i = 0; i < count; ++i) top = std::max(top, s.cyl[i].last.pMax);
    for (int i = 0; i < count; ++i) {
        const ImVec2 p{o.x + float(i / banks) * (q + 6), o.y + float(ducati ? i % 2 : banks > 1 ? 1 - i % 2 : 0) * 44};        // in line: as seen from the front of the car
        ImGui::SetCursorScreenPos(p); ImGui::PushID(i);
        if (ImGui::InvisibleButton("c", {q, 38})) h.cylinder = i;
        ImGui::PopID();
        const auto& c = s.cyl[i]; const bool sel = h.cylinder == i;
        d->AddRectFilled(p, {p.x + q, p.y + 38}, sel ? rgb(0x338ced, 70) : ImGui::IsItemHovered() ? kFillHi : kFill, 6);
        text(d, fonts.num, 16, {p.x + 8, p.y + 4}, kInk, strf("%d", s.spec.number(i)).c_str());
        text(d, fonts.text, 11, {p.x + q - 7, p.y + 6}, c.last.misfire ? kInk3 : kInk2, h.sim.ctl.cylOff[i] ? "cut" : c.last.misfire || c.last.pMax <= 0 ? "-" : strf("%.0f bar", c.last.pMax * 1e-5).c_str(), 1);
        const float f = float(clampv(c.last.pMax / top, 0.0, 1.0)) * (q - 14);
        d->AddRectFilled({p.x + 7, p.y + 28}, {p.x + q - 7, p.y + 31}, rgb(0xffffff, 26), 2);
        if (!c.last.misfire && c.last.pMax > 0) d->AddRectFilled({p.x + 7, p.y + 28}, {p.x + 7 + f, p.y + 31}, c.last.knock ? kWarn : sel ? kBlue : rgb(0xffffff, 130), 2);
    }
    ImGui::SetCursorScreenPos({o.x, o.y + 2 + 44 * float(banks)});
    if (s.metrics.rpm <= 0) { note("Start the engine to see the pressure in its cylinders."); return; }
    const int i = h.cylinder; const auto& L = s.cyl[i].last;
    double hi = 30; for (int k = 0; k < count; ++k) for (float v : s.traceP[k]) hi = std::max(hi, double(v) * 1e-5);
    hi = std::ceil(hi * 1.06 / 10) * 10;
    auto wave = [&](const float* t, double k) { std::vector<ImVec2> v; for (int b = 360; b < 1080; b += 2) v.push_back({float(b - 720), float(t[b % 720] * k)}); return v; };
    {
        Plot p("pcyl", "Pressure in every cylinder", "bar", 190, -360, 360, 0, hi, "crank angle, degrees from firing TDC");
        for (int k = 0; k < count; ++k) if (k != i) p.line(wave(s.traceP[k], 1e-5), rgb(0xffffff, 46), 1.0f);
        p.line(wave(s.traceP[i], 1e-5), kBlue, 2);
        const std::string a = strf("Cylinder %d", s.spec.number(i));
        p.legend({{a.c_str(), kBlue}, {count > 8 ? "other nine" : count > 4 ? "other seven" : "other three", rgb(0xffffff, 110)}});
        if (p.hovered()) { const int b = (int(p.hoverX()) + 1440) % 720; p.readout({{kBlue, strf("%.1f bar", s.traceP[i][b] * 1e-5)}}, degLabel(p.hoverX()).c_str()); }
    }
    ImGui::Dummy({0, 4});
    {
        const v10::SliderCrank kin(s.spec);
        std::vector<ImVec2> v; double lo = 0.2;
        for (int b = 0; b <= 720; b += 2) { const auto m = kin.at(b * v10::kDeg); v.push_back({float(kin.volume(m.x) * 1e6), float(std::max(0.05, s.traceP[i][b % 720] * 1e-5))}); lo = std::min(lo, double(v.back().y)); }
        const double v0 = kin.Vc * 1e6, v1 = (kin.Vc + s.spec.sweptVol()) * 1e6;
        Plot p("pv", "Work loop", "bar against cm\xC2\xB3", 190, v0 * 0.95, v1 * 1.03, h.logPV ? lo * 0.8 : 0, h.logPV ? hi * 1.2 : hi, "cylinder volume, cm\xC2\xB3", h.logPV, h.logPV);
        p.line(v, kBlue, 2);
    }
    toggle("Logarithmic axes (shows the pumping loop)", &h.logPV);
    row("Indicated work", "%.1f bar mean", L.imep * 1e-5);
    row("Pumping loss", "%.2f bar mean", 0.0 - L.pmep * 1e-5);
    row("Peak pressure", "%.0f bar at %+d\xC2\xB0", L.pMax * 1e-5, int(std::lround(L.phiPmax)));
    row("Spark", "%.1f\xC2\xB0 before TDC", s.cyl[i].spark);
    row("10 / 50 / 90 % burned", "%.0f / %.0f / %.0f\xC2\xB0", L.ca10, L.ca50, L.ca90);
    row("Old gas left inside", "%.1f %%", 100 * L.resid);
    toggle(strf("Cut the spark to cylinder %d", s.spec.number(i)).c_str(), &h.sim.ctl.cylOff[i]);
}

static void tabBreathing(HudState& h, const Snapshot& s) {
    if (s.metrics.rpm <= 0) { note("Start the engine to see the pressure waves in its pipes."); return; }
    const int i = h.cylinder;
    note(strf("Cylinder %d. Pressure waves in tuned pipes push extra air in and pull exhaust out. Slow time down to watch them travel.", s.spec.number(i)).c_str());
    const auto& sp = s.spec;
    const bool small = sp.vtecRpm > 0 && !s.ecu.vtec;
    // The lobes of the Miata, the BMW and the Cosworth have long, gentle ramps: what counts as open there is a millimetre of lift, as cam makers have it
    // Ducati's angles, too, do not count from the seat
    const auto span = [&](double lift, double whole) { if (sp.vtecRpm <= 0 && !sp.desmo && sp.gasSpring <= 0) return whole; v10::CamProfile c(v10::Lobe{lift, whole}); double a = 0, y, dy; do { a += 0.5; c.eval(a * v10::kDeg, y, dy); } while (y > (sp.desmo ? 0.0003 : 0.001)); return 2 * a; };
    const double din = small ? span(sp.intakeLow.lift, sp.intakeLow.duration) : span(sp.intake.lift, sp.intake.duration), dex = small ? span(sp.exhaustLow.lift, sp.exhaustLow.duration) : span(sp.exhaust.lift, sp.exhaust.duration);
    const double io = 360 + s.inPhase - 0.5 * din, ic = io + din, eo = 360 - s.exPhase - 0.5 * dex, ec = eo + dex;
    double hi = 1.6, lo = 0.6;
    for (int b = 0; b < 720; ++b) { hi = std::max({hi, double(s.traceIn[i][b]) * 1e-5, double(s.traceEx[i][b]) * 1e-5}); lo = std::min({lo, double(s.traceIn[i][b]) * 1e-5, double(s.traceEx[i][b]) * 1e-5}); }
    hi = std::ceil(hi * 5) / 5; lo = std::floor(lo * 5) / 5;
    auto wave = [&](const float* t) { std::vector<ImVec2> v; for (int b = 90; b < 660; b += 2) v.push_back({float(b), float(t[b] * 1e-5)}); return v; };
    {
        Plot p("ports", "Pressure at the valves", "bar", 210, 90, 660, lo, hi, "crank angle, degrees after firing TDC");
        p.band(eo, ec, rgb(0xe76624, 30), "exhaust open"); p.band(io, ic, rgb(0x338ced, 30), "intake open");
        p.hline(s.crankcase > 0 ? h.sim.ctl.pAmb * 1e-5 : 1.013, nullptr);
        p.line(wave(s.traceEx[i]), kOrange); p.line(wave(s.traceIn[i]), kBlue);
        p.legend({{"exhaust port", kOrange}, {"intake port", kBlue}});
        if (p.hovered()) { const int b = clampv(int(p.hoverX()), 0, 719); p.readout({{kOrange, strf("%.2f bar", s.traceEx[i][b] * 1e-5)}, {kBlue, strf("%.2f bar", s.traceIn[i][b] * 1e-5)}}, strf("%d\xC2\xB0", b).c_str()); }
    }
    ImGui::Dummy({0, 4});
    if (!h.pipes.empty()) {
        std::vector<ImVec2> v; double x = 0;
        auto run = [&](int id) { const v10::Pipe& q = h.pipes[size_t(id)]; for (int k = 0; k < q.n; ++k) v.push_back({float(x + (k + 0.5) * q.dx), float(s.gas[q.o + k][0] * 1e-5)}); x += q.def.length; };
        std::vector<double> joint;
        for (int id : h.exhaust[i]) { joint.push_back(x); run(id); }
        const double x1 = joint.back();
        double a = 0.8, b = 1.3; for (auto& q : v) { a = std::min(a, double(q.y)); b = std::max(b, double(q.y)); }
        Plot p("expipe", "Along the exhaust, right now", "bar", 170, 0, x, std::floor(a * 10) / 10, std::ceil(b * 5) / 5, "metres from the valve");
        p.line(v, kOrange, 2, false);
        if (miata(sp)) { p.vline(joint[1], "2 to 1"); p.vline(x1, "2 to 1"); if (sp.stockExhaust()) { p.vline(x1 + sp.subStart, "resonator"); p.vline(x1 + sp.mufStart, "muffler"); } if (sp.raceExhaust()) p.vline(x1 + sp.race.canStart, "muffler"); }
        else if (sp.motorcycle()) { p.vline(joint[1], "2 to 1"); p.vline(x1, "2 to 1"); if (sp.stockExhaust()) { p.vline(joint[1] + sp.catStart, "catalyst"); p.vline(x1 + sp.pipeLen, "silencer"); } }
        else { p.vline(x1, "merge"); if (sp.catalyst() > 0) p.vline(x1 + sp.catStart, "catalyst"); if (sp.chambers()) p.vline(x1 + sp.subStart, "sub muffler"); if (sp.primaryDia3 > 0) for (int k = 1; k < 3; ++k) p.vline(sp.exPortLen + k * (sp.primaryLen - sp.exPortLen) / 3, "wider"); if (cosworth(sp)) p.vline(x1 + sp.pipeLen, nullptr); }
        if (p.hovered() && !v.empty()) { size_t k = 0; while (k + 1 < v.size() && v[k].x < p.hoverX()) ++k; p.readout({{kOrange, strf("%.3f bar", v[k].y)}}, strf("%.2f m", v[k].x).c_str()); }
    }
    ImGui::Dummy({0, 4});
    if (!h.pipes.empty()) {
        std::vector<ImVec2> v; const v10::Pipe &t = h.pipes[size_t(h.iTrumpet[i])], &q = h.pipes[size_t(h.iPort[i])];
        double x0 = 0;                    // where the fixed trumpet begins, behind the movable horn
        if (h.iHorn[i] >= 0) { const v10::Pipe& m = h.pipes[size_t(h.iHorn[i])]; for (int k = 0; k < m.n; ++k) v.push_back({float((k + 0.5) * m.dx), float(s.gas[m.o + k][0] * 1e-5)}); x0 = m.def.length; }
        for (int k = 0; k < t.n; ++k) v.push_back({float(x0 + (k + 0.5) * t.dx), float(s.gas[t.o + k][0] * 1e-5)});
        for (int k = 0; k < q.n; ++k) v.push_back({float(x0 + t.def.length + (k + 0.5) * q.dx), float(s.gas[q.o + k][0] * 1e-5)});
        double a = 0.9, b = 1.1; for (auto& z : v) { a = std::min(a, double(z.y)); b = std::max(b, double(z.y)); }
        Plot p("inpipe", "Along the intake runner, right now", "bar", 150, 0, x0 + t.def.length + q.def.length, std::floor(a * 10) / 10, std::ceil(b * 10) / 10, miata(sp) ? "metres from the plenum" : x0 > 0 ? "metres from the movable horn's mouth" : "metres from the trumpet mouth");
        p.line(v, kBlue); p.vline(x0 + t.def.length, miata(sp) ? "cylinder head" : "throttle plate");
        if (x0 > 0) p.vline(x0, s.ecu.intakeFlap > 0.5 ? "gap" : "horn");
    }
    if (sp.hornRpm > 0) row("Movable horns", "%s", s.ecu.intakeFlap > 0.5 ? "raised, short trumpets" : "lowered, long trumpets");
    if (sp.shiftCam) row("Intake lobes", "%s", s.ecu.vtec ? strf("full load, from %s rpm", thousands(sp.vtecRpm).c_str()).c_str() : "partial load");
    else if (sp.vtecRpm > 0) row("Camshaft lobes", "%s", s.ecu.vtec ? "big, for high revs" : "small, for low revs");
    row("Intake opens / closes", "%.0f\xC2\xB0 before / %.0f\xC2\xB0 after", 360 - io, ic - 540);
    row("Exhaust opens / closes", "%.0f\xC2\xB0 before / %.0f\xC2\xB0 after", 180 - eo, ec - 360);
}

// Lowest consumption over any 300 rpm: single cycles run lean for a moment when the intake flaps move.
static double bestFuel(const std::vector<v10::DynoPoint>& p) {
    double best = 1e9, sum = 0;
    for (size_t a = 0, b = 0; b < p.size(); ++b) {
        sum += p[b].bsfc;
        while (p[b].rpm - p[a].rpm > 300) sum -= p[a++].bsfc;
        if (a > 0) best = std::min(best, sum / double(b - a + 1));
    }
    return best < 1e9 ? best : 0;
}

static void tabDyno(HudState& h, SimThread& sim, const Snapshot& s) {
    const auto pts = sim.dyno();
    if (h.load != 2 || pts.empty()) { if (button("Run full-load sweep", {-1, 30}, pts.empty())) { h.load = 2; h.wantSweep = true; } }
    note("Torque at the flywheel with the engine's own acceleration taken out and the metal at its steady temperature for each speed.");
    const bool honda = miata(s.spec), ducati = panigale(s.spec), bmw = s1000rr(s.spec), bike = s.spec.motorcycle(), f1 = cosworth(s.spec), asSold = s.spec.stockExhaust() && !s.spec.match, race = s.spec.raceExhaust();
    using V4 = v10::V4rData;
    using RR = v10::S1000rrData;
    using CA = v10::Ca2006Data;
    const double share = ducati ? V4::wheelShare : bmw ? RR::wheelShare : v10::MiataData::wheelShare, top = s.spec.limit();
    std::vector<ImVec2> T, P, Wh; double tm = honda ? 260 : f1 ? 305 : bike ? 122 : 500, pm = honda ? 205 : f1 ? 590 : ducati ? 176 : bmw ? 162 : 420;
    const double from = f1 ? 5000 : 1000;
    const v10::DynoPoint *bt = nullptr, *bp = nullptr;
    std::vector<std::array<double, 3>> bin(520, {0, 0, 0});
    for (const auto& q : pts) { auto& z = bin[size_t(clampv(int(q.rpm / 40), 0, 519))]; z[0] += 1; z[1] += q.torque; z[2] += q.power; }
    for (size_t k = 0; k < bin.size(); ++k) if (bin[k][0] > 0) { const float r = (float(k) + 0.5f) * 40; T.push_back({r, float(bin[k][1] / bin[k][0])}); P.push_back({r, float(bin[k][2] / bin[k][0])}); Wh.push_back({r, float(share * bin[k][2] / bin[k][0])}); }
    for (const auto& q : pts) { if (!bt || q.torque > bt->torque) bt = &q; if (!bp || q.power > bp->power) bp = &q; tm = std::max(tm, double(q.torque)); pm = std::max(pm, double(q.power)); }
    auto near = [&](double x) { const v10::DynoPoint* b = nullptr; for (const auto& q : pts) if (!b || std::fabs(q.rpm - x) < std::fabs(b->rpm - x)) b = &q; return b; };
    const v10::EngineSpec def = v10::specOf(s.spec.machine); const bool stock = std::fabs(s.spec.displacement() - def.displacement()) < 1e-6 && std::fabs(s.spec.compression - def.compression) < 1e-6;
    {
        Plot p("tq", "Torque", "N m", 200, from, top, 0, bike || f1 ? std::ceil(tm * 1.10 / 20) * 20 : std::ceil(tm * 1.12 / 100) * 100, "rpm");
        p.line(T, kBlue, 2, true);
        if (stock && ducati) { if (asSold || race) p.mark(race ? V4::raceNmRpm : V4::torqueRpm, race ? V4::raceNm : V4::torqueNm, race ? "racing exhaust 119" : "published 112", 1); }
        else if (stock && bmw) { if (asSold) p.mark(RR::torqueRpm, RR::torqueNm, "published 113", 1); }
        else if (stock && f1) p.mark(CA::torqueRpm, CA::torqueNm, "published 291", 1);
        else if (stock && !honda) p.mark(v10::PublishedData::torqueRpm, v10::PublishedData::torqueNm, "published 480", 1);
        if (p.hovered()) if (auto* q = near(p.hoverX())) p.readout({{kBlue, strf("%.0f N m", q->torque)}}, strf("%.0f rpm", q->rpm).c_str());
    }
    ImGui::Dummy({0, 4});
    {
        Plot p("pw", "Power", "kW", 200, from, top, 0, honda || bike ? std::ceil(pm * 1.10 / 20) * 20 : std::ceil(pm * 1.12 / 100) * 100, "rpm");
        p.line(P, kAqua, 2, true);
        if (honda) { p.line(Wh, kYellow, 1.6f); if (stock) p.hline(v10::MiataData::wheelHp * v10::MiataData::hp * 1e-3, nullptr); p.legend({{"crank", kAqua}, {"wheels", kYellow}, {"wheels of the real car", kInk2}}); }
        else if (ducati) { p.line(Wh, kYellow, 1.6f); if (stock && (asSold || race)) { p.mark(race ? V4::raceRpm : V4::powerRpm, race ? V4::raceKW : V4::powerKW, race ? "racing exhaust 174" : "published 162", 1); if (asSold) p.mark(V4::wheelRpm, V4::wheelKW, nullptr, 1); } p.legend({{"crank", kAqua}, {"rear wheel", kYellow}}); }
        else if (bmw) { p.line(Wh, kYellow, 1.6f); if (stock && asSold) { p.mark(RR::powerRpm, RR::powerKW, "published 152", 1); p.mark(RR::wheelRpm, RR::wheelKW, nullptr, 1); } p.legend({{"crank", kAqua}, {"rear wheel", kYellow}}); }
        else if (stock && f1) p.mark(CA::powerRpm, CA::powerKW, "published 563", 1);
        else if (stock) p.mark(v10::PublishedData::powerRpm, v10::PublishedData::powerKW, "published 412", 1);
        if (p.hovered()) if (auto* q = near(p.hoverX())) p.readout({{kAqua, strf("%.0f kW", q->power)}}, strf("%.0f rpm", q->rpm).c_str());
    }
    if (bt && bp) {
        row("Peak torque", "%.0f N m at %.0f rpm", bt->torque, bt->rpm); row("Peak power", "%.0f kW (%.0f PS) at %.0f rpm", bp->power, bp->power * 1.35962, bp->rpm);
        if (honda) row("At the rear wheels", "%.0f hp (real car: %.0f)", share * bp->power * 1e3 / v10::MiataData::hp, v10::MiataData::wheelHp);
        if (bike) row("At the rear wheel", "%.0f kW (Cycle World: %.0f)", share * bp->power, ducati ? V4::wheelKW : RR::wheelKW);
        row("Best fuel use", "%.0f g/kWh", bestFuel(pts));
    }
    if (!pts.empty()) {
        toggle("Show as a table", &h.table);
        if (h.table && ImGui::BeginTable("dt", 5, ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_SizingStretchSame)) {
            for (const char* c : {"rpm", "N m", "kW", "Filling", "g/kWh"}) ImGui::TableSetupColumn(c);
            ImGui::TableHeadersRow();
            for (double r = f1 ? 6000 : 2000; r <= top - 400; r += bike || f1 ? 1000 : 500) if (auto* q = near(r)) if (std::fabs(q->rpm - r) < 120) { ImGui::TableNextRow(); for (const std::string& t : {strf("%.0f", r), strf("%.0f", q->torque), strf("%.0f", q->power), strf("%.0f %%", 100 * q->ve), strf("%.0f", q->bsfc)}) { ImGui::TableNextColumn(); ImGui::TextUnformatted(t.c_str()); } }
            ImGui::EndTable();
        }
        if (button("Save as CSV", {-1, 26})) h.wantCsv = true;
        if (!h.csvNote.empty()) note(h.csvNote.c_str());
    }
}

static void tabHeat(HudState& h, const Snapshot& s) {
    (void)h;
    const v10::Metrics& m = s.metrics;
    const bool run = s.rpm > 400 && m.qFuel > 100;
    heading("Where the fuel's energy goes");
    const double fric = m.fmep * s.spec.displacement() * m.rpm / 120 * 1e-3, un = run ? std::max(0.0, m.qFuel * 1e-3 - std::max(0.0, m.powerKW) - m.qCool * 1e-3 - m.qExhaust * 1e-3 - fric) : 0;
    shareBar("heat", {{"Crankshaft", run ? std::max(0.0, m.powerKW) : 0, kBlue}, {"Cylinder walls", run ? m.qCool * 1e-3 : 0, kOrange}, {"Hot exhaust", run ? m.qExhaust * 1e-3 : 0, kAqua}, {"Unburned", un, kYellow}, {"Friction", run ? fric : 0, kMagenta}}, "kW");
    row("Fuel burned", "%.0f kW", m.qFuel * 1e-3);
    heading("Cooling circuit");
    const auto& t = s.thermal;
    const double late = cosworth(s.spec) ? 22 : 0;
    meterRow("Leaving the engine", t.mixT - 273.15, 20, 130 + late, 108 + late, 118 + late, "%.0f \xC2\xB0""C");
    const int cores = s.spec.radiators;
    row(cores > 1 ? "Back from the radiators" : "Back from the radiator", "%.0f \xC2\xB0""C", t.coldLine[0] - 273.15);
    row("Pump flow", cores > 1 ? "%.1f L/s, %.0f %% to the radiators" : "%.1f L/s, %.0f %% to the radiator", t.flow * 1e3, 100 * t.radFlow / std::max(1e-9, t.flow));
    if (!cosworth(s.spec)) row("Thermostat", "%.0f %% open", 100 * t.thermostat);      // it has none
    double air = 0, fan = 0; for (int k = 0; k < cores; ++k) { air += t.rad[k].faceVel / cores; fan += t.rad[k].fan / cores; }
    row(cores > 1 ? "Radiators give off" : "Radiator gives off", "%.0f kW", std::max(0.0, t.qRad * 1e-3));
    row(cores > 1 ? "Air through the cores" : "Air through the core", "%.1f m/s", air);
    row(cosworth(s.spec) ? "Blowers" : cores > 1 ? "Fans" : "Fan", "%.0f %%", 100 * fan);
    row("System pressure", "%.2f bar, boils at %.0f \xC2\xB0""C", t.pressure * 1e-5, t.tsat - 273.15);
    heading("Oil circuit");
    meterRow("Gallery", t.oilGallery - 273.15, 20, 165, 138, 150, "%.0f \xC2\xB0""C");
    row(miata(s.spec) || s.spec.motorcycle() ? "In the sump" : "Returning to the tank", "%.0f \xC2\xB0""C", t.oilReturn - 273.15);
    row("Flow", "%.0f L/min at %.1f bar", s.oilFlow * 6e4, s.oilPressure * 1e-5);
    row("Viscosity", "%.1f mPa s", 1e3 * t.viscosity(t.oilGallery));
    heading("Metal, hottest cylinder");
    auto mx = [&](const double* a) { return *std::max_element(a, a + s.spec.cylinders) - 273.15; };
    row("Piston crown", "%.0f \xC2\xB0""C", mx(t.piston)); row("Cylinder head", "%.0f \xC2\xB0""C", mx(t.head)); row("Cylinder liner", "%.0f \xC2\xB0""C", mx(t.liner)); row("Exhaust valve", "%.0f \xC2\xB0""C", mx(t.exValve));
    if (!h.pipes.empty()) { double a = 0; for (int i = 0; i < s.spec.cylinders; ++i) { const auto& q = h.pipes[size_t(h.exhaust[i][0])]; for (int k = 0; k < q.n; ++k) a = std::max(a, double(s.gas[q.o + k][3])); } row("Exhaust manifold", "%.0f \xC2\xB0""C", a - 273.15); }
    if (miata(s.spec)) row("Catalyst", "%s", "none, a track car");
    else if (s.spec.bare) row("Catalysts", "%s", "none, a racing car");
    else if (s.spec.catalyst() <= 0) row("Catalysts", "%s", "removed");
    else row("Catalysts", "%.0f / %.0f \xC2\xB0""C", s.catT[0] - 273.15, s.catT[1] - 273.15);
}

static void fft(std::vector<std::complex<float>>& a) {
    const size_t n = a.size();
    for (size_t i = 1, j = 0; i < n; ++i) { size_t b = n >> 1; for (; j & b; b >>= 1) j ^= b; j ^= b; if (i < j) std::swap(a[i], a[j]); }
    for (size_t len = 2; len <= n; len <<= 1) { const float g = -2 * kPi1 / float(len); const std::complex<float> w(std::cos(g), std::sin(g)); for (size_t i = 0; i < n; i += len) { std::complex<float> z(1); for (size_t k = 0; k < len / 2; ++k) { const auto u = a[i + k], v = a[i + k + len / 2] * z; a[i + k] = u + v; a[i + k + len / 2] = u - v; z *= w; } } }
}

static void tabSound(HudState& h, SimThread& sim, const Snapshot& s) {
    note("Every sound here is computed from the simulated flow at the pipe ends and the pressures inside the engine. There are no recordings.");
    constexpr size_t N = 8192;
    static std::vector<float> w, avg(N / 2, 0.0f);
    sim.waveform(w, N);
    std::vector<std::complex<float>> z(N);
    for (size_t k = 0; k < N; ++k) z[k] = w[k] * (0.5f - 0.5f * std::cos(2 * kPi1 * float(k) / float(N)));
    fft(z);
    for (size_t k = 0; k < N / 2; ++k) { const float db = 20 * std::log10(std::abs(z[k]) * 4 / float(N) / 1.414f / 20e-6f + 1e-3f); avg[k] += 0.25f * (db - avg[k]); }
    std::vector<ImVec2> v; const double df = 48000.0 / N;
    for (size_t k = 5; double(k) * df < 5000; ++k) v.push_back({float(double(k) * df), clampv(avg[k], 20.0f, 130.0f)});
    const double f1 = s.rpm / 60 * h.slow;
    {
        Plot p("spec", "What you hear", "dB at the camera", 230, 0, 5000, 20, 120, "Hz");
        p.line(v, kBlue, 1.6f, true);
        const double fire = 0.5 * s.spec.cylinders * f1;           // one bang per cylinder every other turn
        if (s.rpm > 300 && fire > 60) { p.vline(fire, "firing"); p.vline(2 * fire, fire > 400 ? "2\xC3\x97" : nullptr); if (fire > 250) p.vline(3 * fire, "3\xC3\x97"); }
        if (p.hovered()) { const size_t k = size_t(p.hoverX() / df); if (k < avg.size()) p.readout({{kBlue, strf("%.0f dB", avg[k])}}, strf("%.0f Hz", p.hoverX()).c_str()); }
    }
    if (h.slow < 0.9) note("Time is slowed, so the sound drops in pitch by the same factor.");
    row("Level at the camera", "%.0f dB", s.spl);
    row("Firing frequency", "%.0f Hz", 0.5 * s.spec.cylinders * s.rpm / 60);
    heading("Loudest sources, one metre away");
    static double lv[4]; const float src[4] = {std::max({std::fabs(s.solo[0]), std::fabs(s.solo[1]), std::fabs(s.solo[2])}), std::max({std::fabs(s.solo[3]), std::fabs(s.solo[4]), std::fabs(s.solo[5])}), std::fabs(s.solo[6]), std::max(std::fabs(s.solo[7]), std::fabs(s.solo[8]))};
    const bool honda = miata(s.spec);
    const char* nm[4] = {s.spec.outlets() < 2 ? "Tailpipe" : "Tailpipes", honda ? "Intake" : s.spec.motorcycle() || cosworth(s.spec) ? "Intake and air box" : "Intake and surge tank", "Block and valve gear", honda ? "Radiator fan" : cosworth(s.spec) ? "Blowers" : "Radiator fans"};
    for (int k = 0; k < 4; ++k) { lv[k] = std::max(double(src[k]), lv[k] * 0.97); const double db = 20 * std::log10(lv[k] / 1.414 / 20e-6 + 1e-6); meterRow(nm[k], std::max(db, 0.0), 40, 130, 1e9, 1e10, db < 25 ? "silent" : "%.0f dB"); }
    if (!sim.hasAudio()) note("No audio output is available, so the engine runs silently.");
}

static void tabBuild(HudState& h, const Snapshot& s) {
    v10::EngineSpec& e = h.edit; const v10::EngineSpec d = v10::specOf(e.machine);
    const bool honda = miata(e), ducati = panigale(e), bmw = s1000rr(e), bike = e.motorcycle(), f1 = cosworth(e);
    note("Change the dimensions, then generate. Castings, crank, cams, manifolds and the gas network are all rebuilt from these numbers.");
    auto mm = [](const char* l, double& v, double lo, double hi, double def, const char* f) { double x = v * 1e3; if (slider(l, &x, lo, hi, f, def * 1e3)) v = x * 1e-3; };
    heading("Bottom end");
    mm("Bore", e.bore, honda ? 84 : f1 ? 92 : bike ? 77 : 78, honda ? 90 : f1 ? 98 : ducati ? 83 : bmw ? 82 : 94, d.bore, "%.1f mm"); mm("Stroke", e.stroke, honda ? 80 : f1 ? 36 : bike ? 44 : 60, honda ? 106 : f1 ? 44 : bike ? 54 : 92, d.stroke, f1 ? "%.2f mm" : "%.1f mm");
    if (!honda && !bike && !f1) slider("Bank angle", &e.bankAngle, 60, 90, "%.0f\xC2\xB0", d.bankAngle);
    slider("Compression ratio", &e.compression, 8, 15, "%.1f", d.compression);
    double fw = e.inertiaFly; if (slider(f1 ? "Clutch and gearbox shaft, inertia" : bike ? "Primary drive and clutch, inertia" : "Flywheel inertia", &fw, f1 ? 0.0015 : bike ? 0.004 : 0.03, f1 ? 0.02 : bike ? 0.03 : 0.4, bike || f1 ? "%.4f kg m\xC2\xB2" : "%.3f kg m\xC2\xB2", d.inertiaFly)) e.inertiaFly = fw;
    heading("Breathing");
    if (honda) {
        mm("Intake runner length", e.trumpetLen, 200, 330, d.trumpetLen, "%.0f mm");
        double l = e.plenumVol * 1e3; if (slider("Plenum", &l, 1.6, 5.0, "%.1f L", d.plenumVol * 1e3)) e.plenumVol = l * 1e-3;
        mm("Header primaries", e.primaryLen, 420, 520, d.primaryLen, "%.0f mm"); mm("Header secondaries", e.secondaryLen, 345, 480, d.secondaryLen, "%.0f mm");
        slider("VTEC comes in at", &e.vtecRpm, 4000, 7500, "%.0f rpm", d.vtecRpm);
    } else if (bmw) {
        mm("Movable funnel", e.hornLen, 30, 60, d.hornLen, "%.0f mm"); mm("Fixed trumpet and throttle body", e.trumpetLen, 70, 115, d.trumpetLen, "%.0f mm");
        slider("Funnels are raised at", &e.hornRpm, 7000, 13500, "%.0f rpm", d.hornRpm); slider("ShiftCam changes over at", &e.vtecRpm, 5000, 13000, "%.0f rpm", d.vtecRpm);
        mm("Header primaries", e.primaryLen, 425, 470, d.primaryLen, "%.0f mm"); mm("Header secondaries", e.secondaryLen, 285, 322, d.secondaryLen, "%.0f mm");
        slider("Partial-load cam duration", &e.intakeLow.duration, 230, 290, "%.0f\xC2\xB0", d.intakeLow.duration); mm("Partial-load valve lift", e.intakeLow.lift, 6, 10, d.intakeLow.lift, "%.1f mm");
    } else if (ducati) {
        mm("Movable horn", e.hornLen, 30, 75, d.hornLen, "%.0f mm"); mm("Fixed trumpet and throttle body", e.trumpetLen, 60, 90, d.trumpetLen, "%.0f mm");
        slider("Horns are raised at", &e.hornRpm, 9000, 15500, "%.0f rpm", d.hornRpm);
        mm("Header primaries", e.primaryLen, 420, 500, d.primaryLen, "%.0f mm"); mm("Header secondaries", e.secondaryLen, 410, 470, d.secondaryLen, "%.0f mm");
    } else if (f1) {
        mm("Trumpet length", e.trumpetLen, 45, 110, d.trumpetLen, "%.0f mm"); mm("Header length", e.primaryLen, 480, 560, d.primaryLen, "%.0f mm");
        const double had = e.primaryDia; mm("Header bore at the valves", e.primaryDia, 36, 45, d.primaryDia, "%.1f mm"); e.primaryDia2 += e.primaryDia - had; e.primaryDia3 += e.primaryDia - had;      // the steps stay what they are
    } else { mm("Intake trumpet length", e.trumpetLen, 90, 260, d.trumpetLen, "%.0f mm"); mm("Manifold tube length", e.primaryLen, 560, 800, d.primaryLen, "%.0f mm"); mm("Manifold tube bore", e.primaryDia, 36, 50, d.primaryDia, "%.1f mm"); }
    if (h.sim.matched) note("Headers, and the speeds at which cams and horns change over, are those of the matched set as long as it is fitted.");
    slider("Intake cam duration", &e.intake.duration, honda ? 262 : f1 ? 285 : bike ? 260 : 230, honda ? 350 : f1 ? 340 : 320, "%.0f\xC2\xB0", d.intake.duration); slider("Exhaust cam duration", &e.exhaust.duration, honda ? 262 : f1 ? 285 : bike ? 260 : 230, honda ? 355 : ducati ? 335 : f1 ? 340 : 310, "%.0f\xC2\xB0", d.exhaust.duration); mm("Intake valve lift", e.intake.lift, f1 ? 11 : honda || ducati ? 10 : bmw ? 9 : 7, f1 ? 17 : honda ? 15 : ducati ? 14 : bmw ? 12 : 13, d.intake.lift, "%.1f mm");
    e.borePitch = honda || bike || f1 ? std::max(d.borePitch, e.bore + 0.005) : e.bore + 0.009;
    ImGui::Dummy({0, 3});
    row("Displacement", "%.0f cm\xC2\xB3", e.displacement() * 1e6); row(strf("Piston speed at %s rpm", thousands(e.redline).c_str()).c_str(), "%.1f m/s", e.redline / 30 * e.stroke);
    if (!honda && !bike && !f1 && std::fabs(e.bankAngle - 72) > 0.5) note(strf("Away from 72\xC2\xB0 the engine fires unevenly: %.0f\xC2\xB0 and %.0f\xC2\xB0 apart.", e.bankAngle, 144 - e.bankAngle).c_str());
    if (h.building >= 0) { row(h.buildStep, "%.0f %%", 100 * h.building); }
    else if (button("Generate engine", {-1, 32}, true)) h.wantRebuild = true;
    if (button("Back to the original dimensions", {-1, 26})) e = d;
    heading("Provenance");
    if (honda) note("Published: bore, stroke, rods, 10.5:1, valve sizes, the cams' lift and duration at 0.050 inch (seat to seat they are longer, as here), throttle, header tube sizes, rev limit, gears, weight. The runners, plenum and header lengths were fitted to the car's 223 hp and 178 lb-ft at the wheels. The rest is estimated. src/core/spec.h names the source of every figure.");
    else if (bmw) note("Published: bore, stroke, 13.3:1, valve and throttle sizes, 14,600 rpm, idle, the speeds at which cam and funnels change over, 32\xC2\xB0 lean, gears, weight. The rods are 4 mm shorter than its forerunner's, which are known. Lift and duration of both lobes, ports, funnels and exhaust were fitted to BMW's power and torque, as nobody publishes them. The rest is estimated. src/core/spec.h names the source of every figure.");
    else if (ducati) note("Published: bore, stroke, 14.0:1, rods, valve sizes and angles, throttles, firing order, 16,000 / 16,500 rpm, air box, gears, weight; cam timing and pins of the 1,103 cc engine it is derived from. Ports, trumpets, exhaust and at what lift the timing counts were fitted to Ducati's power and torque. The rest is estimated. src/core/spec.h names the source of every figure.");
    else if (f1) note("Published: bore, stroke, 13.3:1, rods, valve sizes and angles, intake lift, firing order, piston and rod weights, forces at 20,000 rpm; from the rules of 2006, bore spacing, the crank's height, gears for the camshafts and that nothing may be variable. The wrist pin's weight follows from those forces. Cam timing, ports, trumpets and headers were fitted to 755 hp and 291 N m. The rest is estimated. src/core/spec.h names the source of every figure.");
    else note("Published: bore, stroke, 72\xC2\xB0 angle, 12.0:1, 9,000 / 9,500 rpm, titanium valves and rods, 3,000 rpm flaps, gear ratios. Everything else is an estimate, or was fitted so the full-load curve matches the published one.");
    (void)s;
}

static void instruments(HudState& h, SimThread& sim, const Snapshot& s, ImVec2 scr) {
    beginPanel("instruments", {scr.x - 14 - 384, 14}, {384, scr.y - 28});
    segmented("tabs", {"Cylinders", "Breathing", "Dyno", "Heat", "Sound", "Build"}, &h.tab);
    ImGui::Dummy({0, 2});
    ImGui::BeginChild("body", {0, 0});
    switch (h.tab) { case 0: tabCylinders(h, s); break; case 1: tabBreathing(h, s); break; case 2: tabDyno(h, sim, s); break; case 3: tabHeat(h, s); break; case 4: tabSound(h, sim, s); break; default: tabBuild(h, s); }
    ImGui::EndChild();
    endPanel();
}

// ---- Top: views ------------------------------------------------------------------------------------------------
static void viewBar(HudState& h, const Snapshot& s, ImVec2 scr) {
    const std::vector<Preset>& views = presets(s.spec.machine);
    const float left = h.controls ? 300.0f : 14.0f, right = h.instruments ? 412.0f : 14.0f, avail = scr.x - left - right, W = std::min(avail, 760.0f);
    std::vector<const char*> names; for (const auto& p : views) names.push_back(W < 680 ? p.brief : p.name);
    const bool extra = h.view.section || h.view.explode > 0.001f || h.view.mode > 0;
    beginPanel("views", {left + (avail - W) / 2, 14}, {W, extra ? 146.0f : 84.0f});
    int p = h.preset;
    if (segmented("preset", names, &p) || p != h.preset) { h.preset = p; const int m = h.view.mode; h.view = views[size_t(p)].view; h.view.mode = m; h.cam = views[size_t(p)].cam; }
    ImGui::SetCursorPosY(ImGui::GetCursorPosY() - 2);
    segmented("mode", {"Real materials", "Metal temperature", "Pressure waves", "Gas temperature", "Gas speed"}, &h.view.mode);
    if (extra) {
        const float w = (W - 28 - 16) / 2;
        ImGui::BeginChild("l", {w, 56});
        if (h.view.section) {
            double v = h.view.sectionPos; if (slider(h.view.sectionAxis != 0 ? "Cut position" : miata(s.spec) ? "Cut position, chain to gearbox" : s1000rr(s.spec) ? "Cut position, right to left" : panigale(s.spec) ? "Cut position, left to right" : "Cut position, front to rear", &v, 0.02, 0.98, "%.2f", views[size_t(h.preset)].view.sectionPos)) h.view.sectionPos = float(v);
        } else { double v = h.view.explode; if (slider("Exploded", &v, 0, 1, "%.2f", 0)) h.view.explode = float(v); }
        ImGui::EndChild(); ImGui::SameLine(0, 16);
        ImGui::BeginChild("r", {w, 56});
        if (h.view.mode > 0) {     // colour key
            ImDrawList* d = ImGui::GetWindowDrawList(); const ImVec2 q = ImGui::GetCursorScreenPos();
            static const char* t[] = {"", "Metal temperature, \xC2\xB0""C", "Gauge pressure, bar", "Gas temperature, \xC2\xB0""C", "Gas speed, m/s"};
            text(d, fonts.text, 12, q, kInk2, t[h.view.mode]);
            auto lin = [](float c) { c = std::clamp(1.0f - std::exp(-c * 0.95f), 0.0f, 1.0f); return int(255 * (c <= 0.0031308f ? 12.92f * c : 1.055f * std::pow(c, 1 / 2.4f) - 0.055f)); };
            auto heat = [&](float x) { static const float k[5][3] = {{0.012f, 0.012f, 0.055f}, {0.17f, 0.025f, 0.32f}, {0.62f, 0.06f, 0.18f}, {0.96f, 0.30f, 0.03f}, {1, 0.80f, 0.25f}}; const float y = std::min(x * 4, 3.999f); const int i = int(y); const float f = y - float(i); return IM_COL32(lin(k[i][0] + f * (k[i + 1][0] - k[i][0])), lin(k[i][1] + f * (k[i + 1][1] - k[i][1])), lin(k[i][2] + f * (k[i + 1][2] - k[i][2])), 255); };
            auto div = [&](float x) { const float y = x * 2 - 1, a = std::pow(std::fabs(y), 0.7f), b = std::fabs(y); const float n = 0.10f; const float r = y < 0 ? 0.02f + b * 0.23f : 0.85f + b * 0.15f, g = y < 0 ? 0.22f + b * 0.58f : 0.05f + b * 0.57f, l = y < 0 ? 0.85f + b * 0.15f : 0.02f + b * 0.16f; return IM_COL32(lin(n + a * (r - n)), lin(n + a * (g - n)), lin(0.11f + a * (l - 0.11f)), 255); };
            for (int i = 0; i < 60; ++i) { const float x0 = q.x + w * float(i) / 60, x1 = q.x + w * float(i + 1) / 60; d->AddRectFilled({x0, q.y + 17}, {x1 + 0.5f, q.y + 26}, h.view.mode == 2 ? div((float(i) + 0.5f) / 60) : heat((float(i) + 0.5f) / 60)); }
            const bool cut = h.view.section || h.view.xray;
            const char* lo = h.view.mode == 1 ? "22" : h.view.mode == 2 ? "-0.6" : h.view.mode == 3 ? "17" : "0"; const char* hi = h.view.mode == 1 ? (cut ? "287" : "827") : h.view.mode == 2 ? "+0.6" : h.view.mode == 3 ? "1,227" : "330";
            text(d, fonts.text, 11, {q.x, q.y + 28}, kInk3, lo); text(d, fonts.text, 11, {q.x + w, q.y + 28}, kInk3, hi, 1);
        } else { toggle("See through the castings", &h.view.xray); toggle("Show combustion", &h.view.flames); }
        ImGui::EndChild();
    }
    endPanel();
}

void drawHud(HudState& h, SimThread& sim, const Snapshot& s, float dt) {
    (void)dt;
    const ImVec2 scr = ImGui::GetIO().DisplaySize;
    {
        const float l = h.visible && h.controls ? 300.0f : 0, r = h.visible && h.instruments ? 412.0f : 0, t = h.visible ? 100.0f : 0, b = h.visible ? 200.0f : 0;
        h.freeX = (l - r) / scr.x; h.freeY = (b - t) / scr.y;
        h.fit = std::max((scr.y) / std::max(200.0f, scr.y - t - b), std::min(1.75f, 0.72f * scr.x / std::max(300.0f, scr.x - l - r)));
    }
    if (!h.visible) return;
    if (h.controls) controls(h, sim, s, scr);
    if (h.instruments) instruments(h, sim, s, scr);
    viewBar(h, s, scr);
    cluster(h, sim, s, scr);
    if (h.help) {
        const float W = 420, H = 330;
        beginPanel("help", {(scr.x - W) / 2, (scr.y - H) / 2}, {W, H});
        heading("Keys");
        for (auto& k : std::vector<std::pair<const char*, const char*>>{{"Space (hold)", "full throttle"}, {"Up / Down", "raise or lower the throttle"}, {"E", "start or stop the engine"}, {"1 to 8", "views"}, {"M", "next colour mode"}, {"X", "see through the castings"}, {"C", "cut the engine open"}, {"P", "pause"}, {", and .", "slower and faster time"}, {"A / Z", "shift up or down on the road"}, {"[ and ]", "hide the side panels"}, {"H", "hide everything"}, {"Mouse", "drag orbits, right-drag pans, scroll zooms"}}) row(k.first, "%s", k.second);
        endPanel();
    }
    ImDrawList* d = ImGui::GetForegroundDrawList();
    text(d, fonts.text, 11, {scr.x / 2, scr.y - 12}, kInk3, strf("? for keys    %.0f fps    solver using %.0f %% of one core", h.fps, 100 * sim.load()).c_str(), 0.5f);
}

void drawLoading(const char* name, float p, const char* step) {
    const ImVec2 s = ImGui::GetIO().DisplaySize;
    ImDrawList* d = ImGui::GetForegroundDrawList();
    const float w = 340, x = (s.x - w) / 2, y = s.y * 0.52f;
    d->AddRectFilled({0, 0}, s, rgb(0x0f1114));
    text(d, fonts.num, 30, {s.x / 2, y - 66}, kInk, name, 0.5f);
    text(d, fonts.text, 13.5f, {s.x / 2, y - 28}, kInk2, step, 0.5f);
    d->AddRectFilled({x, y}, {x + w, y + 3}, rgb(0xffffff, 30), 2);
    d->AddRectFilled({x, y}, {x + w * p, y + 3}, kAccent, 2);
}

}  // namespace app
