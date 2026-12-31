#pragma once
#include "scene.h"
#include "simthread.h"

namespace app {

// All user-facing state. The HUD edits it, the main loop acts on it.
struct HudState {
    float misfireFor = 0;              // engine seconds of uninterrupted misfiring
    SimThread::Settings sim;
    ViewOptions view;
    Camera cam;
    int preset = 1, tab = 0, cylinder = 0, load = 0;
    bool controls = true, instruments = true, visible = true, help = false, paused = false, logPV = true, table = false;
    double pedal = 0, slow = 1;             // held pedal position, time scale when not paused
    double dynoRpm = 4000;
    v10::EngineSpec edit;                    // build sheet being edited
    bool wantRebuild = false, wantSweep = false, wantCsv = false, camJump = false;
    std::vector<v10::Pipe> layout[4];        // of the gas network: with the headers the engine was sold with, and with those to match each exhaust
    std::vector<v10::Pipe> pipes; size_t pipesOf = 0;      // the one currently simulated, and its place among those
    std::vector<int> exhaust[kMaxCyl];       // the way out for each cylinder: primary first
    int iTrumpet[kMaxCyl]{}, iPort[kMaxCyl]{}, iHorn[kMaxCyl]{};      // iHorn: -1 without movable horns
    float building = -1; const char* buildStep = "";
    float fps = 0; std::string csvNote;
    float freeX = 0, freeY = 0, fit = 1;     // centre of the area between the panels (screen halves) and the zoom that fits it
};

void drawHud(HudState& h, SimThread& sim, const Snapshot& s, float dt);
void drawLoading(const char* name, float progress, const char* step);

}  // namespace app
