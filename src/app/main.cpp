#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <thread>
#include "../../third_party/imgui/backends/imgui_impl_opengl3.h"
#include "../../third_party/imgui/backends/imgui_impl_sdl3.h"
#include "glcontext.h"
#include "hud.h"
#include "widgets.h"
#define STB_IMAGE_WRITE_IMPLEMENTATION
#include "../../third_party/stb/stb_image_write.h"

using namespace app;

namespace {

// This file becomes one program for each car; CMakeLists.txt says which
constexpr v10::Machine kCar = v10::Machine::SIM_CAR;
constexpr bool kMiata = kCar == v10::Machine::Miata, kV4r = kCar == v10::Machine::V4r, kBmw = kCar == v10::Machine::S1000rr, kF1 = kCar == v10::Machine::Ca2006;
const char* const kEngine = kMiata ? "K24" : kV4r ? "V4 R" : kBmw ? "S 1000 RR" : kF1 ? "CA2006" : "V10";
const char* const kProgram = kMiata ? "k24sim" : kV4r ? "v4rsim" : kBmw ? "s1000rrsim" : kF1 ? "ca2006sim" : "v10sim";
const char* const kTitle = kMiata ? "K24 Engine Simulator" : kV4r ? "Panigale V4 R Engine Simulator" : kBmw ? "S 1000 RR Engine Simulator" : kF1 ? "Cosworth CA2006 Engine Simulator" : "V10 Engine Simulator";

// Generates the 3D machine in the background while the window stays responsive.
struct Builder {
    std::thread th;
    std::atomic<bool> done{false}, busy{false};
    std::atomic<float> progress{0};
    std::atomic<const char*> step{"Reading the build sheet"};
    v10::EngineSpec spec;
    std::unique_ptr<v10::Engine> ref;          // supplies the pipe-to-cell mapping
    geo::Assembly out;
    void begin(const v10::EngineSpec& s) {
        if (busy) return;
        if (th.joinable()) th.join();
        spec = s; busy = true; done = false; progress = 0;
        ref = std::make_unique<v10::Engine>(s);
        th = std::thread([this] { out = geo::buildAssembly(spec, *ref, [this](float p, const char* n) { progress = p; step = n; }); done = true; });
    }
    ~Builder() { if (th.joinable()) th.join(); }
};

void adoptLayout(HudState& h, const v10::Engine& e) {
    h.layout[0] = h.pipes = e.net.pipes; h.pipesOf = 0;
    for (int f = 0; f < 3; ++f) h.layout[f + 1] = geo::matchedPipes(e.spec, e, v10::ExhaustFit(f))->net.pipes;
    for (int i = 0; i < e.spec.cylinders; ++i) { h.exhaust[i] = e.exhaustPath(i); h.iTrumpet[i] = e.iTrumpet[i]; h.iPort[i] = e.iPort[i]; h.iHorn[i] = e.iHorn[i]; }
}

// Goes to one of the eight views, keeping the colours that are chosen
void show(HudState& h, int preset) {
    const Preset& p = presets(kCar)[size_t(preset)];
    const int mode = h.view.mode;
    h.preset = preset; h.cam = p.cam; h.view = p.view; h.view.mode = mode;
}

void saveCsv(HudState& h, const std::vector<v10::DynoPoint>& d) {
    const char* name = "dyno.csv";
    FILE* f = std::fopen(name, "w");
    if (!f) { h.csvNote = "Could not write dyno.csv in the current folder."; return; }
    std::fprintf(f, "rpm,torque_Nm,power_kW,volumetric_efficiency,bsfc_g_per_kWh,exhaust_port_K\n");
    for (const auto& p : d) std::fprintf(f, "%.0f,%.1f,%.1f,%.3f,%.1f,%.0f\n", p.rpm, p.torque, p.power, p.ve, p.bsfc, p.egt);
    std::fclose(f);
    h.csvNote = "Saved dyno.csv in the folder the program was started from.";
}

}  // namespace

int main(int argc, char** argv) {
    bool audio = true, capture = false;
    std::string capPath, err;
    double capAt = 3, capPedal = 0, capSlow = 1, capHeat = 1, runFor = 0;
    bool cold = false;
    double rebuildAt = 0;
    int W = 1440, H = 900, capLoad = 0;
    HudState h;
    h.preset = 1;
    h.edit = v10::specOf(kCar);
    h.sim.octane = h.edit.fuelRON; h.sim.ctl.sweepTo = h.edit.sweepTop();
    if (kV4r || kBmw) { h.sim.ctl.sweepFrom = 3000; h.sim.ctl.sweepRate = 900; h.dynoRpm = 6000; }
    if (kF1) { h.sim.ctl.sweepFrom = 6000; h.sim.ctl.sweepRate = 1000; h.dynoRpm = 12000; }
    for (int i = 1; i < argc; ++i) {
        auto is = [&](const char* k) { return !std::strcmp(argv[i], k); };
        auto num = [&] { return i + 1 < argc ? atof(argv[++i]) : 0.0; };
        if (is("--no-audio")) audio = false;
        else if (is("--size")) { W = int(num()); H = int(num()); }
        else if (is("--capture") && i + 1 < argc) { capture = true; capPath = argv[++i]; audio = false; }   // test aid: run unseen, save one frame
        else if (is("--seconds")) runFor = num();        // quit by itself and report performance
        else if (is("--cold")) cold = true;
        else if (is("--rebuild")) rebuildAt = num();     // test aid: swap in a different engine while running
        else if (is("--solver")) h.sim.solver = int(num());
        else if (is("--race")) h.sim.exhaust = v10::ExhaustFit::Race;
        else if (is("--straight")) h.sim.exhaust = v10::ExhaustFit::Straight;
        else if (is("--matched")) h.sim.matched = true;
        else if (is("--no-leveler")) h.sim.leveler = false;
        else if (is("--at")) capAt = num();
        else if (is("--pedal")) capPedal = num();
        else if (is("--slow")) capSlow = num();
        else if (is("--load")) capLoad = int(num());
        else if (is("--rpm")) h.dynoRpm = num();
        else if (is("--heat")) capHeat = num();
        else if (is("--view")) h.preset = int(num());
        else if (is("--mode")) h.view.mode = int(num());
        else if (is("--tab")) h.tab = int(num());
        else if (is("--cyl")) h.cylinder = int(num()) - 1;
        else { std::printf("Usage: %s [--no-audio] [--size W H]\n", kProgram); return is("--help") ? 0 : 1; }
    }
    if (kF1 && (h.sim.exhaust != v10::ExhaustFit::Stock || h.sim.matched)) { std::printf("%s raced with open pipes and headers made for them: there is nothing to swap\n", kEngine); h.sim.exhaust = v10::ExhaustFit::Stock; h.sim.matched = false; }
    if (!SDL_Init(SDL_INIT_VIDEO)) { std::fprintf(stderr, "SDL could not start: %s\n", SDL_GetError()); return 1; }
    SDL_GLContext ctx = nullptr;
    SDL_Window* win = openWindow(kTitle, W, H, capture, ctx, err);
    if (!win) { std::fprintf(stderr, "No OpenGL 4.1 window: %s\n", err.c_str()); return 1; }
    SDL_SetWindowMinimumSize(win, 1180, 720);
    SDL_GL_SetSwapInterval(capture ? 0 : 1);

    ImGui::CreateContext();
    ImGui::GetIO().IniFilename = nullptr;
    ui::applyStyle();
    ui::loadFonts();
    ImGui_ImplSDL3_InitForOpenGL(win, ctx);
    ImGui_ImplOpenGL3_Init("#version 410 core");
    gfx::Renderer ren;
    if (!ren.init(err)) { std::fprintf(stderr, "Shader error:\n%s\n", err.c_str()); return 1; }

    show(h, h.preset);
    Builder build;
    build.begin(h.edit);
    SimThread sim(h.edit);
    Scene scene;
    gfx::Frame frame;
    auto snap = std::make_unique<Snapshot>();
    bool started = false, quit = false;
    Camera cam = h.cam;
    float scale = 0.72f, gpuMs = 0, fit = 1.4f;
    GLuint query[4]; glGenQueries(4, query); int qi = 0; bool qUsed[4]{};
    GLuint capTex = 0, capFbo = 0;
    int capW = 0, capH = 0;
    if (capture) {
        capW = W * 2; capH = H * 2;
        glGenTextures(1, &capTex); glBindTexture(GL_TEXTURE_2D, capTex); glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, capW, capH, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr); glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glGenFramebuffers(1, &capFbo); glBindFramebuffer(GL_FRAMEBUFFER, capFbo); glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, capTex, 0);
    }
    using clk = std::chrono::steady_clock;
    auto last = clk::now();
    const auto t0 = last;
    double sinceStart = 0;
    bool space = false, up = false, down = false;
    if (capture || runFor > 0) { h.load = capLoad; h.sim.ctl.thermalRate = capHeat; }

    while (!quit) {
        SDL_Event ev;
        ImGuiIO& io = ImGui::GetIO();
        while (SDL_PollEvent(&ev)) {
            ImGui_ImplSDL3_ProcessEvent(&ev);
            if (ev.type == SDL_EVENT_QUIT || ev.type == SDL_EVENT_WINDOW_CLOSE_REQUESTED) quit = true;
            const float speed = h.cam.dist * 0.0022f;
            if (ev.type == SDL_EVENT_MOUSE_MOTION && !io.WantCaptureMouse) {
                const bool shift = SDL_GetModState() & SDL_KMOD_SHIFT;
                if ((ev.motion.state & SDL_BUTTON_LMASK) && !shift) { h.cam.yaw += ev.motion.xrel * 0.0055f; h.cam.pitch = v10::clampv(h.cam.pitch + ev.motion.yrel * 0.0055f, -0.55f, 1.50f); }
                else if (ev.motion.state & (SDL_BUTTON_RMASK | SDL_BUTTON_MMASK | SDL_BUTTON_LMASK)) {
                    const Vec3 f = geo::normalize(h.cam.at - h.cam.eye()), r = geo::normalize(geo::cross(f, {0, 1, 0})), u = geo::cross(r, f);
                    h.cam.at += r * (-ev.motion.xrel * speed * 0.55f) + u * (ev.motion.yrel * speed * 0.55f);
                }
            }
            if (ev.type == SDL_EVENT_MOUSE_WHEEL && !io.WantCaptureMouse) h.cam.dist = v10::clampv(h.cam.dist * std::exp(-ev.wheel.y * 0.08f), 0.25f, 9.0f);
            if (ev.type == SDL_EVENT_PINCH_UPDATE && !io.WantCaptureMouse) h.cam.dist = v10::clampv(h.cam.dist / std::max(0.5f, ev.pinch.scale), 0.25f, 9.0f);
            const bool dn = ev.type == SDL_EVENT_KEY_DOWN;
            if ((dn || ev.type == SDL_EVENT_KEY_UP) && !io.WantTextInput) {
                const SDL_Keycode k = ev.key.key;
                if (k == SDLK_SPACE) space = dn;
                if (k == SDLK_UP || k == SDLK_W) up = dn;
                if (k == SDLK_DOWN || k == SDLK_S) down = dn;
                if (dn && !ev.key.repeat) {
                    if (k == SDLK_E) { if (sim.ignition() && snap->rpm > 400) sim.key(false); else sim.crank(); }
                    if (k == SDLK_P) h.paused = !h.paused;
                    if (k == SDLK_X) h.view.xray = !h.view.xray;
                    if (k == SDLK_C) h.view.section = !h.view.section;
                    if (k == SDLK_M) h.view.mode = (h.view.mode + 1) % 5;
                    if (k == SDLK_H) h.visible = !h.visible;
                    if (k == SDLK_LEFTBRACKET) h.controls = !h.controls;
                    if (k == SDLK_RIGHTBRACKET) h.instruments = !h.instruments;
                    if (k == SDLK_COMMA) h.slow = std::max(1.0 / 500, h.slow / 2);
                    if (k == SDLK_PERIOD) h.slow = std::min(1.0, h.slow * 2);
                    if (k == SDLK_SLASH || k == SDLK_QUESTION) h.help = !h.help;
                    if (k == SDLK_A) sim.shift(snap->car.gear + 1);
                    if (k == SDLK_Z) sim.shift(snap->car.gear - 1);
                    if (k == SDLK_ESCAPE) { if (h.help) h.help = false; else h.visible = true; }
                    if (k == SDLK_F) SDL_SetWindowFullscreen(win, !(SDL_GetWindowFlags(win) & SDL_WINDOW_FULLSCREEN));
                    if (k >= SDLK_1 && k <= SDLK_8) show(h, int(k - SDLK_1));
                }
            }
        }
        const auto now = clk::now();
        const float dt = std::min(0.1f, std::chrono::duration<float>(now - last).count());
        last = now;
        h.fps += ((dt > 0 ? 1 / dt : 0) - h.fps) * 0.05f;

        // --- Finished builds are uploaded here, on the render thread ---
        if (build.busy && build.done) {
            build.th.join();
            scene.adopt(build.spec, std::move(build.out), ren);
            adoptLayout(h, *build.ref);
            if (started) sim.rebuild(build.spec);
            build.busy = false;
            if (!started) { started = true; sim.set(h.sim); sim.start(audio); if (cold) sim.restart(false); if ((capture || runFor > 0) && capPedal >= 0) sim.crank(); }
        }
        h.building = build.busy ? build.progress.load() : -1.0f; h.buildStep = build.step;

        // --- Controls ---
        if (up) h.pedal = std::min(1.0, h.pedal + dt * 0.9);
        if (down) h.pedal = std::max(0.0, h.pedal - dt * 1.6);
        if ((capture || runFor > 0) && sinceStart > 1.6) h.pedal = std::max(0.0, capPedal);
        if (capture && sinceStart > capAt - 1.0) h.slow = capSlow;
        const bool sweeping = h.load == 2 && !snap->sweepDone && snap->sweepRpm > 0;
        if (h.load == 2 && snap->sweepDone && snap->sweepRpm > 0) { h.load = 0; h.sim.ctl.mode = v10::LoadMode::Neutral; h.pedal = 0; }      // finished: let it idle
        const double want = space || sweeping ? 1.0 : h.pedal;
        h.sim.ctl.pedal += v10::clampv(want - h.sim.ctl.pedal, -double(dt) * 9.0, double(dt) * 7.0);
        h.sim.timeScale = h.paused ? 0 : h.slow > 0.97 ? 1.0 : h.slow;
        {   // the camera is the listener
            const Vec3 e = cam.eye(), f = geo::normalize(cam.at - e), r = geo::normalize(geo::cross(f, {0, 1, 0}));
            h.sim.ear.pos = {e.x, std::max(e.y, -0.4f), e.z}; h.sim.ear.right = {r.x, r.y, r.z};
        }
        sim.set(h.sim);
        if (h.wantSweep) { h.wantSweep = false; h.load = 2; h.sim.ctl.mode = v10::LoadMode::DynoSweep; sim.set(h.sim); sim.startSweep(); if (!sim.ignition() || snap->rpm < 400) sim.crank(); }
        if (rebuildAt > 0 && sinceStart > rebuildAt) { rebuildAt = 0; if (kMiata) { h.edit.stroke = 0.0860; h.edit.primaryLen = 0.52; h.edit.trumpetLen = 0.20; } else if (kV4r) { h.edit.stroke = 0.0535; h.edit.primaryLen = 0.43; h.edit.hornLen = 0.040; } else if (kBmw) { h.edit.stroke = 0.0540; h.edit.primaryLen = 0.43; h.edit.hornLen = 0.035; } else if (kF1) { h.edit.stroke = 0.0420; h.edit.primaryLen = 0.53; h.edit.trumpetLen = 0.080; } else { h.edit.bankAngle = 90; h.edit.bore = 0.092; h.edit.stroke = 0.0752; h.edit.borePitch = 0.101; h.edit.primaryLen = 0.66; } h.wantRebuild = true; }
        if (h.wantRebuild) { h.wantRebuild = false; build.begin(h.edit); }
        if (h.wantCsv) { h.wantCsv = false; saveCsv(h, sim.dyno()); }
        sim.latest(snap);
        if (const size_t k = snap->spec.match ? 1 + size_t(snap->spec.exhaustFit) : 0; started && k != h.pipesOf) { h.pipes = h.layout[k]; h.pipesOf = k; }
        const float g = 1 - std::exp(-dt * 7.0f);      // glide between views
        cam.at = geo::lerp(cam.at, h.cam.at, g); cam.yaw += (h.cam.yaw - cam.yaw) * g; cam.pitch += (h.cam.pitch - cam.pitch) * g; cam.dist += (h.cam.dist - cam.dist) * g; cam.fov = h.cam.fov;

        int pw, ph;
        SDL_GetWindowSizeInPixels(win, &pw, &ph);
        if (capture) { pw = capW; ph = capH; }
        const GLuint target = capture ? capFbo : 0;

        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplSDL3_NewFrame();
        if (capture) { io.DisplaySize = {float(W), float(H)}; io.DisplayFramebufferScale = {2, 2}; }
        ImGui::NewFrame();
        if (!started) drawLoading(kEngine, build.progress, build.step);
        else drawHud(h, sim, *snap, dt);
        ImGui::Render();

        if (started) {
            sinceStart += dt;
            // Resolution follows the GPU: full sharpness when there is time, smooth motion when there is not
            GLuint avail = 0; const int old = (qi + 1) & 3;
            if (qUsed[old]) { glGetQueryObjectuiv(query[old], GL_QUERY_RESULT_AVAILABLE, &avail); if (avail) { GLuint64 ns = 0; glGetQueryObjectui64v(query[old], GL_QUERY_RESULT, &ns); gpuMs += (float(ns) * 1e-6f - gpuMs) * 0.1f; qUsed[old] = false; } }
            static float held = 0; held += dt;
            if (!capture && held > 0.8f && gpuMs > 0.1f) {
                float s2 = scale;
                if (gpuMs > 13.5f || h.fps < 50) s2 = std::max(0.45f, scale - 0.06f); else if (gpuMs < 9.0f && h.fps > 57) s2 = std::min(1.0f, scale + 0.04f);
                if (s2 != scale) { scale = s2; held = 0; }
            }
            ren.resize(pw, ph, capture ? 1.0f : scale);
            fit += (h.fit - fit) * g;
            Camera shown = cam; shown.dist *= fit;          // step back so the subject fits between the panels
            scene.frame(*snap, h.view, shown, dt * float(h.sim.timeScale), ren, frame);
            frame.time = std::chrono::duration<float>(now - t0).count();
            frame.shift[0] += (h.freeX - frame.shift[0]) * g; frame.shift[1] += (h.freeY - frame.shift[1]) * g;
            frame.cut = false;
            const bool q = !qUsed[qi];
            if (q) glBeginQuery(GL_TIME_ELAPSED, query[qi]);
            ren.render(frame, target);
            if (q) { glEndQuery(GL_TIME_ELAPSED); qUsed[qi] = true; }
            qi = (qi + 1) & 3;
        } else { glBindFramebuffer(GL_FRAMEBUFFER, target); glViewport(0, 0, pw, ph); glClearColor(0.004f, 0.005f, 0.006f, 1); glClear(GL_COLOR_BUFFER_BIT); }
        glBindFramebuffer(GL_FRAMEBUFFER, target);
        glViewport(0, 0, pw, ph);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

        if (capture) {
            glFinish();
            if (started && sinceStart > capAt) {
                std::vector<uint8_t> px(size_t(capW) * size_t(capH) * 4);
                glPixelStorei(GL_PACK_ALIGNMENT, 1);
                glReadPixels(0, 0, capW, capH, GL_RGBA, GL_UNSIGNED_BYTE, px.data());
                for (size_t k = 3; k < px.size(); k += 4) px[k] = 255;
                stbi_flip_vertically_on_write(1);
                stbi_write_png(capPath.c_str(), capW, capH, 4, px.data(), capW * 4);
                std::printf("%s: %.0f fps, GPU %.1f ms, solver %.0f %% of a core, %.0f rpm, %.2f M triangles\n", capPath.c_str(), double(h.fps), double(gpuMs), 100 * sim.load(), snap->rpm, double(ren.triangles()) * 1e-6);
                quit = true;
            }
        } else SDL_GL_SwapWindow(win);
        if (runFor > 0 && sinceStart > runFor) {
            std::printf("%.1f fps, GPU %.1f ms at %.0f %% of %d x %d, %s solver %.0f %% of a core, %d audio underruns, %.0f rpm, %.0f km/h\n", double(h.fps), double(gpuMs), 100 * double(scale), pw, ph, sim.light() ? "light" : "full", 100 * sim.load(), sim.underruns(), snap->rpm, snap->car.v * 3.6);
            quit = true;
        }
    }
    sim.stop();
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplSDL3_Shutdown();
    ImGui::DestroyContext();
    SDL_GL_DestroyContext(ctx);
    SDL_DestroyWindow(win);
    SDL_Quit();
    return 0;
}
