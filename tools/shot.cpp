// Renders a still of the running engine to a PNG without opening a window.
#include <chrono>
#include <cstdio>
#include <cstring>
#include <map>
#include "../src/app/glcontext.h"
#include "../src/app/scene.h"
#define STB_IMAGE_WRITE_IMPLEMENTATION
#include "../third_party/stb/stb_image_write.h"

using namespace app;

int main(int argc, char** argv) {
    std::string out = "shot.png", err;
    int W = 1600, H = 1000, frames = 24;
    double rpm = 3000, pedal = 0.4, warm = 0.5, thermalRate = 1;
    float scale = 1;
    bool prof = false, matched = false;
    v10::ExhaustFit fit = v10::ExhaustFit::Stock;
    v10::EngineSpec spec;
    std::vector<std::pair<std::string, std::string>> set;
    ViewOptions v; Camera cam;
    for (int i = 1; i + 1 < argc; ++i) if (!std::strcmp(argv[i], "-car")) spec = !std::strcmp(argv[i + 1], "miata") ? v10::miataK24() : !std::strcmp(argv[i + 1], "v4r") ? v10::panigaleV4R() : !std::strcmp(argv[i + 1], "s1000rr") ? v10::bmwS1000RR() : !std::strcmp(argv[i + 1], "ca2006") ? v10::cosworthCA2006() : spec;
    const std::vector<Preset>& views = presets(spec.machine);
    cam = views[1].cam;
    std::vector<std::string> shots;                    // several views from one build: "name:preset"
    for (int i = 1; i < argc; ++i) {
        auto is = [&](const char* k) { return !std::strcmp(argv[i], k); };
        auto num = [&] { return i + 1 < argc ? float(atof(argv[++i])) : 0.0f; };
        if (is("-o")) out = argv[++i];
        else if (is("-size")) { W = int(num()); H = int(num()); }
        else if (is("-rpm")) rpm = num();
        else if (is("-pedal")) pedal = num();
        else if (is("-warm")) warm = num();
        else if (is("-heat")) thermalRate = num();
        else if (is("-frames")) frames = int(num());
        else if (is("-preset")) { const int p = int(num()); cam = views[size_t(p)].cam; v = views[size_t(p)].view; }
        else if (is("-at")) { cam.at.x = num(); cam.at.y = num(); cam.at.z = num(); }
        else if (is("-orbit")) { cam.yaw = num(); cam.pitch = num(); cam.dist = num(); }
        else if (is("-mode")) v.mode = int(num());
        else if (is("-xray")) v.xray = true;
        else if (is("-car")) ++i;                      // dealt with above
        else if (is("-race")) fit = v10::ExhaustFit::Race;
        else if (is("-straight")) fit = v10::ExhaustFit::Straight;
        else if (is("-matched")) matched = true;
        else if (is("-scale")) scale = num();
        else if (is("-prof")) prof = true;
        else if (is("-solid")) { v.xray = false; v.section = false; v.explode = 0; }
        else if (is("-section")) { v.section = true; v.sectionAxis = int(num()); v.sectionPos = num(); }
        else if (is("-explode")) v.explode = num();
        else if (is("-hide")) { for (const char* c = argv[++i]; *c; ++c) v.show[*c - 'a'] = false; }
        else if (is("-shots")) { std::string s = argv[++i]; size_t a = 0; while (a < s.size()) { const size_t b = s.find(',', a); shots.push_back(s.substr(a, b - a)); if (b == std::string::npos) break; a = b + 1; } }
        else { std::printf("unknown option %s\n", argv[i]); return 1; }
    }
    if (!SDL_Init(SDL_INIT_VIDEO)) { std::printf("SDL: %s\n", SDL_GetError()); return 1; }
    SDL_GLContext ctx;
    SDL_Window* win = openWindow("shot", 64, 64, true, ctx, err);
    if (!win) { std::printf("window: %s\n", err.c_str()); return 1; }
    gfx::Renderer ren;
    if (!ren.init(err)) { std::printf("%s\n", err.c_str()); return 1; }
    auto t0 = std::chrono::steady_clock::now();
    auto ms = [&] { const auto t = std::chrono::steady_clock::now(); const double d = std::chrono::duration<double, std::milli>(t - t0).count(); t0 = t; return d; };

    const v10::Engine sold(spec);                      // its pipes are what the picture is drawn for
    auto e = std::make_unique<v10::Engine>(spec.fitted(fit, matched));
    e->ctl.ignition = true; e->ctl.mode = v10::LoadMode::DynoHold; e->ctl.dynoRpm = rpm; e->ctl.pedal = pedal; e->ctl.thermalRate = thermalRate;
    for (double& o : e->om) o = rpm * v10::kRpm;
    e->run(warm);
    const double tSim = ms();
    Scene scene;
    scene.build(spec, sold, ren);
    std::printf("simulated %.1f s in %.0f ms, built %zu parts, %.2f M triangles in %.0f ms\n", warm, tSim, scene.assembly().parts.size(), double(scene.assembly().tris()) * 1e-6, ms());

    GLuint tex, fbo;
    glGenTextures(1, &tex); glBindTexture(GL_TEXTURE_2D, tex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, W, H, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glGenFramebuffers(1, &fbo); glBindFramebuffer(GL_FRAMEBUFFER, fbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex, 0);
    ren.resize(W, H, scale);
    auto snap = std::make_unique<Snapshot>();
    std::vector<float> peak;
    gfx::Frame f;
    std::vector<uint8_t> px(size_t(W) * size_t(H) * 4);
    auto take = [&](const std::string& path) {
        capture(*e, *snap, peak, &sold.net.pipes);
        for (int k = 0; k < frames; ++k) { scene.frame(*snap, v, cam, 1.0f / 60, ren, f); f.time = float(k) / 60; f.cut = k == 0; ren.render(f, fbo); }
        glFinish();
        glBindFramebuffer(GL_FRAMEBUFFER, fbo);
        glPixelStorei(GL_PACK_ALIGNMENT, 1);
        glReadPixels(0, 0, W, H, GL_RGBA, GL_UNSIGNED_BYTE, px.data());
        for (size_t k = 3; k < px.size(); k += 4) px[k] = 255;
        stbi_flip_vertically_on_write(1);
        stbi_write_png(path.c_str(), W, H, 4, px.data(), W * 4);
        std::printf("%s: %.1f ms per frame, %.2f M triangles drawn, GL error %d\n", path.c_str(), ms() / frames, double(ren.triangles()) * 1e-6, int(glGetError()));
    };
    std::map<std::string, double> cost;
    if (prof) ren.probe = [&](const char* n) { glFinish(); cost[n] += ms() / frames; };
    if (shots.empty()) take(out);
    for (auto& c : cost) std::printf("  %-12s %5.2f ms\n", c.first.c_str(), c.second);
    for (const std::string& s : shots) {
        const size_t c = s.find(':');
        const Preset& p = views[size_t(atoi(s.substr(c + 1).c_str()))];
        cam = p.cam; const int mode = v.mode; v = p.view; v.mode = mode;
        take(out + "_" + s.substr(0, c) + ".png");
    }
    SDL_Quit();
    return 0;
}
