#pragma once
#include <array>
#include <functional>
#include <map>
#include <string>
#include <vector>
#include "../geom/mesh.h"
#include "gl.h"

namespace gfx {

using geo::Box3;
using geo::Mat4;
using geo::Mesh;
using geo::Vec3;
using geo::Xform;

enum DrawFlags : uint32_t {
    kClip = 1,        // cut away by the section plane
    kCasing = 2,      // turns to glass in x-ray view
    kNoShadow = 4,
    kNoScene = 8,     // skipped entirely this frame
    kClipCross = 16,  // cut only when the section runs across the engine
};

struct Instance {     // seven texels: model rows, previous model rows, parameters
    float m[12], pm[12], p[4];
    void set(const Xform& x, const Xform& prev, float a = 0, float b = 0, float c = 0, float d = 0);
};

struct Draw { int mesh = 0, base = 0, count = 1; uint32_t flags = 0; int cap = -1; Box3 world; };

struct CapStyle { Vec3 color{0.52f, 0.03f, 0.02f}; float hatch = 1, metal = 0, rough = 0.38f, strength = 0.35f, thermal = 0; };
struct Flame { Xform m; float bore, height, radius, T, heat, burned, seed; };
struct Particle { float p[4], c[4]; };

struct Frame {
    Vec3 eye{3, 1.5f, 3}, at{0, 0, 0};
    float shift[2] = {0, 0};                      // moves the picture's centre, in units of half the screen
    float fov = 0.6f, exposure = 1.0f, time = 0, ambient = 1.0f;
    int mode = 0;                                 // 0 real, 1 temperature, 2 pressure, 3 gas temperature, 4 gas speed
    float range[2] = {300, 1200};
    bool section = false, xray = false, cut = false;   // cut: camera jumped, drop the history
    Vec3 clipN{1, 0, 0}; float clipD = 0, glass = 1;
    float fire[10][4]{}; float fireColor[3] = {1.0f, 0.62f, 0.30f};
    float bore[10][4]{}, boreDir[2][4]{};
    Vec3 tip[3]; int tips = 3; float haze = 0;
    std::vector<Instance> inst;
    std::vector<Draw> draws;
    std::vector<Flame> flames;
    std::vector<Particle> particles;
};

constexpr int kFieldW = 1400, kFieldRows = 4;

class Renderer {
public:
    bool init(std::string& err);
    void resize(int w, int h, float scale);        // output size in pixels, internal resolution scale
    int upload(const Mesh& m);
    void replace(int id, const Mesh& m);
    void clearMeshes();
    void setCaps(std::vector<CapStyle> c) { caps_ = std::move(c); }
    void setField(const float* rgba) ;              // kFieldW x kFieldRows x 4
    void setRadiator(int layer, const float* t, int w, int h);
    void render(const Frame& f, GLuint target);
    std::function<void(const char*)> probe;         // diagnostics: called after every pass when set
    size_t triangles() const { return tris_; }
    const Box3& bounds(int mesh) const { return mesh_[size_t(mesh)].box; }
    int width() const { return outW_; }
    int height() const { return outH_; }

private:
    struct GpuMesh { GLuint vao = 0, vbo = 0, ebo = 0; GLsizei count = 0; Box3 box; };
    struct Program {
        GLuint id = 0;
        std::map<std::string, GLint> loc;
        GLint u(const char* n);
    };
    Program make(const std::vector<const char*>& vs, const std::vector<const char*>& fs, const char* name);
    void drawAll(Program& p, const Frame& f, uint32_t need, uint32_t skip);
    void quad() { glBindVertexArray(empty_); glDrawArrays(GL_TRIANGLES, 0, 3); }
    void bind(int unit, GLenum target, GLuint tex) { glActiveTexture(GLenum(GL_TEXTURE0 + unit)); glBindTexture(target, tex); }
    void makeEnvironment();
    void makeNoise();
    void capPass(const Frame& f);

    std::vector<GpuMesh> mesh_;
    std::vector<CapStyle> caps_;
    std::string err_;
    Program gbuf_, depth_, cap_, env_, ssao_, blur_, refl_, reflBlur_, light_, glass_, flame_, part_, taa_, down_, up_, final_;
    GLuint empty_ = 0, ubo_ = 0, instBuf_ = 0, instTex_ = 0, partVao_ = 0, partBuf_ = 0, cubeVao_ = 0, cubeBuf_ = 0;
    GLuint fieldTex_ = 0, radTex_ = 0, noiseTex_ = 0, envTex_ = 0, irrTex_ = 0;
    GLuint shadowTex_ = 0, shadowFbo_ = 0;
    GLuint g_[4]{}, zTex_ = 0, gFbo_ = 0, hdr_ = 0, hdrFbo_ = 0, glassZ_ = 0, glassFbo_ = 0, ao_[2]{}, aoFbo_[2]{}, mir_[2]{}, mirFbo_[2]{}, hist_[2]{}, histFbo_[2]{};
    static constexpr int kBloom = 6, kShadow = 3072;
    GLuint bloom_[kBloom]{}, bloomFbo_[kBloom]{};
    int bw_[kBloom]{}, bh_[kBloom]{};
    int outW_ = 0, outH_ = 0, w_ = 0, h_ = 0, frame_ = 0;
    float scale_ = 0;
    Mat4 prevVP_;
    bool fresh_ = true;
    std::array<float, 14> shadowKey_{};
    size_t tris_ = 0;
};

}  // namespace gfx
