#include "renderer.h"
#include <cstring>
#include "shaders.h"

namespace gfx {

using namespace geo;

void Instance::set(const Xform& x, const Xform& q, float a, float b, float c, float d) {
    auto rows = [](const Xform& t, float* o) {
        const float r[12] = {t.X.x, t.Y.x, t.Z.x, t.T.x, t.X.y, t.Y.y, t.Z.y, t.T.y, t.X.z, t.Y.z, t.Z.z, t.T.z};
        std::memcpy(o, r, sizeof r);
    };
    rows(x, m); rows(q, pm);
    p[0] = a; p[1] = b; p[2] = c; p[3] = d;
}

GLint Renderer::Program::u(const char* n) {
    auto it = loc.find(n);
    if (it != loc.end()) return it->second;
    return loc[n] = glGetUniformLocation(id, n);
}

Renderer::Program Renderer::make(const std::vector<const char*>& vs, const std::vector<const char*>& fs, const char* name) {
    Program p;
    auto compile = [&](GLenum type, const std::vector<const char*>& src) {
        std::vector<const char*> all{glsl::kCommon};
        all.insert(all.end(), src.begin(), src.end());
        const GLuint s = glCreateShader(type);
        glShaderSource(s, GLsizei(all.size()), all.data(), nullptr);
        glCompileShader(s);
        GLint ok = 0;
        glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
        if (!ok) { char log[4096]; glGetShaderInfoLog(s, sizeof log, nullptr, log); err_ += std::string(name) + (type == GL_VERTEX_SHADER ? " vertex: " : " fragment: ") + log + "\n"; }
        return s;
    };
    const GLuint a = compile(GL_VERTEX_SHADER, vs), b = compile(GL_FRAGMENT_SHADER, fs);
    p.id = glCreateProgram();
    glAttachShader(p.id, a); glAttachShader(p.id, b);
    glLinkProgram(p.id);
    GLint ok = 0;
    glGetProgramiv(p.id, GL_LINK_STATUS, &ok);
    if (!ok) { char log[4096]; glGetProgramInfoLog(p.id, sizeof log, nullptr, log); err_ += std::string(name) + " link: " + log + "\n"; }
    glDeleteShader(a); glDeleteShader(b);
    glUseProgram(p.id);
    const GLuint blk = glGetUniformBlockIndex(p.id, "Frame");
    if (blk != GL_INVALID_INDEX) glUniformBlockBinding(p.id, blk, 0);
    // Fixed texture units
    const std::pair<const char*, int> units[] = {{"uInst", 0}, {"uField", 1}, {"uNoise", 2}, {"uRad", 3}, {"uEnv", 4}, {"uIrr", 5}, {"uShadowMap", 6}, {"uDepth", 7}, {"uG0", 8}, {"uG1", 9}, {"uG2", 10}, {"uAO", 11},
                                                 {"uPrevColor", 12}, {"uSrc", 13}, {"uRefl", 13}, {"uBloom", 14}, {"uCur", 8}, {"uHist", 9}, {"uVel", 10}};
    for (auto& q : units) { const GLint l = glGetUniformLocation(p.id, q.first); if (l >= 0) glUniform1i(l, q.second); }
    return p;
}

bool Renderer::init(std::string& err) {
    using namespace glsl;
    gbuf_ = make({kSceneVS}, {kSurface, kGBufFS}, "gbuffer");
    depth_ = make({kSceneVS}, {kDepthFS}, "depth");
    cap_ = make({kCapVS}, {kCapFS}, "section");
    env_ = make({kQuadVS}, {kEnvFn, kEnvFS}, "environment");
    ssao_ = make({kQuadVS}, {kSsaoFS}, "ssao");
    blur_ = make({kQuadVS}, {kAoBlurFS}, "ao blur");
    refl_ = make({kQuadVS}, {kReflFS}, "floor reflection");
    reflBlur_ = make({kQuadVS}, {kReflBlurFS}, "reflection blur");
    light_ = make({kQuadVS}, {kEnvFn, kLightFn, kLightFS}, "lighting");
    glass_ = make({kSceneVS}, {kSurface, kLightFn, kGlassFS}, "glass");
    flame_ = make({kFlameVS}, {"uniform sampler3D uNoise;\n", kFlameFS}, "flame");
    part_ = make({kPartVS}, {kPartFS}, "particles");
    taa_ = make({kQuadVS}, {kTaaFS}, "taa");
    down_ = make({kQuadVS}, {kDownFS}, "bloom down");
    up_ = make({kQuadVS}, {kUpFS}, "bloom up");
    final_ = make({kQuadVS}, {kFinalFS}, "final");
    if (!err_.empty()) { err = err_; return false; }

    glGenVertexArrays(1, &empty_);
    glGenBuffers(1, &ubo_);
    glBindBuffer(GL_UNIFORM_BUFFER, ubo_);
    glBufferData(GL_UNIFORM_BUFFER, 1024, nullptr, GL_DYNAMIC_DRAW);
    glBindBufferBase(GL_UNIFORM_BUFFER, 0, ubo_);
    glGenBuffers(1, &instBuf_);
    glBindBuffer(GL_TEXTURE_BUFFER, instBuf_);
    glBufferData(GL_TEXTURE_BUFFER, 1024, nullptr, GL_STREAM_DRAW);
    glGenTextures(1, &instTex_);
    glBindTexture(GL_TEXTURE_BUFFER, instTex_);
    glTexBuffer(GL_TEXTURE_BUFFER, GL_RGBA32F, instBuf_);

    glGenVertexArrays(1, &partVao_); glGenBuffers(1, &partBuf_);
    glBindVertexArray(partVao_); glBindBuffer(GL_ARRAY_BUFFER, partBuf_);
    for (GLuint k = 0; k < 2; ++k) { glEnableVertexAttribArray(k); glVertexAttribPointer(k, 4, GL_FLOAT, GL_FALSE, sizeof(Particle), reinterpret_cast<void*>(size_t(k) * 16)); glVertexAttribDivisor(k, 1); }

    // Unit cylinder shell used to launch the flame ray march (y 0..1, radius 1)
    const Mesh c = cylinder(1.0f, 1.0f, 28, 0.0f);
    std::vector<Vec3> tri;
    for (uint32_t k : c.i) tri.push_back(c.v[k].p);
    glGenVertexArrays(1, &cubeVao_); glGenBuffers(1, &cubeBuf_);
    glBindVertexArray(cubeVao_); glBindBuffer(GL_ARRAY_BUFFER, cubeBuf_);
    glBufferData(GL_ARRAY_BUFFER, GLsizeiptr(tri.size() * sizeof(Vec3)), tri.data(), GL_STATIC_DRAW);
    glEnableVertexAttribArray(0); glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(Vec3), nullptr);

    auto tex2D = [&](GLuint& t, GLint fmt, int w, int h, GLenum f, GLenum type, GLint filt) {
        glGenTextures(1, &t); glBindTexture(GL_TEXTURE_2D, t);
        glTexImage2D(GL_TEXTURE_2D, 0, fmt, w, h, 0, f, type, nullptr);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, filt); glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, filt);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE); glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    };
    tex2D(fieldTex_, GL_RGBA32F, kFieldW, kFieldRows, GL_RGBA, GL_FLOAT, GL_NEAREST);
    const std::vector<float> zero(size_t(kFieldW) * kFieldRows * 4, 300.0f);
    setField(zero.data());
    glGenTextures(1, &radTex_); glBindTexture(GL_TEXTURE_2D_ARRAY, radTex_);
    glTexImage3D(GL_TEXTURE_2D_ARRAY, 0, GL_R32F, 24, 14, 3, 0, GL_RED, GL_FLOAT, nullptr);
    glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_MIN_FILTER, GL_LINEAR); glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE); glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);

    tex2D(shadowTex_, GL_DEPTH_COMPONENT32F, kShadow, kShadow, GL_DEPTH_COMPONENT, GL_FLOAT, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_COMPARE_REF_TO_TEXTURE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_FUNC, GL_LEQUAL);
    glGenFramebuffers(1, &shadowFbo_); glBindFramebuffer(GL_FRAMEBUFFER, shadowFbo_);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, shadowTex_, 0);
    glDrawBuffer(GL_NONE); glReadBuffer(GL_NONE);
    glEnable(GL_TEXTURE_CUBE_MAP_SEAMLESS);
    makeNoise();
    makeEnvironment();
    return true;
}

void Renderer::makeNoise() {
    constexpr int N = 64;
    std::vector<uint8_t> d(size_t(N) * N * N * 4);
    auto hash = [](int x, int y, int z, int c) { uint32_t h = uint32_t(x) * 374761393u + uint32_t(y) * 668265263u + uint32_t(z) * 2147483647u + uint32_t(c) * 1274126177u; h = (h ^ (h >> 13)) * 1274126177u; h ^= h >> 16; return float(h & 0xffff) / 65535.0f; };
    for (int c = 0; c < 4; ++c)
        for (int z = 0; z < N; ++z) for (int y = 0; y < N; ++y) for (int x = 0; x < N; ++x) {
            float s = 0, a = 0.5f, w = 0;
            for (int o = 0, P = 8; o < 3; ++o, P *= 2) {           // periodic value noise, three octaves
                const float fx = float(x) * float(P) / N, fy = float(y) * float(P) / N, fz = float(z) * float(P) / N;
                const int ix = int(fx), iy = int(fy), iz = int(fz);
                const auto S = [](float t) { return t * t * (3 - 2 * t); };
                const float u = S(fx - float(ix)), v = S(fy - float(iy)), t = S(fz - float(iz));
                float q = 0;
                for (int k = 0; k < 8; ++k) q += hash((ix + (k & 1)) % P, (iy + ((k >> 1) & 1)) % P, (iz + (k >> 2)) % P, c * 7 + o) * (k & 1 ? u : 1 - u) * ((k >> 1) & 1 ? v : 1 - v) * (k >> 2 ? t : 1 - t);
                s += a * q; w += a; a *= 0.6f;
            }
            d[size_t(((z * N + y) * N + x) * 4 + c)] = uint8_t(clampf((s / w - 0.5f) * 1.7f + 0.5f, 0, 1) * 255.0f);
        }
    glGenTextures(1, &noiseTex_); glBindTexture(GL_TEXTURE_3D, noiseTex_);
    glTexImage3D(GL_TEXTURE_3D, 0, GL_RGBA8, N, N, N, 0, GL_RGBA, GL_UNSIGNED_BYTE, d.data());
    glGenerateMipmap(GL_TEXTURE_3D);
    glTexParameteri(GL_TEXTURE_3D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR); glTexParameteri(GL_TEXTURE_3D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    for (GLenum w : {GL_TEXTURE_WRAP_S, GL_TEXTURE_WRAP_T, GL_TEXTURE_WRAP_R}) glTexParameteri(GL_TEXTURE_3D, w, GL_REPEAT);
}

void Renderer::makeEnvironment() {
    GLuint src, fbo;
    auto cube = [&](GLuint& t, int size, int mips) {
        glGenTextures(1, &t); glBindTexture(GL_TEXTURE_CUBE_MAP, t);
        for (int f = 0; f < 6; ++f) for (int m = 0; m < mips; ++m) glTexImage2D(GLenum(GL_TEXTURE_CUBE_MAP_POSITIVE_X + f), m, GL_RGBA16F, size >> m, size >> m, 0, GL_RGBA, GL_HALF_FLOAT, nullptr);
        glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MIN_FILTER, mips > 1 ? GL_LINEAR_MIPMAP_LINEAR : GL_LINEAR);
        glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MAX_LEVEL, mips - 1);
    };
    cube(src, 256, 9); cube(envTex_, 256, 7); cube(irrTex_, 16, 1);
    glGenFramebuffers(1, &fbo); glBindFramebuffer(GL_FRAMEBUFFER, fbo);
    glDisable(GL_DEPTH_TEST); glDisable(GL_BLEND); glDisable(GL_CULL_FACE);
    glUseProgram(env_.id);
    auto fill = [&](GLuint t, int size, int mip, int pass, float rough) {
        for (int f = 0; f < 6; ++f) {
            glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GLenum(GL_TEXTURE_CUBE_MAP_POSITIVE_X + f), t, mip);
            glViewport(0, 0, size >> mip, size >> mip);
            glUniform1i(env_.u("uFace"), f); glUniform1i(env_.u("uPass"), pass); glUniform1f(env_.u("uRough"), rough);
            quad();
        }
    };
    bind(13, GL_TEXTURE_CUBE_MAP, irrTex_);       // the first pass samples nothing, but the driver wants a complete texture
    fill(src, 256, 0, 0, 0);
    bind(13, GL_TEXTURE_CUBE_MAP, src); glGenerateMipmap(GL_TEXTURE_CUBE_MAP);
    fill(envTex_, 256, 0, 0, 0);
    for (int m = 1; m < 7; ++m) fill(envTex_, 256, m, 1, float(m) / 6.0f);
    fill(irrTex_, 16, 0, 2, 0);
    glDeleteFramebuffers(1, &fbo); glDeleteTextures(1, &src);
}

void Renderer::resize(int W, int H, float s) {
    if (W == outW_ && H == outH_ && s == scale_) return;
    outW_ = W; outH_ = H; scale_ = s;
    w_ = std::max(16, int(float(W) * s)); h_ = std::max(16, int(float(H) * s));
    auto tex = [&](GLuint& t, GLint fmt, int w, int h, GLenum f, GLenum type, GLint filt) {
        if (!t) glGenTextures(1, &t);
        glBindTexture(GL_TEXTURE_2D, t);
        glTexImage2D(GL_TEXTURE_2D, 0, fmt, w, h, 0, f, type, nullptr);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, filt); glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, filt);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE); glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    };
    auto fbo = [&](GLuint& f, std::initializer_list<GLuint> col, GLuint depth) {
        if (!f) glGenFramebuffers(1, &f);
        glBindFramebuffer(GL_FRAMEBUFFER, f);
        GLenum k = GL_COLOR_ATTACHMENT0; std::vector<GLenum> bufs;
        for (GLuint t : col) { glFramebufferTexture2D(GL_FRAMEBUFFER, k, GL_TEXTURE_2D, t, 0); bufs.push_back(k++); }
        if (depth) glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_TEXTURE_2D, depth, 0);
        if (bufs.empty()) glDrawBuffer(GL_NONE); else glDrawBuffers(GLsizei(bufs.size()), bufs.data());
    };
    tex(g_[0], GL_RGBA8, w_, h_, GL_RGBA, GL_UNSIGNED_BYTE, GL_NEAREST);
    tex(g_[1], GL_RGBA16F, w_, h_, GL_RGBA, GL_HALF_FLOAT, GL_NEAREST);
    tex(g_[2], GL_RGBA16F, w_, h_, GL_RGBA, GL_HALF_FLOAT, GL_NEAREST);
    tex(g_[3], GL_RG16F, w_, h_, GL_RG, GL_HALF_FLOAT, GL_NEAREST);
    tex(zTex_, GL_DEPTH32F_STENCIL8, w_, h_, GL_DEPTH_STENCIL, GL_FLOAT_32_UNSIGNED_INT_24_8_REV, GL_NEAREST);
    tex(glassZ_, GL_DEPTH32F_STENCIL8, w_, h_, GL_DEPTH_STENCIL, GL_FLOAT_32_UNSIGNED_INT_24_8_REV, GL_NEAREST);
    tex(hdr_, GL_RGBA16F, w_, h_, GL_RGBA, GL_HALF_FLOAT, GL_LINEAR);
    fbo(gFbo_, {g_[0], g_[1], g_[2], g_[3]}, zTex_);
    fbo(hdrFbo_, {hdr_}, 0);
    fbo(glassFbo_, {hdr_}, glassZ_);
    for (int k = 0; k < 2; ++k) {
        tex(ao_[k], GL_R8, w_ / 2, h_ / 2, GL_RED, GL_UNSIGNED_BYTE, GL_LINEAR); fbo(aoFbo_[k], {ao_[k]}, 0);
        tex(mir_[k], GL_RGBA16F, w_ / 2, h_ / 2, GL_RGBA, GL_HALF_FLOAT, GL_LINEAR); fbo(mirFbo_[k], {mir_[k]}, 0);
        tex(hist_[k], GL_RGBA16F, w_, h_, GL_RGBA, GL_HALF_FLOAT, GL_LINEAR); fbo(histFbo_[k], {hist_[k]}, 0);
    }
    int bw = w_ / 2, bh = h_ / 2;
    for (int k = 0; k < kBloom; ++k) {
        bw_[k] = std::max(2, bw); bh_[k] = std::max(2, bh);
        tex(bloom_[k], GL_R11F_G11F_B10F, bw_[k], bh_[k], GL_RGB, GL_FLOAT, GL_LINEAR); fbo(bloomFbo_[k], {bloom_[k]}, 0);
        bw /= 2; bh /= 2;
    }
    fresh_ = true;
}

int Renderer::upload(const Mesh& m) { mesh_.push_back({}); replace(int(mesh_.size()) - 1, m); return int(mesh_.size()) - 1; }

void Renderer::replace(int id, const Mesh& m) {
    GpuMesh& g = mesh_[size_t(id)];
    if (!g.vao) { glGenVertexArrays(1, &g.vao); glGenBuffers(1, &g.vbo); glGenBuffers(1, &g.ebo); }
    glBindVertexArray(g.vao);
    glBindBuffer(GL_ARRAY_BUFFER, g.vbo);
    glBufferData(GL_ARRAY_BUFFER, GLsizeiptr(m.v.size() * sizeof(Vertex)), m.v.data(), GL_STATIC_DRAW);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, g.ebo);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, GLsizeiptr(m.i.size() * 4), m.i.data(), GL_STATIC_DRAW);
    auto at = [](GLuint k, GLint n, GLenum t, GLboolean norm, size_t off) { glEnableVertexAttribArray(k); glVertexAttribPointer(k, n, t, norm, sizeof(Vertex), reinterpret_cast<void*>(off)); };
    at(0, 3, GL_FLOAT, GL_FALSE, offsetof(Vertex, p)); at(1, 3, GL_FLOAT, GL_FALSE, offsetof(Vertex, n)); at(2, 2, GL_FLOAT, GL_FALSE, offsetof(Vertex, u));
    at(3, 1, GL_FLOAT, GL_FALSE, offsetof(Vertex, field)); at(4, 4, GL_UNSIGNED_BYTE, GL_TRUE, offsetof(Vertex, mat));
    g.count = GLsizei(m.i.size());
    g.box = m.bounds();
}

void Renderer::clearMeshes() {
    for (auto& g : mesh_) { glDeleteVertexArrays(1, &g.vao); glDeleteBuffers(1, &g.vbo); glDeleteBuffers(1, &g.ebo); }
    mesh_.clear();
}

void Renderer::setField(const float* d) { glBindTexture(GL_TEXTURE_2D, fieldTex_); glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, kFieldW, kFieldRows, GL_RGBA, GL_FLOAT, d); }
void Renderer::setRadiator(int l, const float* t, int w, int h) { glBindTexture(GL_TEXTURE_2D_ARRAY, radTex_); glTexSubImage3D(GL_TEXTURE_2D_ARRAY, 0, 0, 0, l, w, h, 1, GL_RED, GL_FLOAT, t); }

void Renderer::drawAll(Program& p, const Frame& f, uint32_t need, uint32_t skip) {
    const GLint lb = p.u("uBase"), lc = p.u("uUseClip");
    for (const Draw& d : f.draws) {
        if ((d.flags & need) != need || (d.flags & skip) || d.count <= 0) continue;
        const GpuMesh& g = mesh_[size_t(d.mesh)];
        if (!g.count) continue;
        glUniform1i(lb, d.base);
        glUniform1i(lc, f.section && (d.flags & kClip));
        glBindVertexArray(g.vao);
        glDrawElementsInstanced(GL_TRIANGLES, g.count, GL_UNSIGNED_INT, nullptr, d.count);
        tris_ += size_t(g.count / 3) * size_t(d.count);
    }
}

void Renderer::capPass(const Frame& f) {
    // For every solid that the plane cuts, count surface crossings behind the plane in the stencil buffer and
    // paint the plane where the count shows the ray started inside material.
    const Vec3 n = f.clipN, u = perp(n), v = cross(n, u);
    glEnable(GL_STENCIL_TEST);
    glEnable(GL_CLIP_DISTANCE0);
    for (const Draw& d : f.draws) {
        if (!(d.flags & kClip) || d.cap < 0 || (d.flags & kNoScene) || (f.xray && (d.flags & kCasing))) continue;
        const Vec3 c = d.world.center(), e = d.world.size() * 0.5f;
        const float s = dot(n, c) - f.clipD, r = std::fabs(n.x) * e.x + std::fabs(n.y) * e.y + std::fabs(n.z) * e.z;
        if (std::fabs(s) >= r) continue;
        const GpuMesh& g = mesh_[size_t(d.mesh)];
        glUseProgram(depth_.id);
        glUniform1i(depth_.u("uBase"), d.base); glUniform1i(depth_.u("uUseClip"), 1);
        glColorMask(0, 0, 0, 0); glDepthMask(0); glDisable(GL_DEPTH_TEST); glDisable(GL_CULL_FACE);
        glStencilFunc(GL_ALWAYS, 0, 0xff);
        glStencilOpSeparate(GL_FRONT, GL_KEEP, GL_KEEP, GL_DECR_WRAP);
        glStencilOpSeparate(GL_BACK, GL_KEEP, GL_KEEP, GL_INCR_WRAP);
        glBindVertexArray(g.vao);
        glDrawElementsInstanced(GL_TRIANGLES, g.count, GL_UNSIGNED_INT, nullptr, d.count);
        tris_ += size_t(g.count / 3) * size_t(d.count);
        glColorMask(1, 1, 1, 1); glDepthMask(1); glEnable(GL_DEPTH_TEST);
        glStencilFunc(GL_NOTEQUAL, 0, 0xff);
        glStencilOp(GL_ZERO, GL_ZERO, GL_ZERO);
        const CapStyle& k = caps_[size_t(d.cap)];
        const float R = length(e) * 1.05f;
        const Vec3 o = c - n * s, U = u * R, V = v * R;
        glUseProgram(cap_.id);
        glUniform3f(cap_.u("uCapO"), o.x, o.y, o.z); glUniform3f(cap_.u("uCapU"), U.x, U.y, U.z); glUniform3f(cap_.u("uCapV"), V.x, V.y, V.z);
        glUniform4f(cap_.u("uCapColor"), k.color.x, k.color.y, k.color.z, k.hatch);
        glUniform4f(cap_.u("uCapMat"), k.metal, k.rough, k.strength, k.thermal);
        glUniform4fv(cap_.u("uBore"), 10, &f.bore[0][0]); glUniform4fv(cap_.u("uBoreDir"), 2, &f.boreDir[0][0]);
        glDisable(GL_CLIP_DISTANCE0);
        glBindVertexArray(empty_);
        glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
        glEnable(GL_CLIP_DISTANCE0);
    }
    glDisable(GL_STENCIL_TEST);
    glDisable(GL_CLIP_DISTANCE0);
    glEnable(GL_CULL_FACE);
}

void Renderer::render(const Frame& f, GLuint target) {
    tris_ = 0;
    ++frame_;
    const bool drop = fresh_ || f.cut;
    // --- Frame constants ---
    struct { Mat4 vp, pvp, ivp, v, p, sh; float cam[4], sun[4], clip[4], res[4], jit[4], mode[4], fire[10][4], fcol[4], range[4]; } u;
    const float aspect = float(w_) / float(h_), dist = length(f.eye - f.at);
    u.v = lookAt(f.eye, f.at, {0, 1, 0});
    u.p = perspective(f.fov, aspect, clampf(dist * 0.02f, 0.01f, 0.05f), 60.0f);
    auto halton = [](int i, int b) { float q = 0, s = 1; while (i > 0) { s /= float(b); q += s * float(i % b); i /= b; } return q; };
    const float jx = (halton(frame_ % 16 + 1, 2) - 0.5f) * 2 / float(w_), jy = (halton(frame_ % 16 + 1, 3) - 0.5f) * 2 / float(h_);
    u.p.m[8] -= f.shift[0]; u.p.m[9] -= f.shift[1];
    const Mat4 clean = u.p * u.v;
    u.p.m[8] -= jx; u.p.m[9] -= jy;          // sub-pixel shift for temporal anti-aliasing
    u.vp = u.p * u.v;
    u.pvp = drop ? clean : prevVP_;
    u.ivp = inverse(u.vp);
    const Vec3 sun = normalize({0.45f, 1.0f, 0.55f});
    const float R = clampf(dist * 0.80f, 0.42f, 3.4f);
    Vec3 focus = f.at;
    {   // snap the shadow map to whole texels so shadows do not crawl
        const Vec3 sx = perp(sun), sy = cross(sx, sun); const float t = 2 * R / float(kShadow);
        const float a = dot(focus, sx), b = dot(focus, sy);
        focus += sx * (std::floor(a / t) * t - a) + sy * (std::floor(b / t) * t - b);
    }
    u.sh = ortho(2 * R, 2 * R, 0.1f, 14.0f) * lookAt(focus + sun * 7.0f, focus, perp(sun));
    auto set = [](float* d, float a, float b, float c, float e) { d[0] = a; d[1] = b; d[2] = c; d[3] = e; };
    set(u.cam, f.eye.x, f.eye.y, f.eye.z, f.time); set(u.sun, sun.x, sun.y, sun.z, 2.0f); set(u.clip, f.clipN.x, f.clipN.y, f.clipN.z, f.clipD);
    set(u.res, float(w_), float(h_), 1.0f / float(w_), 1.0f / float(h_)); set(u.jit, jx, jy, float(frame_ % 1024), f.exposure);
    set(u.mode, float(f.mode), f.section ? 1.0f : 0.0f, 1.0f / float(kShadow), f.ambient);
    std::memcpy(u.fire, f.fire, sizeof u.fire); set(u.fcol, f.fireColor[0], f.fireColor[1], f.fireColor[2], 0); set(u.range, f.range[0], f.range[1], 0, 0);
    glBindBuffer(GL_UNIFORM_BUFFER, ubo_);
    glBufferSubData(GL_UNIFORM_BUFFER, 0, sizeof u, &u);
    glBindBufferBase(GL_UNIFORM_BUFFER, 0, ubo_);
    glBindBuffer(GL_TEXTURE_BUFFER, instBuf_);
    glBufferData(GL_TEXTURE_BUFFER, GLsizeiptr(f.inst.size() * sizeof(Instance)), f.inst.data(), GL_STREAM_DRAW);
    bind(0, GL_TEXTURE_BUFFER, instTex_); bind(1, GL_TEXTURE_2D, fieldTex_); bind(2, GL_TEXTURE_3D, noiseTex_); bind(3, GL_TEXTURE_2D_ARRAY, radTex_);
    bind(4, GL_TEXTURE_CUBE_MAP, envTex_); bind(5, GL_TEXTURE_CUBE_MAP, irrTex_); bind(6, GL_TEXTURE_2D, shadowTex_);

    glDisable(GL_BLEND); glDisable(GL_SCISSOR_TEST); glEnable(GL_DEPTH_TEST); glDepthMask(1); glDepthFunc(GL_LEQUAL); glEnable(GL_CULL_FACE); glCullFace(GL_BACK); glColorMask(1, 1, 1, 1);
    if (f.section) glEnable(GL_CLIP_DISTANCE0);

    // --- Shadow map: reused for a few frames while the view of the machine stays the same ---
    uint32_t hiddenBits = 0;
    for (const Draw& d : f.draws) hiddenBits = hiddenBits * 31 + (d.flags & kNoScene);
    const std::array<float, 14> key = {focus.x, focus.y, focus.z, R, f.section ? 1.0f : 0.0f, f.clipN.x, f.clipN.y, f.clipN.z, f.clipD, f.xray ? 1.0f : 0.0f, float(hiddenBits % 65521u), f.draws.empty() ? 0 : f.draws.front().world.hi.y, float(f.draws.size()), 0};
    if (key != shadowKey_ || drop || frame_ % (f.section || f.xray ? 2 : 4) == 0) {
        shadowKey_ = key;
        glBindFramebuffer(GL_FRAMEBUFFER, shadowFbo_); glViewport(0, 0, kShadow, kShadow); glClear(GL_DEPTH_BUFFER_BIT);
        glUseProgram(depth_.id);
        glUniformMatrix4fv(depth_.u("uPassVP"), 1, GL_FALSE, u.sh.m);
        glEnable(GL_POLYGON_OFFSET_FILL); glPolygonOffset(1.5f, 3.0f);
        drawAll(depth_, f, 0, kNoShadow | kNoScene | (f.xray ? kCasing : 0u));
        glDisable(GL_POLYGON_OFFSET_FILL);
    }
    if (probe) probe("shadow");
    // --- Geometry buffer ---
    glBindFramebuffer(GL_FRAMEBUFFER, gFbo_); glViewport(0, 0, w_, h_);
    glClearColor(0, 0, 0, 0); glClearStencil(0); glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);
    glUseProgram(depth_.id); glUniformMatrix4fv(depth_.u("uPassVP"), 1, GL_FALSE, u.vp.m);
    glUseProgram(gbuf_.id); glUniformMatrix4fv(gbuf_.u("uPassVP"), 1, GL_FALSE, u.vp.m);
    drawAll(gbuf_, f, 0, kNoScene | (f.xray ? kCasing : 0u));
    glDisable(GL_CLIP_DISTANCE0);
    if (f.section) capPass(f);

    if (probe) probe("geometry");
    // --- Ambient occlusion at half resolution ---
    glDisable(GL_DEPTH_TEST); glDisable(GL_CULL_FACE); glDepthMask(0);
    bind(7, GL_TEXTURE_2D, zTex_); bind(9, GL_TEXTURE_2D, g_[1]);
    glViewport(0, 0, w_ / 2, h_ / 2);
    glBindFramebuffer(GL_FRAMEBUFFER, aoFbo_[0]); glUseProgram(ssao_.id); quad();
    bind(11, GL_TEXTURE_2D, ao_[0]);
    glBindFramebuffer(GL_FRAMEBUFFER, aoFbo_[1]); glUseProgram(blur_.id); quad();

    if (probe) probe("occlusion");
    // --- Reflections in the floor, traced and blurred at half resolution ---
    const int cur = frame_ & 1;
    bind(10, GL_TEXTURE_2D, g_[2]); bind(12, GL_TEXTURE_2D, hist_[1 - cur]);
    glBindFramebuffer(GL_FRAMEBUFFER, mirFbo_[0]); glUseProgram(refl_.id); quad();
    glUseProgram(reflBlur_.id);
    for (int k = 0; k < 2; ++k) {
        bind(13, GL_TEXTURE_2D, mir_[k]); glBindFramebuffer(GL_FRAMEBUFFER, mirFbo_[1 - k]);
        glUniform2f(reflBlur_.u("uAxis"), k ? 0.0f : 1.0f, k ? 1.0f : 0.0f); quad();
    }

    if (probe) probe("reflections");
    // --- Lighting ---
    bind(8, GL_TEXTURE_2D, g_[0]); bind(9, GL_TEXTURE_2D, g_[1]); bind(10, GL_TEXTURE_2D, g_[2]); bind(11, GL_TEXTURE_2D, ao_[1]); bind(13, GL_TEXTURE_2D, mir_[0]);
    glBindFramebuffer(GL_FRAMEBUFFER, hdrFbo_); glViewport(0, 0, w_, h_);
    glUseProgram(light_.id); quad();

    if (probe) probe("lighting");
    // --- Transparent layers ---
    glEnable(GL_BLEND); glBlendFunc(GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
    if (!f.flames.empty()) {
        glUseProgram(flame_.id); glBindVertexArray(cubeVao_); glEnable(GL_CULL_FACE); glCullFace(GL_FRONT);
        for (const Flame& q : f.flames) {
            const Mat4 m(q.m), im(inverseRigid(q.m));
            glUniformMatrix4fv(flame_.u("uModel"), 1, GL_FALSE, m.m); glUniformMatrix4fv(flame_.u("uModelInv"), 1, GL_FALSE, im.m);
            glUniform4f(flame_.u("uCylDim"), q.bore, q.height, q.radius, q.T); glUniform4f(flame_.u("uGas"), q.heat, q.burned, q.seed, f.section ? 1.0f : 0.0f);
            glDrawArrays(GL_TRIANGLES, 0, 28 * 12);
        }
        glCullFace(GL_BACK); glDisable(GL_CULL_FACE);
    }
    if (f.xray) {
        glBindFramebuffer(GL_READ_FRAMEBUFFER, gFbo_); glBindFramebuffer(GL_DRAW_FRAMEBUFFER, glassFbo_);
        glBlitFramebuffer(0, 0, w_, h_, 0, 0, w_, h_, GL_DEPTH_BUFFER_BIT, GL_NEAREST);
        glBindFramebuffer(GL_FRAMEBUFFER, glassFbo_);
        glEnable(GL_DEPTH_TEST); glDepthMask(1); glEnable(GL_CULL_FACE);
        if (f.section) glEnable(GL_CLIP_DISTANCE0);
        glColorMask(0, 0, 0, 0); glUseProgram(depth_.id); drawAll(depth_, f, kCasing, kNoScene);
        glColorMask(1, 1, 1, 1); glDepthMask(0); glUseProgram(glass_.id);
        glUniformMatrix4fv(glass_.u("uPassVP"), 1, GL_FALSE, u.vp.m); glUniform1f(glass_.u("uGlass"), f.glass);
        drawAll(glass_, f, kCasing, kNoScene);
        glDisable(GL_CLIP_DISTANCE0); glDisable(GL_DEPTH_TEST); glDisable(GL_CULL_FACE);
        glBindFramebuffer(GL_FRAMEBUFFER, hdrFbo_);
    }
    if (!f.particles.empty()) {
        glUseProgram(part_.id); glBindVertexArray(partVao_); glBindBuffer(GL_ARRAY_BUFFER, partBuf_);
        glBufferData(GL_ARRAY_BUFFER, GLsizeiptr(f.particles.size() * sizeof(Particle)), f.particles.data(), GL_STREAM_DRAW);
        glDrawArraysInstanced(GL_TRIANGLE_STRIP, 0, 4, GLsizei(f.particles.size()));
    }
    glDisable(GL_BLEND);

    if (probe) probe("transparent");
    // --- Temporal resolve, bloom, output ---
    bind(8, GL_TEXTURE_2D, hdr_); bind(9, GL_TEXTURE_2D, hist_[1 - cur]); bind(10, GL_TEXTURE_2D, g_[3]);
    glBindFramebuffer(GL_FRAMEBUFFER, histFbo_[cur]); glUseProgram(taa_.id); glUniform1f(taa_.u("uBlend"), drop ? 1.0f : 0.09f); quad();
    if (probe) probe("temporal");
    glUseProgram(down_.id);
    for (int k = 0; k < kBloom; ++k) {
        bind(13, GL_TEXTURE_2D, k ? bloom_[k - 1] : hist_[cur]);
        glBindFramebuffer(GL_FRAMEBUFFER, bloomFbo_[k]); glViewport(0, 0, bw_[k], bh_[k]); glUniform1f(down_.u("uFirst"), k ? 0.0f : 1.0f); quad();
    }
    glUseProgram(up_.id); glEnable(GL_BLEND); glBlendFunc(GL_ONE, GL_ONE);
    for (int k = kBloom - 2; k >= 0; --k) { bind(13, GL_TEXTURE_2D, bloom_[k + 1]); glBindFramebuffer(GL_FRAMEBUFFER, bloomFbo_[k]); glViewport(0, 0, bw_[k], bh_[k]); quad(); }
    glDisable(GL_BLEND);
    if (probe) probe("bloom");
    glBindFramebuffer(GL_FRAMEBUFFER, target); glViewport(0, 0, outW_, outH_);
    bind(13, GL_TEXTURE_2D, hist_[cur]); bind(14, GL_TEXTURE_2D, bloom_[0]);
    glUseProgram(final_.id);
    glUniform2f(final_.u("uOut"), float(outW_), float(outH_)); glUniform1f(final_.u("uHazeAmt"), f.haze);
    float hz[9];
    for (int k = 0; k < 3; ++k) {
        const Vec3 p = f.tip[k]; float c[4];
        for (int i = 0; i < 4; ++i) c[i] = clean.m[i] * p.x + clean.m[4 + i] * p.y + clean.m[8 + i] * p.z + clean.m[12 + i];
        hz[k * 3] = c[0] / c[3] * 0.5f + 0.5f; hz[k * 3 + 1] = c[1] / c[3] * 0.5f + 0.5f; hz[k * 3 + 2] = k < f.tips && c[3] > 0.05f ? 0.13f / (c[3] * std::tan(f.fov * 0.5f)) : 0.0f;
    }
    glUniform3fv(final_.u("uHaze"), 3, hz);
    quad();
    if (probe) probe("output");
    prevVP_ = clean;
    fresh_ = false;
    glDepthMask(1);
    glBindVertexArray(0);
    glActiveTexture(GL_TEXTURE0);
}

}  // namespace gfx
