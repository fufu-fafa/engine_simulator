// Shapes that the plumbing of both cars is made of: radiator cores, fans, hoses, fittings, belts and pulleys.
#include "fittings.h"

namespace geo {

std::function<float(const Vertex&)> channel(int k) { return [k](const Vertex&) { return float(k); }; }

// Flat-tube core: both faces carry 0..1 texture coordinates for the temperature map and the fin pattern.
Mesh coreMesh(float w, float h, float t) {
    Mesh m;
    auto face = [&](Vec3 o, Vec3 u, Vec3 v, Vec3 n, bool uv) {
        const uint32_t b = uint32_t(m.v.size());
        for (int k = 0; k < 4; ++k) {
            const float a = k == 1 || k == 2 ? 1.0f : 0.0f, c = k >= 2 ? 1.0f : 0.0f;
            Vertex q; q.p = o + u * a + v * c; q.n = n; q.u = uv ? a : 0.5f; q.v = uv ? c : c; q.mat = uint8_t(uv ? kRadCore : kMachined);
            m.v.push_back(q);
        }
        if (dot(cross(u, v), n) > 0) m.i.insert(m.i.end(), {b, b + 1, b + 2, b, b + 2, b + 3}); else m.i.insert(m.i.end(), {b, b + 2, b + 1, b, b + 3, b + 2});
    };
    const Vec3 X{w, 0, 0}, Y{0, h, 0}, Z{0, 0, t}, o = (X + Y + Z) * -0.5f;
    face(o, X, Y, {0, 0, -1}, true); face(o + Z, X, Y, {0, 0, 1}, true);
    face(o, X, Z, {0, -1, 0}, false); face(o + Y, X, Z, {0, 1, 0}, false);
    face(o, Y, Z, {-1, 0, 0}, false); face(o + X, Y, Z, {1, 0, 0}, false);
    return m;
}

Mesh fanMesh(float R) {   // axis +Y, blades push towards +Y
    Mesh m = lathe({{0, -0.010f}, {0.040f, -0.010f}, {0.046f, -0.005f}, {0.046f, 0.012f}, {0.040f, 0.018f}, {0, 0.021f}}, 40).paint(kPlastic);
    const int blades = 9, nr = 9;
    for (int b = 0; b < blades; ++b) {
        const uint32_t base = uint32_t(m.v.size());
        for (int k = 0; k <= nr; ++k) {
            const float t = float(k) / float(nr), r = mixf(0.042f, R - 0.002f, t), ch = mixf(0.036f, 0.062f, std::sqrt(t)) * 0.5f, tw = mixf(0.95f, 0.42f, t), sweepA = 0.42f * t * t + 2 * kPiF * float(b) / blades;
            const Vec3 rd{std::cos(sweepA), 0, std::sin(sweepA)}, tg{-std::sin(sweepA), 0, std::cos(sweepA)}, c = rd * r, along = tg * std::cos(tw) + Vec3{0, std::sin(tw), 0}, nn = cross(along, rd);
            const float th = mixf(0.0022f, 0.0011f, t);
            for (int q = 0; q < 4; ++q) { Vertex v; v.p = c + along * (q == 0 || q == 3 ? -ch : ch) + nn * (q < 2 ? th : -th); v.n = q < 2 ? nn : -nn; v.mat = kPlastic; m.v.push_back(v); }
        }
        for (uint32_t k = 0; k < uint32_t(nr); ++k) for (uint32_t q = 0; q < 4; ++q) {
            const uint32_t a = base + k * 4 + q, c = base + k * 4 + (q + 1) % 4, d = a + 4, e = c + 4;
            m.i.insert(m.i.end(), {a, d, c, c, d, e});
        }
        const uint32_t s = base, e = base + uint32_t(nr) * 4;
        m.i.insert(m.i.end(), {s, s + 1, s + 2, s, s + 2, s + 3, e, e + 2, e + 1, e, e + 3, e + 2});
    }
    m.append(tube(R + 0.0015f, R - 0.0015f, 0.020f, 64, 0.0005f).paint(kPlastic), translate(0, -0.006f, 0));
    return m;
}

// Rubber hose with a clamp near each end
void hose(Mesh& out, Mesh& clamps, const Path& p, float r, const std::function<float(const Vertex&)>& bind) {
    Mesh h = sweep(p, [r](float) { return r; }, 0.0036f, 28).paint(kRubber);
    h.bind(kFieldLump, bind);
    out.append(h);
    clamps.append(hoseClamp(r), p.frame(0.014f)); clamps.append(hoseClamp(r), p.frame(p.len - 0.014f));
}

// Swaged end fitting for a braided line, axis +Y
Mesh fitting(float r) {
    Mesh m = lathe({{r * 0.7f, 0}, {r * 1.18f, 0}, {r * 1.22f, 0.004f}, {r * 1.22f, 0.022f}, {r * 1.08f, 0.026f}, {r * 0.7f, 0.026f}}, 24).paint(kRedPaint);
    std::vector<Vec2> hx, in;
    for (int k = 0; k < 6; ++k) { const float g = kPiF / 3 * float(k); hx.push_back({r * 1.55f * std::cos(g), r * 1.55f * std::sin(g)}); }
    for (int k = 0; k < 20; ++k) { const float g = 2 * kPiF * float(k) / 20; in.push_back({r * 0.7f * std::cos(g), r * 0.7f * std::sin(g)}); }
    m.append(extrude(hx, 0.012f, 0.0008f, {in}).paint(kPlastic).transformed(rotX(-kPiF / 2)), translate(0, -0.012f, 0));
    return m;
}

void braided(Mesh& out, const std::vector<Vec3>& pts, float r, int chan) {
    const Path p = spline(pts, 0.006f);
    Mesh h = sweep(p, [r](float) { return r; }, 0, 20, 0.018f, p.len - 0.018f).paint(kBraid);
    h.append(fitting(r), p.frame(0.012f));
    const Xform e = p.frame(p.len - 0.012f);
    h.append(fitting(r), Xform{e.X, -e.Y, -e.Z, e.T});
    h.bind(kFieldLump, channel(chan));
    out.append(h);
}

// Closed tangent run around circles given in (z, y), counter-clockwise order
Path beltRun(const std::vector<std::pair<Vec2, float>>& w, float x) {
    std::vector<Vec3> pts;
    const size_t n = w.size();
    auto ang = [&](size_t a, size_t b) { const Vec2 e = w[b].first - w[a].first; const float l = length(e); return std::atan2(e.y, e.x) - std::acos(clampf((w[a].second - w[b].second) / l, -1, 1)); };
    for (size_t k = 0; k < n; ++k) {
        const float g0 = ang((k + n - 1) % n, k); float g1 = ang(k, (k + 1) % n);
        while (g1 < g0) g1 += 2 * kPiF;
        const int m = std::max(6, int((g1 - g0) * w[k].second / 0.003f));
        for (int j = 0; j <= m; ++j) { const float g = mixf(g0, g1, float(j) / float(m)); pts.push_back({x, w[k].first.y + w[k].second * std::sin(g), w[k].first.x + w[k].second * std::cos(g)}); }
    }
    pts.push_back(pts.front());
    return makePath(pts, 0.004f);
}

Mesh beltMesh(const Path& run, float hw) {
    Mesh b;
    const float t = 0.0034f;
    const size_t n = run.p.size();
    for (size_t k = 0; k < n; ++k) {
        const Xform f = run.frame(run.len * float(k) / float(n - 1));
        Vec3 o = cross(Vec3{1, 0, 0}, f.Y);                             // outward normal of a counter-clockwise loop
        const float u = run.len * float(k) / float(n - 1);
        for (int q = 0; q < 8; ++q) {
            static const float px[8] = {-1, 1, 1, 1, 1, -1, -1, -1}, py[8] = {1, 1, 1, 0, 0, 0, 0, 1};
            const Vec3 nn[4] = {o, {1, 0, 0}, -o, {-1, 0, 0}};
            Vertex v; v.p = f.T + Vec3{px[q] * hw, 0, 0} + o * (py[q] * t); v.n = nn[q / 2]; v.u = u; v.v = px[q] * 0.5f; v.mat = kBelt; b.v.push_back(v);
        }
    }
    for (uint32_t k = 0; k + 1 < uint32_t(n); ++k) for (uint32_t q = 0; q < 4; ++q) { const uint32_t i0 = k * 8 + q * 2, i1 = i0 + 1, j0 = i0 + 8, j1 = i1 + 8; b.i.insert(b.i.end(), {i0, i1, j0, i1, j1, j0}); }
    return b;
}

Mesh pulley(float r, float w, bool ribs) {   // axis +Y, centred
    std::vector<Vec2> p = {{0, -w * 0.30f}, {r * 0.62f, -w * 0.30f}, {r * 0.70f, -w * 0.5f}, {r, -w * 0.5f}};
    if (ribs) for (int k = 0; k <= 12; ++k) p.push_back({r - (k & 1 ? 0.0020f : 0.0f), mixf(-w * 0.42f, w * 0.42f, float(k) / 12)});
    for (const Vec2& q : {Vec2{r, w * 0.5f}, Vec2{r * 0.70f, w * 0.5f}, Vec2{r * 0.62f, w * 0.20f}, Vec2{0, w * 0.20f}}) p.push_back(q);
    return lathe(p, 48);
}

void Stand::beam(Vec3 p, Vec3 q, float w) {
    const Vec3 t = normalize(q - p), n = perp(t);
    m.append(box({w, 0.5f * length(q - p), w}, 0.003f).paint(kRubber), Xform{n, t, cross(n, t), (p + q) * 0.5f});
}

void Stand::post(float x, float z, float top) {
    beam({x, floorY + 0.008f, z}, {x, top, z}, 0.0105f);
    m.append(cylinder(0.050f, 0.007f, 40, 0.0015f).paint(kRubber), translate(x, floorY, z));
    for (int k = 0; k < 4; ++k) m.append(capScrew(0.007f).paint(kDarkSteel), translate(x + (k & 1 ? 0.027f : -0.027f), floorY + 0.006f, z + (k & 2 ? 0.027f : -0.027f)));
}

float canRadius(double volume, double len, float r) { return std::sqrt(float(volume / (len * v10::kPi)) + r * r); }

Mesh canShell(float r, float R, float len, Mat mat) {
    const float t = 0.0014f;
    return lathe({{r + 0.0004f, 0}, {r + 0.006f, 0.0010f}, {R - 0.014f, 0.0170f}, {R - 0.003f, 0.0260f}, {R, 0.0330f}, {R + 0.0016f, 0.0350f}, {R + 0.0016f, 0.0410f}, {R, 0.0430f},
                  {R, len - 0.0430f}, {R + 0.0016f, len - 0.0410f}, {R + 0.0016f, len - 0.0350f}, {R, len - 0.0330f}, {R - 0.003f, len - 0.0260f}, {R - 0.014f, len - 0.0170f}, {r + 0.006f, len - 0.0010f}, {r + 0.0004f, len},
                  {r + 0.0004f, len - t}, {r + 0.0055f, len - 0.0026f}, {R - 0.0148f, len - 0.0186f}, {R - 0.0042f, len - 0.0272f}, {R - t, len - 0.0340f}, {R - t, 0.0340f}, {R - 0.0042f, 0.0272f}, {R - 0.0148f, 0.0186f}, {r + 0.0055f, 0.0026f}, {r + 0.0004f, t}}, 64).paint(mat);
}

Mesh canStrap(float R) {
    Mesh m = tube(R + 0.0030f, R + 0.0008f, 0.0180f, 64, 0.0005f).paint(kPlastic).transformed(translate(0, -0.0090f, 0));
    m.append(box({0.0040f, 0.0080f, 0.0180f}, 0.0015f).paint(kMachined), translate(0, 0, R + 0.0185f));
    return m;
}

}  // namespace geo
