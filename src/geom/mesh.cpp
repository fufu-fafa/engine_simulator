#include "mesh.h"
#include <map>
#include "../../third_party/meshoptimizer/meshoptimizer.h"

namespace geo {

void Mesh::append(const Mesh& m) {
    const uint32_t b = uint32_t(v.size());
    v.insert(v.end(), m.v.begin(), m.v.end());
    i.reserve(i.size() + m.i.size());
    for (uint32_t k : m.i) i.push_back(k + b);
}

void Mesh::append(const Mesh& m, const Xform& x) {
    const uint32_t b = uint32_t(v.size());
    const bool mirror = x.det() < 0;
    v.reserve(v.size() + m.v.size());
    for (Vertex q : m.v) {
        q.p = x.point(q.p);
        // Rigid transforms, mirrors and uniform scales: the direction transform is correct after normalising.
        q.n = normalize(x.dir(q.n));
        v.push_back(q);
    }
    i.reserve(i.size() + m.i.size());
    for (size_t k = 0; k + 2 < m.i.size(); k += 3) {
        i.push_back(m.i[k] + b);
        i.push_back(m.i[k + (mirror ? 2 : 1)] + b);
        i.push_back(m.i[k + (mirror ? 1 : 2)] + b);
    }
}

Mesh lathe(const std::vector<Vec2>& prof, int segs, float crease) {
    Mesh m;
    const int n = int(prof.size());
    const float cc = std::cos(crease * kPiF / 180);
    // Edge normals of the profile; counter-clockwise in (r, y) means outside is to the right of travel.
    std::vector<Vec2> en(static_cast<size_t>(n));
    for (int k = 0; k < n; ++k) {
        const Vec2 d = prof[size_t((k + 1) % n)] - prof[size_t(k)];
        const float l = length(d);
        en[size_t(k)] = l > 1e-9f ? Vec2{d.y / l, -d.x / l} : Vec2{0, 0};
    }
    float s = 0;
    for (int k = 0; k < n; ++k) {
        const Vec2 a = prof[size_t(k)], b = prof[size_t((k + 1) % n)];
        const float l = length(b - a);
        if (l < 1e-8f || (a.x < 1e-7f && b.x < 1e-7f)) continue;
        const Vec2 e = en[size_t(k)], ep = en[size_t((k + n - 1) % n)], ex = en[size_t((k + 1) % n)];
        auto soft = [&](Vec2 o) { Vec2 r = dot(e, o) > cc ? e + o : e; const float q = length(r); return q > 0 ? r * (1 / q) : e; };
        const Vec2 na = soft(ep), nb = soft(ex);
        const uint32_t base = uint32_t(m.v.size());
        for (int j = 0; j <= segs; ++j) {
            const float t = 2 * kPiF * float(j % segs) / float(segs), c = std::cos(t), q = std::sin(t);
            Vertex A, B;
            A.p = {a.x * c, a.y, a.x * q}; A.n = normalize({na.x * c, na.y, na.x * q}); A.u = s; A.v = float(j) / float(segs);
            B.p = {b.x * c, b.y, b.x * q}; B.n = normalize({nb.x * c, nb.y, nb.x * q}); B.u = s + l; B.v = A.v;
            m.v.push_back(A); m.v.push_back(B);
        }
        for (int j = 0; j < segs; ++j) {
            const uint32_t p = base + uint32_t(j) * 2;
            if (a.x > 1e-7f) m.i.insert(m.i.end(), {p, p + 1, p + 2});
            if (b.x > 1e-7f) m.i.insert(m.i.end(), {p + 2, p + 1, p + 3});
        }
        s += l;
    }
    return m;
}

Mesh cylinder(float r, float h, int segs, float b) {
    b = std::min({b, r * 0.4f, h * 0.4f});
    return lathe({{0, 0}, {r - b, 0}, {r, b}, {r, h - b}, {r - b, h}, {0, h}}, segs);
}
Mesh tube(float ro, float ri, float h, int segs, float b) {
    b = std::min({b, (ro - ri) * 0.4f, h * 0.4f});
    return lathe({{ri + b, 0}, {ro - b, 0}, {ro, b}, {ro, h - b}, {ro - b, h}, {ri + b, h}, {ri, h - b}, {ri, b}}, segs);
}
Mesh ring(float R, float r, int segs, int sides) {
    std::vector<Vec2> p;
    for (int k = 0; k < sides; ++k) { const float a = 2 * kPiF * float(k) / float(sides); p.push_back({R + r * std::cos(a), r * std::sin(a)}); }
    return lathe(p, segs, 90);
}
Mesh sphere(float r, int segs) {
    std::vector<Vec2> p;
    const int n = segs / 2;
    for (int k = 0; k <= n; ++k) { const float a = -kPiF / 2 + kPiF * float(k) / float(n); p.push_back({r * std::cos(a), r * std::sin(a)}); }
    return lathe(p, segs, 90);
}

Mesh box(Vec3 h, float b) {
    b = std::min({b, h.x * 0.5f, h.y * 0.5f, h.z * 0.5f});
    std::vector<Vec2> p = {{-h.x, -h.y}, {h.x, -h.y}, {h.x, h.y}, {-h.x, h.y}};
    Mesh m = extrude(p, 2 * h.z, b);
    for (auto& q : m.v) q.p.z -= h.z;
    return m;
}

// ------------------------------------------------------------------------------------------------
namespace {

bool inTri(Vec2 p, Vec2 a, Vec2 b, Vec2 c) {
    return cross(b - a, p - a) >= 0 && cross(c - b, p - b) >= 0 && cross(a - c, p - c) >= 0;
}

// Ear clipping on a polygon whose holes have been bridged in.
void triangulate(const std::vector<Vec2>& pts, std::vector<uint32_t> idx, std::vector<uint32_t>& out) {
    size_t guard = idx.size() * idx.size() + 16;
    while (idx.size() > 3 && guard--) {
        bool cut = false;
        const size_t n = idx.size();
        for (size_t k = 0; k < n; ++k) {
            const uint32_t a = idx[(k + n - 1) % n], b = idx[k], c = idx[(k + 1) % n];
            const Vec2 A = pts[a], B = pts[b], C = pts[c];
            if (cross(B - A, C - B) <= 1e-14f) continue;
            bool ok = true;
            for (uint32_t q : idx) {
                if (q == a || q == b || q == c) continue;
                const Vec2 Q = pts[q];
                if (length(Q - A) < 1e-9f || length(Q - B) < 1e-9f || length(Q - C) < 1e-9f) continue;
                if (inTri(Q, A, B, C)) { ok = false; break; }
            }
            if (!ok) continue;
            out.insert(out.end(), {a, b, c});
            idx.erase(idx.begin() + long(k));
            cut = true;
            break;
        }
        if (!cut) {   // degenerate leftovers: drop the flattest corner
            size_t best = 0; float bv = 1e30f;
            for (size_t k = 0; k < idx.size(); ++k) {
                const size_t q = idx.size();
                const float c = std::fabs(cross(pts[idx[k]] - pts[idx[(k + q - 1) % q]], pts[idx[(k + 1) % q]] - pts[idx[k]]));
                if (c < bv) { bv = c; best = k; }
            }
            idx.erase(idx.begin() + long(best));
        }
    }
    if (idx.size() == 3) out.insert(out.end(), {idx[0], idx[1], idx[2]});
}

float signedArea(const std::vector<Vec2>& p) {
    float a = 0;
    for (size_t k = 0; k < p.size(); ++k) a += cross(p[k], p[(k + 1) % p.size()]);
    return 0.5f * a;
}

// Moves every edge inward by d (counter-clockwise polygon).
std::vector<Vec2> inset(const std::vector<Vec2>& p, float d) {
    const size_t n = p.size();
    std::vector<Vec2> r(n);
    for (size_t k = 0; k < n; ++k) {
        Vec2 e0 = p[k] - p[(k + n - 1) % n], e1 = p[(k + 1) % n] - p[k];
        const float l0 = std::max(length(e0), 1e-9f), l1 = std::max(length(e1), 1e-9f);
        const Vec2 n0{-e0.y / l0, e0.x / l0}, n1{-e1.y / l1, e1.x / l1};
        Vec2 b = n0 + n1;
        const float q = std::max(0.25f, dot(b, b) * 0.5f);
        r[k] = p[k] + b * (d / q);
    }
    return r;
}

}  // namespace

Mesh extrude(const std::vector<Vec2>& poly0, float h, float bevel, const std::vector<std::vector<Vec2>>& holes, float crease) {
    Mesh m;
    std::vector<std::vector<Vec2>> loops;
    loops.push_back(poly0);
    if (signedArea(loops[0]) < 0) std::reverse(loops[0].begin(), loops[0].end());
    for (auto q : holes) { if (signedArea(q) > 0) std::reverse(q.begin(), q.end()); loops.push_back(q); }
    const float cc = std::cos(crease * kPiF / 180);
    std::vector<std::vector<Vec2>> rim;
    for (const auto& L : loops) rim.push_back(bevel > 0 ? inset(L, bevel) : L);
    // Side walls and bevels
    for (size_t q = 0; q < loops.size(); ++q) {
        const auto &L = loops[q], &R = rim[q];
        const size_t n = L.size();
        std::vector<Vec2> en(n);
        for (size_t k = 0; k < n; ++k) { const Vec2 d = L[(k + 1) % n] - L[k]; const float l = std::max(length(d), 1e-9f); en[k] = {d.y / l, -d.x / l}; }
        float s = 0;
        for (size_t k = 0; k < n; ++k) {
            const size_t k1 = (k + 1) % n;
            const Vec2 e = en[k], ep = en[(k + n - 1) % n], ex = en[k1];
            auto soft = [&](Vec2 o) { if (dot(e, o) <= cc) return e; Vec2 r = e + o; return r * (1 / length(r)); };
            const Vec2 na = soft(ep), nb = soft(ex);
            const float l = length(L[k1] - L[k]);
            auto band = [&](Vec2 a0, Vec2 b0, float z0, Vec2 a1, Vec2 b1, float z1, float nz) {
                const uint32_t b = uint32_t(m.v.size());
                const float f = std::sqrt(1 - nz * nz);
                Vertex v[4];
                v[0].p = {a0.x, a0.y, z0}; v[1].p = {b0.x, b0.y, z0}; v[2].p = {b1.x, b1.y, z1}; v[3].p = {a1.x, a1.y, z1};
                v[0].n = v[3].n = {na.x * f, na.y * f, nz}; v[1].n = v[2].n = {nb.x * f, nb.y * f, nz};
                v[0].u = v[3].u = s; v[1].u = v[2].u = s + l; v[0].v = v[1].v = z0; v[2].v = v[3].v = z1;
                for (auto& w : v) m.v.push_back(w);
                m.i.insert(m.i.end(), {b, b + 1, b + 2, b, b + 2, b + 3});
            };
            if (bevel > 0) {
                band(R[k], R[k1], 0, L[k], L[k1], bevel, -0.7071f);
                band(L[k], L[k1], bevel, L[k], L[k1], h - bevel, 0);
                band(L[k], L[k1], h - bevel, R[k], R[k1], h, 0.7071f);
            } else band(L[k], L[k1], 0, L[k], L[k1], h, 0);
            s += l;
        }
    }
    // Caps: bridge holes into the outline, then clip ears
    std::vector<Vec2> pts;
    std::vector<uint32_t> outline;
    for (Vec2 p : rim[0]) { outline.push_back(uint32_t(pts.size())); pts.push_back(p); }
    std::vector<size_t> order;
    for (size_t q = 1; q < rim.size(); ++q) order.push_back(q);
    auto maxX = [&](size_t q) { float x = -1e9f; for (Vec2 p : rim[q]) x = std::max(x, p.x); return x; };
    std::sort(order.begin(), order.end(), [&](size_t a, size_t b) { return maxX(a) > maxX(b); });
    for (size_t q : order) {
        const auto& H = rim[q];
        size_t hk = 0;
        for (size_t k = 0; k < H.size(); ++k) if (H[k].x > H[hk].x) hk = k;
        // Nearest outline vertex with a clear line of sight
        size_t best = 0; float bd = 1e30f;
        for (size_t k = 0; k < outline.size(); ++k) {
            const Vec2 A = H[hk], B = pts[outline[k]];
            const float d = length(B - A);
            if (d >= bd) continue;
            bool clear = true;
            for (size_t j = 0; j < outline.size() && clear; ++j) {
                const Vec2 C = pts[outline[j]], D = pts[outline[(j + 1) % outline.size()]];
                if (length(C - B) < 1e-9f || length(D - B) < 1e-9f) continue;
                const float d1 = cross(B - A, C - A), d2 = cross(B - A, D - A), d3 = cross(D - C, A - C), d4 = cross(D - C, B - C);
                if (d1 * d2 < 0 && d3 * d4 < 0) clear = false;
            }
            if (clear) { bd = d; best = k; }
        }
        std::vector<uint32_t> ins;
        const uint32_t base = uint32_t(pts.size());
        for (Vec2 p : H) pts.push_back(p);
        for (size_t k = 0; k <= H.size(); ++k) ins.push_back(base + uint32_t((hk + k) % H.size()));
        ins.push_back(outline[best]);
        outline.insert(outline.begin() + long(best) + 1, ins.begin(), ins.end());
    }
    std::vector<uint32_t> tri;
    triangulate(pts, outline, tri);
    for (int side = 0; side < 2; ++side) {
        const uint32_t b = uint32_t(m.v.size());
        for (Vec2 p : pts) { Vertex v; v.p = {p.x, p.y, side ? h : 0}; v.n = {0, 0, side ? 1.0f : -1.0f}; v.u = p.x; v.v = p.y; m.v.push_back(v); }
        for (size_t k = 0; k + 2 < tri.size(); k += 3) {
            if (side) m.i.insert(m.i.end(), {b + tri[k], b + tri[k + 1], b + tri[k + 2]});
            else m.i.insert(m.i.end(), {b + tri[k], b + tri[k + 2], b + tri[k + 1]});
        }
    }
    return m;
}

static Mesh hexPrism(float r, float h) {
    std::vector<Vec2> p;
    for (int k = 0; k < 6; ++k) { const float a = kPiF / 3 * float(k); p.push_back({r * std::cos(a), r * std::sin(a)}); }
    return extrude(p, h, h * 0.10f).transformed(rotX(-kPiF / 2));   // +Z becomes +Y
}

Mesh hexBolt(float d, bool flange) {
    Mesh m;
    const float w = d * 0.90f, f = flange ? d * 0.18f : 0.0f;
    if (flange) m.append(lathe({{0, 0}, {d * 1.08f, 0}, {d * 1.10f, f * 0.5f}, {d * 0.95f, f}, {0, f}}, 20));
    m.append(hexPrism(w, d * 0.72f), translate(0, f, 0));
    m.append(lathe({{0, 0}, {d * 0.42f, 0}, {d * 0.42f, d * 0.03f}, {0, d * 0.03f}}, 14), translate(0, f + d * 0.72f, 0));
    return m;
}
Mesh capScrew(float d) {
    const float r = d * 0.80f, h = d;
    return lathe({{0, 0}, {r, 0}, {r, h * 0.88f}, {r * 0.88f, h}, {d * 0.46f, h}, {d * 0.42f, h * 0.5f}, {0, h * 0.42f}}, 20);
}
Mesh nut(float d) {
    std::vector<Vec2> p, q;
    for (int k = 0; k < 6; ++k) { const float a = kPiF / 3 * float(k); p.push_back({d * 0.92f * std::cos(a), d * 0.92f * std::sin(a)}); }
    for (int k = 0; k < 16; ++k) { const float a = 2 * kPiF * float(k) / 16; q.push_back({d * 0.5f * std::cos(a), d * 0.5f * std::sin(a)}); }
    return extrude(p, d * 0.8f, d * 0.05f, {q}).transformed(rotX(-kPiF / 2));
}

// ------------------------------------------------------------------------------------------------
Vec3 Path::at(float s) const {
    if (p.size() < 2) return p.empty() ? Vec3{} : p[0];
    const float x = clampf(s / len, 0, 1) * float(p.size() - 1);
    const size_t k = std::min(size_t(x), p.size() - 2);
    return lerp(p[k], p[k + 1], x - float(k));
}
Xform Path::frame(float s) const {
    const float x = clampf(s / len, 0, 1) * float(frames.size() - 1);
    const size_t k = std::min(size_t(x), frames.size() - 2);
    const float t = x - float(k);
    const Xform &a = frames[k], &b = frames[k + 1];
    Xform f;
    f.Y = normalize(lerp(a.Y, b.Y, t));
    f.X = normalize(lerp(a.X, b.X, t));
    f.X = normalize(f.X - f.Y * dot(f.X, f.Y));
    f.Z = cross(f.X, f.Y);
    f.T = lerp(a.T, b.T, t);
    return f;
}

Path makePath(const std::vector<Vec3>& in, float step) {
    Path r;
    std::vector<float> s(in.size(), 0.0f);
    for (size_t k = 1; k < in.size(); ++k) s[k] = s[k - 1] + length(in[k] - in[k - 1]);
    r.len = s.back();
    const size_t n = std::max<size_t>(2, size_t(std::ceil(r.len / step))) + 1;
    size_t j = 0;
    for (size_t k = 0; k < n; ++k) {
        const float q = r.len * float(k) / float(n - 1);
        while (j + 2 < in.size() && s[j + 1] < q) ++j;
        r.p.push_back(lerp(in[j], in[j + 1], clampf((q - s[j]) / std::max(1e-9f, s[j + 1] - s[j]), 0, 1)));
    }
    // Rotation-minimising frames by double reflection
    std::vector<Vec3> t(n);
    for (size_t k = 0; k < n; ++k) t[k] = normalize(r.p[std::min(k + 1, n - 1)] - r.p[k ? k - 1 : 0]);
    Vec3 x = perp(t[0]);
    for (size_t k = 0; k < n; ++k) {
        if (k) {
            const Vec3 v1 = r.p[k] - r.p[k - 1];
            const float c1 = std::max(1e-14f, dot(v1, v1));
            const Vec3 xl = x - v1 * (2 / c1 * dot(v1, x)), tl = t[k - 1] - v1 * (2 / c1 * dot(v1, t[k - 1])), v2 = t[k] - tl;
            const float c2 = std::max(1e-14f, dot(v2, v2));
            x = xl - v2 * (2 / c2 * dot(v2, xl));
        }
        x = normalize(x - t[k] * dot(x, t[k]));
        r.frames.push_back({x, t[k], cross(x, t[k]), r.p[k]});
    }
    return r;
}

Path spline(const std::vector<Vec3>& c, float step) {
    std::vector<Vec3> out;
    const int n = int(c.size());
    for (int k = 0; k + 1 < n; ++k) {
        const Vec3 p1 = c[size_t(k)], p2 = c[size_t(k + 1)];
        const Vec3 p0 = k ? c[size_t(k - 1)] : p1 * 2 - p2, p3 = k + 2 < n ? c[size_t(k + 2)] : p2 * 2 - p1;
        const float t0 = 0, t1 = t0 + std::sqrt(std::max(1e-6f, length(p1 - p0))), t2 = t1 + std::sqrt(std::max(1e-6f, length(p2 - p1))), t3 = t2 + std::sqrt(std::max(1e-6f, length(p3 - p2)));
        const int m = std::max(6, int(length(p2 - p1) / 0.004f));
        for (int j = 0; j < m; ++j) {
            const float t = mixf(t1, t2, float(j) / float(m));
            const Vec3 a1 = p0 * ((t1 - t) / (t1 - t0)) + p1 * ((t - t0) / (t1 - t0)), a2 = p1 * ((t2 - t) / (t2 - t1)) + p2 * ((t - t1) / (t2 - t1)), a3 = p2 * ((t3 - t) / (t3 - t2)) + p3 * ((t - t2) / (t3 - t2));
            const Vec3 b1 = a1 * ((t2 - t) / (t2 - t0)) + a2 * ((t - t0) / (t2 - t0)), b2 = a2 * ((t3 - t) / (t3 - t1)) + a3 * ((t - t1) / (t3 - t1));
            out.push_back(b1 * ((t2 - t) / (t2 - t1)) + b2 * ((t - t1) / (t2 - t1)));
        }
    }
    out.push_back(c.back());
    return makePath(out, step);
}

Path bentTube(const std::vector<Vec3>& c, float radius, float step) {
    std::vector<Vec3> out{c.front()};
    for (size_t k = 1; k + 1 < c.size(); ++k) {
        const Vec3 a = c[k - 1] - c[k], b = c[k + 1] - c[k];
        const float la = length(a), lb = length(b);
        const Vec3 da = a / la, db = b / lb;
        const float half = 0.5f * std::acos(clampf(dot(da, db), -1, 1)), cut = std::min({radius / std::max(0.05f, std::tan(half)), la * 0.49f, lb * 0.49f});
        const Vec3 p0 = c[k] + da * cut, p2 = c[k] + db * cut;
        const float r = cut * std::tan(half);
        const Vec3 mid = normalize(da + db), o = c[k] + mid * (r / std::max(1e-4f, std::sin(half)));
        const int n = std::max(4, int((kPiF - 2 * half) * r / 0.004f));
        const Vec3 u = normalize(p0 - o);
        Vec3 w = p2 - o; w = w - u * dot(w, u); w = normalize(w);
        const float ang = kPiF - 2 * half;
        if (ang < 1e-3f) { out.push_back(c[k]); continue; }
        for (int j = 0; j <= n; ++j) { const float t = ang * float(j) / float(n); out.push_back(o + (u * std::cos(t) + w * std::sin(t)) * r); }
    }
    out.push_back(c.back());
    return makePath(out, step);
}

Mesh sweep(const Path& path, const std::function<float(float)>& radius, float t, int sides, float s0, float s1) {
    Mesh m;
    if (s1 < 0) s1 = path.len;
    // Rings go only where the tube bends or changes diameter; straight runs get by with a few.
    const int fine = std::max(2, int(std::ceil((s1 - s0) / (path.len / float(path.p.size() - 1))))) + 1;
    std::vector<float> at{s0};
    const float ds = (s1 - s0) / float(fine - 1);
    for (int k = 0; k + 1 < fine;) {
        int j = k + 1;
        const float sk = s0 + ds * float(k), rk = radius(sk);
        const Vec3 tk = path.frame(sk).Y;
        while (j + 1 < fine && ds * float(j + 1 - k) < 0.09f) {
            const float sj = s0 + ds * float(j + 1), rj = radius(sj);
            if (dot(tk, path.frame(sj).Y) < 0.9968f) break;
            bool straight = true;
            for (int q = k + 1; q <= j && straight; ++q) straight = std::fabs(radius(s0 + ds * float(q)) - mixf(rk, rj, float(q - k) / float(j + 1 - k))) < 0.00012f;
            if (!straight) break;
            ++j;
        }
        at.push_back(s0 + ds * float(j));
        k = j;
    }
    at.back() = s1;              // not a rounding error away from it: the wall has to meet the end face
    const int n = int(at.size());
    auto shell = [&](bool inner) {
        const uint32_t base = uint32_t(m.v.size());
        for (int k = 0; k < n; ++k) {
            const float s = at[size_t(k)];
            const Xform f = path.frame(s);
            const float r = radius(s) - (inner ? t : 0), dr = (radius(s + 0.002f) - radius(s - 0.002f)) / 0.004f;
            for (int j = 0; j <= sides; ++j) {
                const float a = 2 * kPiF * float(j % sides) / float(sides);
                const Vec3 d = f.X * std::cos(a) + f.Z * std::sin(a);
                Vertex v;
                v.p = f.T + d * r;
                v.n = normalize(d - f.Y * dr) * (inner ? -1.0f : 1.0f);
                v.u = s; v.v = float(j) / float(sides);
                m.v.push_back(v);
            }
        }
        const uint32_t w = uint32_t(sides) + 1;
        for (uint32_t k = 0; k + 1 < uint32_t(n); ++k)
            for (uint32_t j = 0; j < uint32_t(sides); ++j) {
                const uint32_t a = base + k * w + j, b = a + 1, c = a + w, d = c + 1;
                if (inner) m.i.insert(m.i.end(), {a, b, c, b, d, c}); else m.i.insert(m.i.end(), {a, c, b, b, c, d});
            }
    };
    shell(false);
    if (t > 0) shell(true);
    for (int end = 0; end < 2; ++end) {     // annular or solid end faces
        const float s = end ? s1 : s0;
        const Xform f = path.frame(s);
        const float ro = radius(s), ri = t > 0 ? ro - t : 0;
        const Vec3 nn = end ? f.Y : -f.Y;
        const uint32_t base = uint32_t(m.v.size());
        for (int j = 0; j <= sides; ++j) {
            const float a = 2 * kPiF * float(j % sides) / float(sides);
            const Vec3 d = f.X * std::cos(a) + f.Z * std::sin(a);
            Vertex v; v.n = nn; v.u = s; v.v = float(j) / float(sides);
            v.p = f.T + d * ro; m.v.push_back(v);
            v.p = f.T + d * ri; m.v.push_back(v);
        }
        for (uint32_t j = 0; j < uint32_t(sides); ++j) {
            const uint32_t a = base + 2 * j;
            if (end) { m.i.insert(m.i.end(), {a, a + 1, a + 2}); if (ri > 0) m.i.insert(m.i.end(), {a + 2, a + 1, a + 3}); }
            else { m.i.insert(m.i.end(), {a, a + 2, a + 1}); if (ri > 0) m.i.insert(m.i.end(), {a + 2, a + 3, a + 1}); }
        }
    }
    return m;
}

Mesh hoseClamp(float r, float w) {
    Mesh m = tube(r + 0.0011f, r - 0.0002f, w, 40, 0.0003f).transformed(translate(0, -w / 2, 0));
    m.append(box({0.0085f, w * 0.60f, 0.0042f}, 0.001f), translate(0, 0, r + 0.0042f));
    m.append(hexBolt(0.0052f, false), translate(0.0085f, 0, r + 0.0045f) * rotZ(-kPiF / 2));
    return m;
}

Mesh helix(float R, float r, float h, float turns, int sides, int perTurn) {
    std::vector<Vec3> p;
    const int n = int(turns * float(perTurn));
    for (int k = 0; k <= n; ++k) {
        const float t = turns * float(k) / float(n);
        // Closed ends: the first and last coil lie flat against their seats.
        const float a = clampf(t - 0.8f, 0, turns - 1.6f) / (turns - 1.6f), soft = a + 0.0f;
        const float y = r + (h - 2 * r) * mixf(t / turns, soft, 0.55f);
        p.push_back({R * std::cos(2 * kPiF * t), y, R * std::sin(2 * kPiF * t)});
    }
    Path q; q.p = p; q.len = 0;
    for (size_t k = 1; k < p.size(); ++k) q.len += length(p[k] - p[k - 1]);
    for (size_t k = 0; k < p.size(); ++k) {
        const Vec3 t = normalize(p[std::min(k + 1, p.size() - 1)] - p[k ? k - 1 : 0]);
        Vec3 x = normalize(Vec3{p[k].x, 0, p[k].z}); x = normalize(x - t * dot(x, t));
        q.frames.push_back({x, t, cross(x, t), p[k]});
    }
    return sweep(q, [r](float) { return r; }, 0, sides);
}

void optimize(Mesh& m) {
    if (m.i.empty()) return;
    std::vector<uint32_t> remap(m.v.size());
    const size_t n = meshopt_generateVertexRemap(remap.data(), m.i.data(), m.i.size(), m.v.data(), m.v.size(), sizeof(Vertex));
    std::vector<Vertex> v(n);
    meshopt_remapVertexBuffer(v.data(), m.v.data(), m.v.size(), sizeof(Vertex), remap.data());
    meshopt_remapIndexBuffer(m.i.data(), m.i.data(), m.i.size(), remap.data());
    meshopt_optimizeVertexCache(m.i.data(), m.i.data(), m.i.size(), n);
    const size_t used = meshopt_optimizeVertexFetch(v.data(), m.i.data(), m.i.size(), v.data(), n, sizeof(Vertex));
    v.resize(used);
    m.v.swap(v);
}

void flatten(Mesh& m, float minArea, float maxAngle) {
    std::vector<float> best(m.v.size(), minArea);
    std::vector<Vec3> to(m.v.size());
    const float lim = std::cos(maxAngle * kPiF / 180);
    for (size_t t = 0; t + 2 < m.i.size(); t += 3) {
        const Vec3 a = m.v[m.i[t]].p, c = cross(m.v[m.i[t + 1]].p - a, m.v[m.i[t + 2]].p - a);
        const float area = 0.5f * length(c);
        if (area <= minArea) continue;
        const Vec3 n = normalize(c);
        for (size_t j = 0; j < 3; ++j) { const uint32_t v = m.i[t + j]; if (area > best[v] && dot(n, m.v[v].n) > lim) { best[v] = area; to[v] = n; } }
    }
    for (size_t v = 0; v < m.v.size(); ++v) if (best[v] > minArea) m.v[v].n = to[v];
}

}  // namespace geo
