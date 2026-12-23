#include "sdf.h"
#include <atomic>
#include <thread>
#include <unordered_map>
#include "../../third_party/meshoptimizer/meshoptimizer.h"

namespace geo {

void parallelFor(int n, const std::function<void(int)>& f) {
    const int t = std::max(1, std::min(n, int(std::thread::hardware_concurrency())));
    std::atomic<int> next{0};
    std::vector<std::thread> pool;
    for (int k = 1; k < t; ++k) pool.emplace_back([&] { for (int i; (i = next++) < n;) f(i); });
    for (int i; (i = next++) < n;) f(i);
    for (auto& q : pool) q.join();
}

// ---- construction --------------------------------------------------------------------------------------
static Box3 xformBox(const Xform& x, Vec3 h) {
    Box3 b;
    for (int k = 0; k < 8; ++k) b.add(x.point({k & 1 ? h.x : -h.x, k & 2 ? h.y : -h.y, k & 4 ? h.z : -h.z}));
    return b;
}
void Sdf::push(Op o) { ops_.push_back(o); }

Sdf& Sdf::box(Mode m, const Xform& x, Vec3 h, float r, float k) {
    Op o{}; o.type = Op::Box; o.mode = m; o.mat = matFor(m); o.k = k; o.round = r; o.h = {h.x - r, h.y - r, h.z - r}; o.inv = inverseRigid(x); o.bb = xformBox(x, h);
    push(o); return *this;
}
Sdf& Sdf::cyl(Mode m, const Xform& x, float r, float half, float round, float k) {
    Op o{}; o.type = Op::Cyl; o.mode = m; o.mat = matFor(m); o.k = k; o.round = round; o.a = r - round; o.b = half - round; o.inv = inverseRigid(x); o.bb = xformBox(x, {r, half, r});
    push(o); return *this;
}
Sdf& Sdf::cyl(Mode m, Vec3 a, Vec3 b, float r, float round, float k) { return cyl(m, alignY((a + b) * 0.5f, b - a), r, 0.5f * length(b - a), round, k); }
Sdf& Sdf::capsule(Mode m, Vec3 a, Vec3 b, float ra, float rb, float k) {
    Op o{}; o.type = Op::Capsule; o.mode = m; o.mat = matFor(m); o.k = k; o.p = a; o.q = b; o.a = ra; o.b = rb;
    o.bb.add(a - Vec3{ra, ra, ra}); o.bb.add(a + Vec3{ra, ra, ra}); o.bb.add(b - Vec3{rb, rb, rb}); o.bb.add(b + Vec3{rb, rb, rb});
    push(o); return *this;
}
Sdf& Sdf::torus(Mode m, const Xform& x, float R, float r, float k) {
    Op o{}; o.type = Op::Torus; o.mode = m; o.mat = matFor(m); o.k = k; o.a = R; o.b = r; o.inv = inverseRigid(x); o.bb = xformBox(x, {R + r, r, R + r});
    push(o); return *this;
}
Sdf& Sdf::half(Mode m, Vec3 n, float d) {
    Op o{}; o.type = Op::Half; o.mode = m; o.mat = cut_; o.p = normalize(n); o.a = d; o.bb.lo = {-1e3f, -1e3f, -1e3f}; o.bb.hi = {1e3f, 1e3f, 1e3f};
    push(o); return *this;
}
Sdf& Sdf::prism(Mode m, const Xform& x, std::vector<Vec2> poly, float hz, float round, float k) {
    Op o{}; o.type = Op::Prism; o.mode = m; o.mat = matFor(m); o.k = k; o.round = round; o.b = hz - round; o.inv = inverseRigid(x);
    Box3 l;
    for (Vec2 p : poly) l.add({p.x, p.y, 0});
    l.lo = l.lo - Vec3{round, round, hz}; l.hi = l.hi + Vec3{round, round, hz};
    o.bb = xformBox(x * translate(l.center()), l.size() * 0.5f);
    o.poly = int(polys_->size());
    polys_->push_back(std::move(poly));
    push(o); return *this;
}
Sdf& Sdf::duct(Mode m, const std::vector<Vec3>& p, const std::vector<float>& r, float k) {
    begin();
    for (size_t i = 0; i + 1 < p.size(); ++i) capsule(Add, p[i], p[i + 1], r[std::min(i, r.size() - 1)], r[std::min(i + 1, r.size() - 1)], 0).finish(matFor(m));
    return end(m, k);
}
Sdf& Sdf::begin() { Op o{}; o.type = Op::Begin; o.mode = Add; open_.push_back(int(ops_.size())); push(o); return *this; }
Sdf& Sdf::end(Mode m, float k) {
    Op o{}; o.type = Op::End; o.mode = m; o.k = k; o.mat = matFor(m);
    o.match = open_.back(); open_.pop_back();
    float bulge = 0;
    for (size_t i = size_t(o.match) + 1; i < ops_.size(); ++i) if (ops_[i].mode == Add && ops_[i].type != Op::Begin) { o.bb.add(ops_[i].bb); bulge = std::max(bulge, 0.25f * ops_[i].k); }
    o.bb.lo = o.bb.lo - Vec3{bulge, bulge, bulge}; o.bb.hi = o.bb.hi + Vec3{bulge, bulge, bulge};
    ops_[size_t(o.match)].match = int(ops_.size());
    ops_[size_t(o.match)].bb = o.bb; ops_[size_t(o.match)].mode = m; ops_[size_t(o.match)].k = k;
    push(o); return *this;
}
Box3 Sdf::bounds() const {
    Box3 b;
    float bulge = 0;
    int depth = 0;
    for (const Op& o : ops_) {
        if (o.type == Op::Begin) { if (!depth++ && o.mode == Add) b.add(o.bb); }
        else if (o.type == Op::End) --depth;
        else if (!depth && o.mode == Add) b.add(o.bb);
        if (o.mode == Add) bulge = std::max(bulge, 0.25f * o.k);
    }
    // A filleted union reaches up to a quarter of its blend radius beyond the shapes it joins.
    b.lo = b.lo - Vec3{bulge, bulge, bulge}; b.hi = b.hi + Vec3{bulge, bulge, bulge};
    return b;
}

// ---- evaluation -----------------------------------------------------------------------------------------
float Sdf::prim(const Op& o, Vec3 p) const {
    switch (o.type) {
        case Op::Box: {
            const Vec3 q = o.inv.point(p), d{std::fabs(q.x) - o.h.x, std::fabs(q.y) - o.h.y, std::fabs(q.z) - o.h.z};
            return length(vmax(d, {0, 0, 0})) + std::min(std::max({d.x, d.y, d.z}), 0.0f) - o.round;
        }
        case Op::Cyl: {
            const Vec3 q = o.inv.point(p);
            const float dx = std::sqrt(q.x * q.x + q.z * q.z) - o.a, dy = std::fabs(q.y) - o.b, mx = std::max(dx, 0.0f), my = std::max(dy, 0.0f);
            return std::min(std::max(dx, dy), 0.0f) + std::sqrt(mx * mx + my * my) - o.round;
        }
        case Op::Capsule: {   // round cone
            const Vec3 ba = o.q - o.p, pa = p - o.p;
            const float l2 = dot(ba, ba);
            if (l2 < 1e-12f) return length(pa) - std::max(o.a, o.b);
            const float rr = o.a - o.b, a2 = l2 - rr * rr, il2 = 1.0f / l2, y = dot(pa, ba), z = y - l2;
            const Vec3 w = pa * l2 - ba * y;
            const float x2 = dot(w, w), y2 = y * y * l2, z2 = z * z * l2, k = (rr > 0 ? 1.0f : rr < 0 ? -1.0f : 0.0f) * rr * rr * x2;
            if ((z > 0 ? 1 : -1) * a2 * z2 > k) return std::sqrt(x2 + z2) * il2 - o.b;
            if ((y > 0 ? 1 : -1) * a2 * y2 < k) return std::sqrt(x2 + y2) * il2 - o.a;
            return (std::sqrt(std::max(0.0f, x2 * a2 * il2)) + y * rr) * il2 - o.a;
        }
        case Op::Torus: {
            const Vec3 q = o.inv.point(p);
            const float a = std::sqrt(q.x * q.x + q.z * q.z) - o.a;
            return std::sqrt(a * a + q.y * q.y) - o.b;
        }
        case Op::Half: return dot(p, o.p) - o.a;
        case Op::Prism: {
            const Vec3 q = o.inv.point(p);
            const auto& v = (*polys_)[size_t(o.poly)];
            const size_t n = v.size();
            float d = 1e30f, s = 1;
            for (size_t i = 0, j = n - 1; i < n; j = i++) {
                const Vec2 e = v[j] - v[i], w{q.x - v[i].x, q.y - v[i].y};
                const Vec2 b = w - e * clampf(dot(w, e) / std::max(1e-14f, dot(e, e)), 0, 1);
                d = std::min(d, dot(b, b));
                const bool c0 = q.y >= v[i].y, c1 = q.y < v[j].y, c2 = e.x * w.y > e.y * w.x;
                if ((c0 && c1 && c2) || (!c0 && !c1 && !c2)) s = -s;
            }
            const float dx = s * std::sqrt(d), dz = std::fabs(q.z) - o.b, mx = std::max(dx, 0.0f), mz = std::max(dz, 0.0f);
            return std::min(std::max(dx, dz), 0.0f) + std::sqrt(mx * mx + mz * mz) - o.round;
        }
        default: return 1e3f;
    }
}

template <bool M> float Sdf::run(Vec3 p, Mat* mat) const {
    float st[8]; Mat ms[8];
    int sp = 0;
    float d = 1e3f;
    Mat m = cast_;
    for (const Op& o : ops_) {
        if (o.type == Op::Begin) { st[sp] = d; ms[sp++] = m; d = 1e3f; m = cast_; continue; }
        float q, a; Mat qm;
        if (o.type == Op::End) { q = d; qm = o.mode == Add ? m : o.mat; a = st[--sp]; m = ms[sp]; }
        else { q = prim(o, p); qm = o.mat; a = d; }
        if (o.mode == Add) {
            if (M && q < a) m = qm;
            const float h = o.k > 0 ? std::max(o.k - std::fabs(a - q), 0.0f) / o.k : 0.0f;
            d = std::min(a, q) - h * h * o.k * 0.25f;
        } else {
            const float s = o.mode == Sub ? -q : q;
            if (M && s > a) m = qm;
            const float h = o.k > 0 ? std::max(o.k - std::fabs(a - s), 0.0f) / o.k : 0.0f;
            d = std::max(a, s) + h * h * o.k * 0.25f;
        }
    }
    if (M && mat) *mat = m;
    return d;
}
float Sdf::eval(Vec3 p) const { return run<false>(p, nullptr); }
Mat Sdf::matAt(Vec3 p) const { Mat m; run<true>(p, &m); return m; }
Vec3 Sdf::grad(Vec3 p, float h) const {
    return normalize({eval({p.x + h, p.y, p.z}) - eval({p.x - h, p.y, p.z}), eval({p.x, p.y + h, p.z}) - eval({p.x, p.y - h, p.z}), eval({p.x, p.y, p.z + h}) - eval({p.x, p.y, p.z - h})});
}

Sdf Sdf::local(Vec3 c, float r) const {
    Sdf s(cast_, cut_);
    s.polys_ = polys_;
    // A shape can be blended into by anything that comes after it, so its reach is the largest fillet radius from
    // its own operation onwards. Neighbouring blocks must agree on the field exactly or the mesh tears.
    std::vector<float> reach(ops_.size() + 1, 0.0f);
    for (size_t i = ops_.size(); i-- > 0;) reach[i] = std::max(reach[i + 1], ops_[i].k);
    for (size_t i = 0; i < ops_.size(); ++i) {
        const Op& o = ops_[i];
        const bool far = o.mode != And && o.type != Op::End && o.type != Op::Half && o.bb.distance(c) > r + reach[i] + 0.002f;
        if (far) { if (o.type == Op::Begin) i = size_t(o.match); continue; }
        s.ops_.push_back(o);
    }
    return s;
}

// ---- dual contouring --------------------------------------------------------------------------------------
Mesh meshSdf(const Sdf& f, const MeshOptions& opt) {
    constexpr int B = 12, C = B + 1;
    const float h = opt.voxel;
    Box3 bb = f.bounds();
    const Vec3 org = bb.lo - Vec3{2.37f * h, 2.41f * h, 2.29f * h};    // off-grid start avoids faces landing exactly on samples
    const Vec3 sz = bb.size();
    const int bx = int((sz.x / h + 5) / B) + 1, by = int((sz.y / h + 5) / B) + 1, bz = int((sz.z / h + 5) / B) + 1;
    struct Block { std::vector<uint8_t> sign; std::vector<int> id; std::vector<Vec3> v; int base = 0; };
    std::vector<Block> blocks(size_t(bx) * size_t(by) * size_t(bz));
    const float diag = 0.5f * std::sqrt(3.0f) * float(B) * h;
    auto corner = [&](int x, int y, int z) { return org + Vec3{float(x) * h, float(y) * h, float(z) * h}; };

    parallelFor(bx * by * bz, [&](int k) {
        const int ix = k % bx, iy = (k / bx) % by, iz = k / (bx * by);
        const Vec3 c = corner(ix * B, iy * B, iz * B) + Vec3{0.5f, 0.5f, 0.5f} * (float(B) * h);
        if (std::fabs(f.eval(c)) > diag * 1.02f) return;
        const Sdf s = f.local(c, diag + 2 * h);
        float val[C][C][C];
        bool pos = false, neg = false;
        for (int z = 0; z < C; ++z) for (int y = 0; y < C; ++y) for (int x = 0; x < C; ++x) {
            const float d = val[z][y][x] = s.eval(corner(ix * B + x, iy * B + y, iz * B + z));
            (d < 0 ? neg : pos) = true;
        }
        if (!pos || !neg) return;
        Block& bl = blocks[size_t(k)];
        bl.sign.resize(C * C * C);
        bl.id.assign(B * B * B, -1);
        for (int z = 0; z < C; ++z) for (int y = 0; y < C; ++y) for (int x = 0; x < C; ++x) bl.sign[size_t((z * C + y) * C + x)] = val[z][y][x] < 0;
        static const int E[12][2][3] = {{{0, 0, 0}, {1, 0, 0}}, {{0, 1, 0}, {1, 1, 0}}, {{0, 0, 1}, {1, 0, 1}}, {{0, 1, 1}, {1, 1, 1}}, {{0, 0, 0}, {0, 1, 0}}, {{1, 0, 0}, {1, 1, 0}},
                                        {{0, 0, 1}, {0, 1, 1}}, {{1, 0, 1}, {1, 1, 1}}, {{0, 0, 0}, {0, 0, 1}}, {{1, 0, 0}, {1, 0, 1}}, {{0, 1, 0}, {0, 1, 1}}, {{1, 1, 0}, {1, 1, 1}}};
        for (int z = 0; z < B; ++z) for (int y = 0; y < B; ++y) for (int x = 0; x < B; ++x) {
            Vec3 P[12], N[12], mean;
            int n = 0;
            for (const auto& e : E) {
                float a = val[z + e[0][2]][y + e[0][1]][x + e[0][0]], b = val[z + e[1][2]][y + e[1][1]][x + e[1][0]];
                if ((a < 0) == (b < 0)) continue;
                Vec3 pa = corner(ix * B + x + e[0][0], iy * B + y + e[0][1], iz * B + z + e[0][2]), pb = corner(ix * B + x + e[1][0], iy * B + y + e[1][1], iz * B + z + e[1][2]);
                Vec3 p = lerp(pa, pb, a / (a - b));
                for (int it = 0; it < 2; ++it) {                   // refine the crossing
                    const float d = s.eval(p);
                    if ((d < 0) == (a < 0)) { pa = p; a = d; } else { pb = p; b = d; }
                    p = lerp(pa, pb, std::fabs(a - b) > 1e-12f ? a / (a - b) : 0.5f);
                }
                P[n] = p; N[n] = s.grad(p); mean += p; ++n;
            }
            if (!n) continue;
            mean = mean / float(n);
            // Minimise the distance to all tangent planes, weakly tied to the mean crossing.
            float a00 = 0, a01 = 0, a02 = 0, a11 = 0, a12 = 0, a22 = 0; Vec3 r;
            for (int q = 0; q < n; ++q) {
                const Vec3 w = N[q]; const float d = dot(w, P[q] - mean);
                a00 += w.x * w.x; a01 += w.x * w.y; a02 += w.x * w.z; a11 += w.y * w.y; a12 += w.y * w.z; a22 += w.z * w.z; r += w * d;
            }
            const float lam = 0.012f * float(n);
            a00 += lam; a11 += lam; a22 += lam;
            const float c00 = a11 * a22 - a12 * a12, c01 = a02 * a12 - a01 * a22, c02 = a01 * a12 - a02 * a11, det = a00 * c00 + a01 * c01 + a02 * c02;
            Vec3 x0{(c00 * r.x + c01 * r.y + c02 * r.z), (c01 * r.x + (a00 * a22 - a02 * a02) * r.y + (a01 * a02 - a00 * a12) * r.z), (c02 * r.x + (a01 * a02 - a00 * a12) * r.y + (a00 * a11 - a01 * a01) * r.z)};
            x0 = mean + x0 / det;
            const Vec3 lo = corner(ix * B + x, iy * B + y, iz * B + z), hi = lo + Vec3{h, h, h};
            x0 = vmax(vmin(x0, hi), lo);
            bl.id[size_t((z * B + y) * B + x)] = int(bl.v.size());
            bl.v.push_back(x0);
        }
    });

    std::vector<Vec3> pos;
    for (auto& b : blocks) { b.base = int(pos.size()); pos.insert(pos.end(), b.v.begin(), b.v.end()); }
    auto vid = [&](int x, int y, int z) -> int {
        if (x < 0 || y < 0 || z < 0) return -1;
        const int ix = x / B, iy = y / B, iz = z / B;
        if (ix >= bx || iy >= by || iz >= bz) return -1;
        const Block& b = blocks[size_t((iz * by + iy) * bx + ix)];
        if (b.id.empty()) return -1;
        const int q = b.id[size_t(((z % B) * B + y % B) * B + x % B)];
        return q < 0 ? -1 : b.base + q;
    };
    std::vector<uint32_t> idx;
    for (int k = 0; k < int(blocks.size()); ++k) {
        const Block& b = blocks[size_t(k)];
        if (b.sign.empty()) continue;
        const int ox = (k % bx) * B, oy = ((k / bx) % by) * B, oz = (k / (bx * by)) * B;
        auto S = [&](int x, int y, int z) { return b.sign[size_t((z * C + y) * C + x)]; };
        for (int z = 0; z < B; ++z) for (int y = 0; y < B; ++y) for (int x = 0; x < B; ++x) {
            const uint8_t s0 = S(x, y, z);
            const int X = ox + x, Y = oy + y, Z = oz + z;
            auto quad = [&](int a, int c, int d, int e, bool fl) {
                if (a < 0 || c < 0 || d < 0 || e < 0) return;
                if (fl) std::swap(c, e);
                const uint32_t q[4] = {uint32_t(a), uint32_t(c), uint32_t(d), uint32_t(e)};
                // Split along the shorter diagonal
                if (length(pos[q[0]] - pos[q[2]]) <= length(pos[q[1]] - pos[q[3]])) idx.insert(idx.end(), {q[0], q[1], q[2], q[0], q[2], q[3]});
                else idx.insert(idx.end(), {q[0], q[1], q[3], q[1], q[2], q[3]});
            };
            if (s0 != S(x + 1, y, z)) quad(vid(X, Y - 1, Z - 1), vid(X, Y, Z - 1), vid(X, Y, Z), vid(X, Y - 1, Z), !s0);
            if (s0 != S(x, y + 1, z)) quad(vid(X - 1, Y, Z - 1), vid(X - 1, Y, Z), vid(X, Y, Z), vid(X, Y, Z - 1), !s0);
            if (s0 != S(x, y, z + 1)) quad(vid(X - 1, Y - 1, Z), vid(X, Y - 1, Z), vid(X, Y, Z), vid(X - 1, Y, Z), !s0);
        }
    }
    if (idx.empty()) return {};

    // Simplify with the surface normal as a vertex attribute, so flat faces next to fillets keep clean shading.
    std::vector<Vec3> vn(pos.size());
    const int np = int(pos.size()), grain = 1024;
    parallelFor((np + grain - 1) / grain, [&](int q) {
        for (int k = q * grain; k < std::min(np, (q + 1) * grain); ++k) vn[size_t(k)] = f.local(pos[size_t(k)], 0.001f).grad(pos[size_t(k)], 1e-4f);
    });
    std::vector<uint32_t> out(idx.size());
    float err = 0;
    const float w = opt.normalWeight, weights[3] = {w, w, w};
    out.resize(meshopt_simplifyWithAttributes(out.data(), idx.data(), idx.size(), &pos[0].x, pos.size(), sizeof(Vec3), &vn[0].x, sizeof(Vec3), weights, 3, nullptr, idx.size() / 40, opt.error,
                                              meshopt_SimplifyErrorAbsolute, &err));

    // --- Normals: sample the field just inside each triangle corner, then merge what belongs to one smooth surface ---
    const int nt = int(out.size() / 3);
    std::vector<Vec3> cn(out.size());
    std::vector<uint8_t> cm(size_t(nt), 0);
    std::vector<float> area(size_t(nt), 0.0f);
    const int chunk = 512;
    parallelFor((nt + chunk - 1) / chunk, [&](int q) {
        for (int t = q * chunk; t < std::min(nt, (q + 1) * chunk); ++t) {
            const Vec3 a = pos[out[size_t(t) * 3]], b = pos[out[size_t(t) * 3 + 1]], c = pos[out[size_t(t) * 3 + 2]], g = (a + b + c) / 3;
            const Vec3 cr = cross(b - a, c - a), fn = normalize(cr);
            area[size_t(t)] = length(cr) + 1e-12f;
            const Sdf s = f.local(g, std::max({length(a - g), length(b - g), length(c - g)}) + 0.004f);
            cm[size_t(t)] = s.matAt(g);
            for (int j = 0; j < 3; ++j) {
                const Vec3 v = pos[out[size_t(t * 3 + j)]], d = g - v;
                const float l = length(d);
                const Vec3 n = s.grad(v + d * (std::min(0.3f * l, 0.35f * h) / std::max(l, 1e-9f)));
                cn[size_t(t * 3 + j)] = dot(n, fn) > 0.25f ? n : fn;
            }
        }
    });
    Mesh m;
    m.i.resize(out.size());
    std::vector<std::vector<uint32_t>> at(pos.size());
    for (uint32_t k = 0; k < out.size(); ++k) at[out[k]].push_back(k);
    const float cc = std::cos(opt.crease * kPiF / 180);
    std::vector<int> pvert;
    for (size_t p = 0; p < pos.size(); ++p) {
        auto& L = at[p];
        while (!L.empty()) {                                   // peel off one smooth, same-finish cluster at a time
            const Vec3 n0 = cn[L[0]]; const uint8_t m0 = cm[L[0] / 3];
            Vec3 sum; std::vector<uint32_t> rest, take;
            for (uint32_t k : L) if (cm[k / 3] == m0 && dot(cn[k], n0) > cc) { sum += cn[k] * area[k / 3]; take.push_back(k); } else rest.push_back(k);     // large flat faces win, so they shade flat right up to a fillet
            Vertex v; v.p = pos[p]; v.n = normalize(sum); v.mat = m0;
            for (uint32_t k : take) m.i[k] = uint32_t(m.v.size());
            m.v.push_back(v);
            L.swap(rest);
        }
    }
    if (opt.ao) {
        const int nv = int(m.v.size());
        parallelFor((nv + chunk - 1) / chunk, [&](int q) {
            for (int k = q * chunk; k < std::min(nv, (q + 1) * chunk); ++k) {
                Vertex& v = m.v[size_t(k)];
                float o = 0, w = 1;
                for (const float r : {0.004f, 0.010f, 0.022f, 0.045f}) { o += w * (r - std::max(0.0f, f.eval(v.p + v.n * r))) / r; w *= 0.72f; }
                v.pad0 = uint8_t(clampf(1.0f - 0.33f * o, 0.12f, 1.0f) * 255.0f);
            }
        });
    } else for (auto& v : m.v) v.pad0 = 255;
    optimize(m);
    return m;
}

}  // namespace geo
