#include "router.h"
#include "mesh.h"

namespace geo {

float developedLength(const std::vector<Vec3>& p) { float l = 0; for (size_t k = 1; k < p.size(); ++k) l += length(p[k] - p[k - 1]); return l; }

void route(std::vector<RoutedTube>& T, const RouterOptions& o) {
    const int n = o.points;
    for (size_t t = 0; t < T.size(); ++t) {
        RoutedTube& q = T[t];
        std::vector<Vec3> g{q.p0, q.p0 + q.d0 * o.straight};
        g.insert(g.end(), q.guide.begin(), q.guide.end());
        g.push_back(q.p1 - q.d1 * o.straight); g.push_back(q.p1);
        const float gl = developedLength(g);
        q.p.resize(size_t(n));
        size_t j = 0; float at = 0;
        for (int k = 0; k < n; ++k) {
            const float s = gl * float(k) / float(n - 1);
            while (j + 2 < g.size() && at + length(g[j + 1] - g[j]) < s) { at += length(g[j + 1] - g[j]); ++j; }
            q.p[size_t(k)] = lerp(g[j], g[j + 1], clampf((s - at) / std::max(1e-6f, length(g[j + 1] - g[j])), 0, 1));
        }
    }
    // Each tube is stored as a smooth deviation from its shortest natural course (a Hermite curve between the end
    // clamps). Relaxation smooths it and pushes it clear of obstacles; the developed length is then restored by
    // scaling the whole deviation. That changes the size of a bend and can never wrinkle the tube, so the result
    // settles into the gentlest curve of exactly the requested length.
    const float step0 = 1.0f / float(n - 1);
    std::vector<std::vector<Vec3>> base(T.size());
    std::vector<int> lead(T.size());
    for (size_t t = 0; t < T.size(); ++t) {
        RoutedTube& q = T[t];
        lead[t] = std::max(1, int(std::lround(o.straight / (q.length * step0))));
        const float seg = q.length * step0;
        const int l = lead[t];
        const Vec3 a = q.p0 + q.d0 * (seg * float(l)), b = q.p1 - q.d1 * (seg * float(l));
        const float m = 0.75f * length(b - a);
        base[t].resize(size_t(n));
        for (int k = 0; k < n; ++k) {
            if (k <= l) { base[t][size_t(k)] = q.p0 + q.d0 * (seg * float(k)); continue; }
            if (k >= n - 1 - l) { base[t][size_t(k)] = q.p1 - q.d1 * (seg * float(n - 1 - k)); continue; }
            const float u = float(k - l) / float(n - 1 - 2 * l), u2 = u * u, u3 = u2 * u;
            base[t][size_t(k)] = a * (2 * u3 - 3 * u2 + 1) + q.d0 * (m * (u3 - 2 * u2 + u)) + b * (-2 * u3 + 3 * u2) + q.d1 * (m * (u3 - u2));
        }
    }
    // The scaling fades out towards the clamps, where only the smoothing decides, so tubes leave their stubs tangentially.
    std::vector<std::vector<float>> fade(T.size());
    for (size_t t = 0; t < T.size(); ++t) {
        fade[t].assign(size_t(n), 0.0f);
        for (int k = lead[t] + 1; k < n - 1 - lead[t]; ++k) { const float u = float(k - lead[t]) / float(n - 1 - 2 * lead[t]); fade[t][size_t(k)] = smoothf(0, 0.34f, u) * smoothf(0, 0.34f, 1 - u); }
    }
    auto restore = [&](size_t t) {
        RoutedTube& q = T[t];
        const auto& B = base[t];
        auto at = [&](int k, float g) { return B[size_t(k)] + (q.p[size_t(k)] - B[size_t(k)]) * (1 + (g - 1) * fade[t][size_t(k)]); };
        auto len = [&](float g) { float l = 0; Vec3 last = B[0]; for (int k = 1; k < n; ++k) { const Vec3 p = at(k, g); l += length(p - last); last = p; } return l; };
        float lo = 0, hi = 1;
        while (len(hi) < q.length && hi < 64) { lo = hi; hi *= 1.5f; }
        for (int k = 0; k < 22; ++k) { const float m = 0.5f * (lo + hi); (len(m) < q.length ? lo : hi) = m; }
        const float g = 0.5f * (lo + hi);
        std::vector<Vec3> r(static_cast<size_t>(n));
        for (int k = 0; k < n; ++k) r[size_t(k)] = at(k, g);
        q.p.swap(r);
    };
    auto even = [&](size_t t) {      // respace the free points evenly along the curve
        RoutedTube& q = T[t];
        const int l = lead[t], h = n - 1 - l;
        std::vector<float> s(size_t(h - l) + 1, 0.0f);
        for (int k = l + 1; k <= h; ++k) s[size_t(k - l)] = s[size_t(k - l - 1)] + length(q.p[size_t(k)] - q.p[size_t(k - 1)]);
        std::vector<Vec3> r = q.p;
        size_t j = 0;
        for (int k = l + 1; k < h; ++k) {
            const float w = s.back() * float(k - l) / float(h - l);
            while (j + 2 < s.size() && s[j + 1] < w) ++j;
            r[size_t(k)] = lerp(q.p[size_t(l) + j], q.p[size_t(l) + j + 1], clampf((w - s[j]) / std::max(1e-9f, s[j + 1] - s[j]), 0, 1));
        }
        q.p.swap(r);
    };
    // Tubes keep out of each other's way, except in the clamped ends where they gather in the collector.
    auto separate = [&](float share) {
        for (size_t a = 0; a < T.size(); ++a) for (size_t b = a + 1; b < T.size(); ++b) {
            const float need = T[a].radius + T[b].radius + o.gap;
            const int la = lead[a], lb = lead[b];
            for (int i = la + 1; i < n - 1; ++i) for (int j = lb + 1; j < n - 1; ++j) {
                Vec3 &p = T[a].p[size_t(i)], &q = T[b].p[size_t(j)];
                const Vec3 d = p - q;
                const float l2 = dot(d, d);
                if (l2 >= need * need || l2 < 1e-12f) continue;
                const float wa = i < n - 1 - la ? 1.0f : 0.0f, wb = j < n - 1 - lb ? 1.0f : 0.0f;
                if (wa + wb == 0) continue;
                const float l = std::sqrt(l2);
                const Vec3 c = d * (2 * share * (need - l) / l / (wa + wb));
                p += c * wa; q -= c * wb;
            }
        }
    };
    for (int it = 0; it < o.iterations; ++it) {
        const bool last = it > o.iterations - 6;                       // finish with pure smoothing
        for (size_t t = 0; t < T.size(); ++t) {
            RoutedTube& q = T[t];
            const int l = lead[t];
            for (int k = 0; k <= l; ++k) { q.p[size_t(k)] = base[t][size_t(k)]; q.p[size_t(n - 1 - k)] = base[t][size_t(n - 1 - k)]; }
            // Descent on the bending energy at three length scales. A beam leaves its clamp tangentially; plain
            // averaging would act like a stretched string and kink there.
            for (int m : {4, 2, 1}) {
                std::vector<Vec3> lap(static_cast<size_t>(n));
                if (o.stiffEnds) {
                    const float seg = q.length * step0;
                    const auto at = [&](int k) { return k < 0 ? q.p0 + q.d0 * (seg * float(k)) : k >= n ? q.p1 + q.d1 * (seg * float(k - n + 1)) : q.p[size_t(k)]; };
                    for (int k = 0; k < n; ++k) lap[size_t(k)] = (at(k - m) + at(k + m)) * 0.5f - q.p[size_t(k)];
                } else for (int k = m; k < n - m; ++k) lap[size_t(k)] = (q.p[size_t(k - m)] + q.p[size_t(k + m)]) * 0.5f - q.p[size_t(k)];
                for (int k = l + 1; k < n - 1 - l; ++k) {
                    Vec3 g = -lap[size_t(k)];
                    if (k - m >= 0) g += lap[size_t(k - m)] * 0.5f;
                    if (k + m < n) g += lap[size_t(k + m)] * 0.5f;
                    q.p[size_t(k)] -= g * 0.42f;
                }
            }
            if (o.push && !last) for (int k = l + 3; k < n - 1 - l; ++k) q.p[size_t(k)] += o.push(q.p[size_t(k)], q.radius);
        }
        if (!last) separate(0.5f);
        for (size_t t = 0; t < T.size(); ++t) {
            if (it % 12 == 0) even(t);
            restore(t);
            if (o.push && !last) for (int k = lead[t] + 3; k < n - 1 - lead[t]; ++k) T[t].p[size_t(k)] += o.push(T[t].p[size_t(k)], T[t].radius);
        }
        if (!last) separate(0.5f);
    }
}

// A tube along a clamped cubic B-spline over its two ends, a lead of the given length at either and three points between
// them. Those are moved away from the straight line between the ends, or towards it, until the length is right
void bendAlong(RoutedTube& q, float leadIn, const Vec3 (&via)[3], float leadOut, int points) {
    const auto curve = [&](float f) {
        std::vector<Vec3> c{q.p0, q.p0 + q.d0 * leadIn};
        for (int k = 0; k < 3; ++k) { const Vec3 m = lerp(q.p0, q.p1, 0.25f * float(k + 1)); c.push_back(m + (via[k] - m) * f); }
        c.push_back(q.p1 - q.d1 * leadOut); c.push_back(q.p1);
        const int spans = int(c.size()) - 3;
        const auto knot = [&](int k) { return clampf(float(k - 3), 0, float(spans)); };
        std::vector<Vec3> p;
        for (int k = 0; k <= 160; ++k) {                    // de Boor
            const float u = float(spans) * float(k) / 160;
            const int j = 3 + std::min(spans - 1, int(u));
            Vec3 d[4];
            for (int i = 0; i < 4; ++i) d[i] = c[size_t(j - 3 + i)];
            for (int r = 1; r < 4; ++r) for (int i = 3; i >= r; --i) { const float a = knot(i + j - 3); d[i] = lerp(d[i - 1], d[i], (u - a) / (knot(i + 1 + j - r) - a)); }
            p.push_back(d[3]);
        }
        return p;
    };
    float lo = 0.6f, hi = 1.6f;
    for (int k = 0; k < 22; ++k) { const float m = 0.5f * (lo + hi); (developedLength(curve(m)) < q.length ? lo : hi) = m; }
    const Path even = makePath(curve(0.5f * (lo + hi)), 0.002f);
    q.p.clear();
    for (int k = 0; k < points; ++k) q.p.push_back(even.frame(even.len * float(k) / float(points - 1)).T);
    q.p.front() = q.p0; q.p.back() = q.p1;
}

float minimumBend(const std::vector<Vec3>& p) {
    float m = 1e9f;
    for (size_t k = 2; k + 2 < p.size(); ++k) {
        const Vec3 a = p[k - 2], b = p[k], c = p[k + 2];
        const float A = length(cross(b - a, c - a));      // twice the triangle area
        if (A > 1e-9f) m = std::min(m, length(b - a) * length(c - b) * length(a - c) / (2 * A));
    }
    return m;
}

float bendMargin(const RoutedTube& t) { return minimumBend(t.p) / t.radius; }

float selfGap(const RoutedTube& t) {
    float m = 1e9f;
    for (size_t i = 0; i < t.p.size(); ++i) {
        float along = 0;
        for (size_t j = i + 1; j < t.p.size(); ++j) {
            along += length(t.p[j] - t.p[j - 1]);
            if (along > kPiF * 1.2f * t.radius) m = std::min(m, length(t.p[i] - t.p[j]) - 2 * t.radius);      // further on than half a turn as tight as can be
        }
    }
    return m;
}

float minimumGap(const std::vector<RoutedTube>& T) {
    float m = 1e9f;
    for (size_t a = 0; a < T.size(); ++a) for (size_t b = a + 1; b < T.size(); ++b)
        for (size_t i = 5; i + 5 < T[a].p.size(); ++i) for (size_t j = 5; j + 5 < T[b].p.size(); ++j) m = std::min(m, length(T[a].p[i] - T[b].p[j]) - T[a].radius - T[b].radius);
    return m;
}

}  // namespace geo
