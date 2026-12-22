#include "world/heightfield.h"

#include <cmath>

namespace trike {
namespace {

// Catmull-Rom weights and their derivatives.
inline void weights(double t, double w[4]) {
    const double t2 = t * t, t3 = t2 * t;
    w[0] = 0.5 * (-t3 + 2.0 * t2 - t);
    w[1] = 0.5 * (3.0 * t3 - 5.0 * t2 + 2.0);
    w[2] = 0.5 * (-3.0 * t3 + 4.0 * t2 + t);
    w[3] = 0.5 * (t3 - t2);
}
inline void dweights(double t, double w[4]) {
    const double t2 = t * t;
    w[0] = 0.5 * (-3.0 * t2 + 4.0 * t - 1.0);
    w[1] = 0.5 * (9.0 * t2 - 10.0 * t);
    w[2] = 0.5 * (-9.0 * t2 + 8.0 * t + 1.0);
    w[3] = 0.5 * (3.0 * t2 - 2.0 * t);
}
// Cell index and fraction along one axis, clamped to the grid (NaN maps to 0).
inline int cellOf(double u, int size, double* t) {
    const double hi = size - 1;
    u = u > 0.0 ? (u < hi ? u : hi) : 0.0;
    int i = static_cast<int>(u);
    if (i > size - 2) i = size - 2;
    *t = u - i;
    return i;
}

template <bool kGrad>
inline double eval(const GridSpec& g, const float* h, double n, double e, double* dn, double* de) {
    double tr, tc;
    const int r = cellOf((n - g.n0) / g.dx, g.size, &tr), c = cellOf((e - g.e0) / g.dx, g.size, &tc);
    double wr[4], wc[4], dr[4], dc[4];
    weights(tr, wr);
    weights(tc, wc);
    if constexpr (kGrad) {
        dweights(tr, dr);
        dweights(tc, dc);
    }
    const int last = g.size - 1;
    const int c0 = c > 0 ? c - 1 : 0, c3 = c + 2 <= last ? c + 2 : last;
    const int rows[4] = {r > 0 ? r - 1 : 0, r, r + 1, r + 2 <= last ? r + 2 : last};
    double v = 0.0, gr = 0.0, gc = 0.0;
    for (int k = 0; k < 4; ++k) {
        const float* p = h + static_cast<size_t>(rows[k]) * static_cast<size_t>(g.size);
        const double a = p[c0], b = p[c], cc = p[c + 1], d = p[c3];
        const double row = a * wc[0] + b * wc[1] + cc * wc[2] + d * wc[3];
        v += row * wr[k];
        if constexpr (kGrad) {
            gr += row * dr[k];
            gc += (a * dc[0] + b * dc[1] + cc * dc[2] + d * dc[3]) * wr[k];
        }
    }
    if constexpr (kGrad) {
        *dn = gr / g.dx;
        *de = gc / g.dx;
    }
    return v;
}

}  // namespace

double Heightfield::height(double n, double e) const { return eval<false>(g_, h_.data(), n, e, nullptr, nullptr); }

double Heightfield::heightGrad(double n, double e, double* dn, double* de) const {
    return eval<true>(g_, h_.data(), n, e, dn, de);
}

size_t Heightfield::nearest(double n, double e) const {
    const double hi = g_.size - 1;
    double u = (n - g_.n0) / g_.dx + 0.5, v = (e - g_.e0) / g_.dx + 0.5;
    u = u > 0.0 ? (u < hi ? u : hi) : 0.0;
    v = v > 0.0 ? (v < hi ? v : hi) : 0.0;
    return index(static_cast<int>(u), static_cast<int>(v));
}

Surface Heightfield::surface(double n, double e) const {
    if (af_.contains(n, e)) return af_.paved ? Surface::Asphalt : Surface::Grass;
    return static_cast<Surface>(lc_[nearest(n, e)]);
}

TerrainSample Heightfield::sample(double n, double e) const {
    double dn, de;
    TerrainSample s;
    s.h = eval<true>(g_, h_.data(), n, e, &dn, &de);
    const double inv = 1.0 / std::sqrt(dn * dn + de * de + 1.0);
    s.normal = {-dn * inv, -de * inv, -inv};
    s.surface = surface(n, e);
    return s;
}

bool Heightfield::waterSurface(double n, double e, double* level) const {
    const float w = water_[nearest(n, e)];
    if (w <= kDry || height(n, e) >= static_cast<double>(w)) return false;
    if (level) *level = static_cast<double>(w);
    return true;
}

}  // namespace trike
