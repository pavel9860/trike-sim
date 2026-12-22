#include "world/macro_shape.h"

#include <cmath>

#include "core/math.h"

namespace trike {

MacroShape::MacroShape(uint64_t seed)
    : warp(seed * 16 + 1), coast(seed * 16 + 2), hills(seed * 16 + 3), peaks(seed * 16 + 4), detail(seed * 16 + 5),
      cover(seed * 16 + 6) {}

double MacroShape::mountain(double n, double e) const {
    const double x = e / 1000.0, y = n / 1000.0;
    return smoothstep(3.0, 9.5, x + 3.4 * hills.fbm(y / 4.5 + 40.0, x / 6.0, 4));
}

double MacroShape::height(double n, double e) const {
    const double x = e / 1000.0, y = n / 1000.0;
    const double wx = x + 0.9 * warp.fbm(x / 4.0, y / 4.0, 4), wy = y + 0.9 * warp.fbm(x / 4.0 + 9.2, y / 4.0 - 3.3, 4);

    // Signed distance-like coordinate from the coast [km], positive inland.
    const double shore = -4.3 + 1.6 * coast.fbm(y / 5.5, 0.37, 4) + 0.55 * coast.fbm(y / 1.6 + 20.0, x / 1.6, 4);
    const double s = x + 0.3 * (wx - x) - shore;
    if (s <= 0.0) return 95.0 * s / (1.3 - s) + 1.5 * detail.fbm(x / 0.4, y / 0.4, 3) * smoothstep(0.0, 0.3, -s);

    const double inland = smoothstep(0.15, 2.2, s);
    double h = 13.0 * std::fmin(s, 1.0) + 30.0 * smoothstep(0.4, 3.0, s);

    // Rolling hills, higher and rougher towards the east, with broad valleys.
    const double roll = hills.warpedFbm(wx / 2.6, wy / 2.6, 5, 0.7);
    const double crest = hills.ridged(wx / 1.7 + 11.0, wy / 1.7, 3, 2.1, 0.45, 1.0, 1.8);
    const double east = smoothstep(-2.0, 5.0, x);
    h += inland * ((62.0 + 80.0 * east) * (roll + 0.35) + (16.0 + 40.0 * east) * crest + 12.0 * std::fmax(x + 2.0, 0.0));

    const double m = mountain(n, e);
    if (m > 0.0) {
        const double r = peaks.ridged(wx / 4.6, wy / 4.6, 6, 2.05, 0.52, 1.0, 2.0);
        const double broad = peaks.fbm(wx / 7.0 + 5.0, wy / 7.0, 3);
        h += m * m * (260.0 + 800.0 * r + 330.0 * broad);
    }

    // Home dome: the highest ground within a kilometre or so.
    const double rad = std::sqrt(n * n + e * e) / 1000.0;
    const double d = 1.0 - smoothstep(0.9, 2.9, rad);
    if (d > 0.0) h = lerp(h, 92.0 - 4.0 * rad * rad + 3.0 * detail.fbm(x / 0.5, y / 0.5, 3), d);
    return h > 0.05 ? h : 0.05;
}

}  // namespace trike
