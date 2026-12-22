// Index ranges of a static mesh grouped by map cell, culled against the frustum and merged into few draws.
#pragma once
#include <algorithm>
#include <cmath>
#include <vector>

#include "render/camera.h"

namespace trike::render::land {

struct Range {
    int first = 0, core = 0, count = 0;  // indices; `core` omits the fine details at the end
    Vec3 lo{1e9, 1e9, 1e9}, hi{-1e9, -1e9, -1e9};  // bounds in absolute render axes (x east, y up, z south)
    void grow(double x, double y, double z) {
        lo = {std::min(lo.x, x), std::min(lo.y, y), std::min(lo.z, z)};
        hi = {std::max(hi.x, x), std::max(hi.y, y), std::max(hi.z, z)};
    }
    bool empty() const { return lo.x > hi.x; }
};

// Camera position in absolute render axes.
inline Vec3 absoluteRender(const Camera& c) { return {c.positionNed().y, -c.positionNed().z, -c.positionNed().x}; }

inline float distanceTo(const Range& r, const Vec3& p) {
    const double x = std::max({r.lo.x - p.x, p.x - r.hi.x, 0.0}), y = std::max({r.lo.y - p.y, p.y - r.hi.y, 0.0}),
                 z = std::max({r.lo.z - p.z, p.z - r.hi.z, 0.0});
    return float(std::sqrt(x * x + y * y + z * z));
}

// Calls draw(first, count) for runs of adjacent visible ranges.
template <class Draw>
void drawRanges(const std::vector<Range>& ranges, const Camera& cam, float maxDist, float detailDist, Draw&& draw) {
    const Frustum fr = cam.frustum();
    const Vec3 p = absoluteRender(cam);
    int first = 0, count = 0;
    for (const Range& r : ranges) {
        if (r.empty() || r.count == 0) continue;
        const float d = distanceTo(r, p);
        if (d > maxDist) continue;
        const Vec3f lo{float(r.lo.x - p.x), float(r.lo.y - p.y), float(r.lo.z - p.z)};
        const Vec3f hi{float(r.hi.x - p.x), float(r.hi.y - p.y), float(r.hi.z - p.z)};
        if (!fr.aabbVisible(lo, hi)) continue;
        const int n = d > detailDist ? r.core : r.count;
        if (count > 0 && first + count == r.first) {
            count += n;
        } else {
            if (count > 0) draw(first, count);
            first = r.first;
            count = n;
        }
    }
    if (count > 0) draw(first, count);
}

}  // namespace trike::render::land
