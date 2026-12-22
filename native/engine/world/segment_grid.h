// Uniform-grid index of 2D line segments (roads, rivers) for proximity and crossing queries during generation.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace trike {

struct Segment {
    float n0, e0, n1, e1;
    float halfWidth;
};

class SegmentGrid {
public:
    static constexpr float kCell = 64.0f;
    SegmentGrid(double n0, double e0, double extent)
        : n0_(static_cast<float>(n0)), e0_(static_cast<float>(e0)), side_(static_cast<int>(extent / 64.0) + 1),
          cells_(static_cast<size_t>(side_) * static_cast<size_t>(side_)) {}

    void add(const Segment& s) {
        const int id = static_cast<int>(segs_.size());
        segs_.push_back(s);
        const int r0 = cell(std::min(s.n0, s.n1) - n0_), r1 = cell(std::max(s.n0, s.n1) - n0_);
        const int c0 = cell(std::min(s.e0, s.e1) - e0_), c1 = cell(std::max(s.e0, s.e1) - e0_);
        for (int r = r0; r <= r1; ++r)
            for (int c = c0; c <= c1; ++c) cells_[static_cast<size_t>(r * side_ + c)].push_back(id);
    }
    const Segment& operator[](int i) const { return segs_[static_cast<size_t>(i)]; }
    // Calls f(index) for every segment registered within `reach` of (n, e); a segment may be visited twice.
    template <class F>
    void near(float n, float e, float reach, const F& f) const {
        for (int r = cell(n - reach - n0_); r <= cell(n + reach - n0_); ++r)
            for (int c = cell(e - reach - e0_); c <= cell(e + reach - e0_); ++c)
                for (const int i : cells_[static_cast<size_t>(r * side_ + c)]) f(i);
    }
    // True if a segment's surface comes within `margin` of the point.
    bool within(float n, float e, float margin) const {
        bool hit = false;
        near(n, e, margin + 8.0f, [&](int i) {
            const Segment& s = (*this)[i];
            const float reach = s.halfWidth + margin;
            hit = hit || distance2(s, n, e) < reach * reach;
        });
        return hit;
    }
    static float distance2(const Segment& s, float n, float e) {
        const float dn = s.n1 - s.n0, de = s.e1 - s.e0, l2 = dn * dn + de * de;
        const float t = l2 > 0.0f ? std::clamp(((n - s.n0) * dn + (e - s.e0) * de) / l2, 0.0f, 1.0f) : 0.0f;
        const float x = s.n0 + t * dn - n, y = s.e0 + t * de - e;
        return x * x + y * y;
    }

private:
    int cell(float u) const { return std::clamp(static_cast<int>(u / kCell), 0, side_ - 1); }
    float n0_, e0_;
    int side_;
    std::vector<std::vector<int>> cells_;
    std::vector<Segment> segs_;
};

}  // namespace trike
