#include <algorithm>
#include <cmath>

#include "render/terrain/mesh_builder.h"

namespace trike::render::land {

uint32_t MeshBuilder::add(const Vec3f& p, const Vec3f& n, const Colour& c, Mat m, float u, float v) {
    const auto n8 = [](float x) { return int8_t(std::lround(std::min(std::max(x, -1.0f), 1.0f) * 127.0f)); };
    const auto c8 = [](float x) { return uint8_t(std::sqrt(std::min(std::max(x, 0.0f), 1.0f)) * 255.0f + 0.5f); };
    v_.push_back({p.x, p.y, p.z, n8(n.x), n8(n.y), n8(n.z), 0, c8(c.r), c8(c.g), c8(c.b), uint8_t(m), u, v});
    range_[size_t(group_)].grow(double(p.x), double(p.y), double(p.z));
    return uint32_t(v_.size() - 1);
}

void MeshBuilder::tri(const Vec3f p[3], const Vec3f& out, const Colour& c, Mat m, const float uv[6]) {
    Vec3f n = normalize(cross(p[1] - p[0], p[2] - p[0]));
    const bool flip = dot(n, out) < 0.0f;
    if (flip) n = -n;
    uint32_t i[3];
    for (int k = 0; k < 3; ++k) i[k] = add(p[k], n, c, m, uv ? uv[2 * k] : 0.0f, uv ? uv[2 * k + 1] : 0.0f);
    if (flip) std::swap(i[1], i[2]);
    auto& list = (detail_ ? fine_ : core_)[size_t(group_)];
    list.insert(list.end(), i, i + 3);
}

void MeshBuilder::quad(const Vec3f& p0, const Vec3f& p1, const Vec3f& p2, const Vec3f& p3, const Vec3f& out,
                       const Colour& c, Mat m, float u0, float v0, float u1, float v1) {
    Vec3f n = normalize(cross(p1 - p0, p2 - p0));
    const bool flip = dot(n, out) < 0.0f;
    if (flip) n = -n;
    const uint32_t a = add(p0, n, c, m, u0, v0), b = add(p1, n, c, m, u1, v0), cc = add(p2, n, c, m, u1, v1),
                   d = add(p3, n, c, m, u0, v1);
    auto& list = (detail_ ? fine_ : core_)[size_t(group_)];
    if (flip)
        list.insert(list.end(), {a, cc, b, a, d, cc});
    else
        list.insert(list.end(), {a, b, cc, a, cc, d});
}

void MeshBuilder::box(const Frame3& f, float along, float up, float side, float la, float lu, float ls,
                      const Colour& c, Mat m, bool bottom) {
    const float a0 = along - 0.5f * la, a1 = along + 0.5f * la, y0 = up - 0.5f * lu, y1 = up + 0.5f * lu,
                s0 = side - 0.5f * ls, s1 = side + 0.5f * ls;
    quad(f.at(a1, y0, s0), f.at(a1, y0, s1), f.at(a1, y1, s1), f.at(a1, y1, s0), f.dir(1, 0, 0), c, m, 0, 0, ls, lu);
    quad(f.at(a0, y0, s0), f.at(a0, y0, s1), f.at(a0, y1, s1), f.at(a0, y1, s0), f.dir(-1, 0, 0), c, m, 0, 0, ls, lu);
    quad(f.at(a0, y0, s1), f.at(a1, y0, s1), f.at(a1, y1, s1), f.at(a0, y1, s1), f.dir(0, 0, 1), c, m, 0, 0, la, lu);
    quad(f.at(a0, y0, s0), f.at(a1, y0, s0), f.at(a1, y1, s0), f.at(a0, y1, s0), f.dir(0, 0, -1), c, m, 0, 0, la, lu);
    quad(f.at(a0, y1, s0), f.at(a1, y1, s0), f.at(a1, y1, s1), f.at(a0, y1, s1), f.dir(0, 1, 0), c, m, 0, 0, la, ls);
    if (bottom)
        quad(f.at(a0, y0, s0), f.at(a1, y0, s0), f.at(a1, y0, s1), f.at(a0, y0, s1), f.dir(0, -1, 0), c, m, 0, 0, la, ls);
}

void MeshBuilder::cylinder(const Frame3& f, float along, float up, float side, float radius, float height, int sides,
                           const Colour& c, Mat m, bool axisSide) {
    // Vertical from `up`, or lying along the side axis and centred (wheels, tanks).
    const auto point = [&](float ang, float t) {
        const float x = std::cos(ang) * radius, y = std::sin(ang) * radius;
        return axisSide ? f.at(along + x, up + y, side + (t - 0.5f) * height) : f.at(along + x, up + t * height, side + y);
    };
    for (int i = 0; i < sides; ++i) {
        const float a0 = 6.2831853f * float(i) / float(sides), a1 = 6.2831853f * float(i + 1) / float(sides);
        const float am = 0.5f * (a0 + a1);
        const Vec3f out = axisSide ? f.dir(std::cos(am), std::sin(am), 0) : f.dir(std::cos(am), 0, std::sin(am));
        quad(point(a0, 0), point(a1, 0), point(a1, 1), point(a0, 1), out, c, m, 0, 0, 1, height);
        for (int end = 0; end < 2; ++end) {
            if (!axisSide && end == 0) continue;
            const float t = float(end);
            const Vec3f centre = axisSide ? f.at(along, up, side + (t - 0.5f) * height) : f.at(along, up + t * height, side);
            const Vec3f p[3] = {centre, point(a0, t), point(a1, t)};
            tri(p, axisSide ? f.dir(0, 0, t * 2.0f - 1.0f) : f.dir(0, 1, 0), c, m);
        }
    }
}

void MeshBuilder::finish(std::vector<ObjVertex>& v, std::vector<uint32_t>& idx, std::vector<Range>& ranges) {
    const uint32_t base = uint32_t(v.size());
    v.insert(v.end(), v_.begin(), v_.end());
    for (size_t g = 0; g < range_.size(); ++g) {
        Range r = range_[g];
        r.first = int(idx.size());
        for (uint32_t i : core_[g]) idx.push_back(base + i);
        r.core = int(core_[g].size());
        for (uint32_t i : fine_[g]) idx.push_back(base + i);
        r.count = r.core + int(fine_[g].size());
        ranges.push_back(r);
    }
}

}  // namespace trike::render::land
