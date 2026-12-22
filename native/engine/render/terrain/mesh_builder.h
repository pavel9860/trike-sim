// Builds the static geometry of buildings, bridges and props. Coordinates are absolute render axes relative to the
// home airfield origin (x east, y up MSL, z south). Faces are oriented by an outward hint, so callers never care
// about winding.
#pragma once
#include <cstdint>
#include <vector>

#include "render/terrain/ranges.h"

namespace trike::render::land {

enum class Mat : uint8_t { Plain, Wall, Tiles, Metal, Lamp, Glass, Planks, Stone };

struct ObjVertex {
    float x, y, z;
    int8_t nx, ny, nz, nw;
    uint8_t r, g, b, mat;  // rgb = sqrt(linear albedo)
    float u, v;
};
static_assert(sizeof(ObjVertex) == 28, "object vertex layout");

struct Colour {
    float r, g, b;
};
inline Colour scaled(const Colour& c, float s) { return {c.r * s, c.g * s, c.b * s}; }

// Local frame of an object: origin, unit long axis `a` and right axis `b` (both horizontal).
struct Frame3 {
    Vec3f o, a, b;
    Vec3f at(float along, float up, float side) const { return o + a * along + Vec3f{0.0f, up, 0.0f} + b * side; }
    Vec3f dir(float along, float up, float side) const { return a * along + Vec3f{0.0f, up, 0.0f} + b * side; }
};
inline Frame3 frameAt(double n, double e, double h, double heading) {
    const float s = float(std::sin(heading)), c = float(std::cos(heading));
    return {{float(e), float(h), float(-n)}, {s, 0.0f, -c}, {c, 0.0f, s}};
}

class MeshBuilder {
public:
    explicit MeshBuilder(int groups) : core_(size_t(groups)), fine_(size_t(groups)), range_(size_t(groups)) {}
    void begin(int group, bool detail) {
        group_ = group;
        detail_ = detail;
    }
    // Triangle / quad (p0..p3 in order round the face); uv per corner.
    void tri(const Vec3f p[3], const Vec3f& out, const Colour& c, Mat m, const float uv[6] = nullptr);
    void quad(const Vec3f& p0, const Vec3f& p1, const Vec3f& p2, const Vec3f& p3, const Vec3f& out, const Colour& c,
              Mat m, float u0 = 0, float v0 = 0, float u1 = 1, float v1 = 1);
    // Box centred at (along, up, side) of f with full sizes; faces: all but the bottom unless `bottom`.
    void box(const Frame3& f, float along, float up, float side, float la, float lu, float ls, const Colour& c,
             Mat m = Mat::Plain, bool bottom = false);
    void cylinder(const Frame3& f, float along, float up, float side, float radius, float height, int sides,
                  const Colour& c, Mat m = Mat::Plain, bool axisSide = false);

    // Concatenates per group: core indices, then detail indices.
    void finish(std::vector<ObjVertex>& v, std::vector<uint32_t>& idx, std::vector<Range>& ranges);

private:
    uint32_t add(const Vec3f& p, const Vec3f& n, const Colour& c, Mat m, float u, float v);
    std::vector<ObjVertex> v_;
    std::vector<std::vector<uint32_t>> core_, fine_;
    std::vector<Range> range_;
    int group_ = 0;
    bool detail_ = false;
};

// One item of World::props() into the current group (fences, lights, markers, cars, fuel station, tower, clubhouse,
// benches). Windsocks and parked aircraft are drawn by the aircraft module.
}  // namespace trike::render::land
namespace trike {
struct Prop;
}
namespace trike::render::land {
void buildProp(const trike::Prop& p, MeshBuilder& m);

}  // namespace trike::render::land
