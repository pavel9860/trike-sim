// Sampled terrain with C1 bicubic (Catmull-Rom) interpolation. Row = north index, column = east index; sample (0,0)
// is the south-west corner. Also holds the per-sample landcover, water level and field-parcel tint.
#pragma once
#include <cstdint>
#include <vector>

#include "world/terrain.h"

namespace trike {

constexpr float kDry = -1.0e9f;  // water-level value of a dry sample

struct GridSpec {
    int size{0};           // samples per side
    double dx{20.0};       // spacing [m]
    double n0{0}, e0{0};   // position of sample (0, 0) [m]
    double extent() const { return (size - 1) * dx; }
};

// Runway rectangle; also the analytic surface override (the runway is narrower than the landcover grid).
struct Airfield {
    double n{0}, e{0};          // centre [m]
    double elevation{0};        // [m MSL]
    double heading{0};          // runway axis, [0, pi) from North [rad]
    double takeoffHeading{0};   // into-wind direction along the axis [rad]
    double length{640}, width{36};
    double axisN{1}, axisE{0};  // unit vector of `heading`
    bool paved{false};
    bool contains(double pn, double pe) const {
        const double al = (pn - n) * axisN + (pe - e) * axisE, ac = -(pn - n) * axisE + (pe - e) * axisN;
        return al <= 0.5 * length && al >= -0.5 * length && ac <= 0.5 * width && ac >= -0.5 * width;
    }
};

class Heightfield final : public ITerrain {
public:
    const GridSpec& grid() const { return g_; }
    const std::vector<float>& heights() const { return h_; }
    const std::vector<uint8_t>& landcover() const { return lc_; }  // Surface values
    const std::vector<float>& water() const { return water_; }     // water surface level or kDry
    const std::vector<uint8_t>& tint() const { return tint_; }     // field parcel colour variation
    float at(int r, int c) const { return h_[index(r, c)]; }
    size_t index(int r, int c) const { return static_cast<size_t>(r) * static_cast<size_t>(g_.size) + static_cast<size_t>(c); }

    double height(double n, double e) const override;
    // Height with analytic dh/dn and dh/de.
    double heightGrad(double n, double e, double* dn, double* de) const;
    TerrainSample sample(double n, double e) const override;
    Surface surface(double n, double e) const;
    // True if (n, e) lies on water; `level` (optional) receives the water surface height.
    bool waterSurface(double n, double e, double* level) const;
    double waterLevel() const override { return 0.0; }  // sea level

private:
    friend class World;
    friend struct WorldBuilder;
    friend struct WorldIo;
    size_t nearest(double n, double e) const;
    GridSpec g_;
    std::vector<float> h_, water_;
    std::vector<uint8_t> lc_, tint_;
    Airfield af_;
};

}  // namespace trike
