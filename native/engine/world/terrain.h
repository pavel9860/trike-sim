// Terrain query interface used by the wind, thermal, flight and render layers.
#pragma once
#include <cstdint>

#include "core/math.h"

namespace trike {

// Values are stored in the landcover grid and index the detail layers of the terrain shader: keep the order.
enum class Surface : uint8_t { Water, Sand, Grass, Crop, Dirt, Asphalt, Forest, Rock, Urban, Snow };
constexpr int kSurfaceCount = 10;

struct TerrainSample {
    double h{0.0};                      // height MSL [m]
    Vec3 normal{0.0, 0.0, -1.0};        // unit surface normal, NED (up = -z)
    Surface surface{Surface::Grass};
};

// Positions are metres North / East of the home airfield; heights are metres above mean sea level.
struct ITerrain {
    virtual ~ITerrain() = default;
    virtual double height(double n, double e) const = 0;
    virtual TerrainSample sample(double n, double e) const = 0;
    virtual double waterLevel() const { return 0.0; }  // sea level
};

struct FlatTerrain final : ITerrain {
    explicit FlatTerrain(double h = 0.0, Surface s = Surface::Grass) : h_(h), s_(s) {}
    double height(double, double) const override { return h_; }
    TerrainSample sample(double, double) const override { return {h_, {0.0, 0.0, -1.0}, s_}; }
    double waterLevel() const override { return s_ == Surface::Water ? h_ : -1.0e9; }

private:
    double h_;
    Surface s_;
};

}  // namespace trike
