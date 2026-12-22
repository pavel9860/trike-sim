// Internal state shared by the world generation stages (not part of the public API).
#pragma once
#include <chrono>
#include <cmath>
#include <cstdint>
#include <vector>

#include "core/math.h"
#include "world/hydrology.h"
#include "world/macro_shape.h"
#include "world/detmath.h"
#include "world/world.h"

namespace trike {

constexpr int kWorldSize = 1025;
constexpr double kWorldDx = 20.0;
constexpr double kWorldN0 = -10240.0, kWorldE0 = -6800.0;

// Stateless hash of (seed, a, b) used for all per-item random choices.
inline uint32_t hash32(uint64_t seed, uint32_t a, uint32_t b = 0) {
    uint64_t x = seed * 0x9e3779b97f4a7c15ULL + a * 0xbf58476d1ce4e5b9ULL + b * 0x94d049bb133111ebULL;
    x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ULL;
    x = (x ^ (x >> 27)) * 0x94d049bb133111ebULL;
    return static_cast<uint32_t>(x ^ (x >> 31));
}
inline double hash01(uint64_t seed, uint32_t a, uint32_t b = 0) { return hash32(seed, a, b) * (1.0 / 4294967296.0); }

// Euclidean length from IEEE operations only (std::hypot is not correctly rounded on every libm).
inline double len2(double a, double b) { return std::sqrt(a * a + b * b); }

// Checksum of the serialized world (cache.cpp).
uint64_t WorldIoChecksum(World& w);

// Chamfer distance in cells (capped at 255) to the set samples of `mask`.
std::vector<uint8_t> cellDistance(const std::vector<uint8_t>& mask, int size);

struct WorldBuilder {
    World& w;
    Heightfield& t;
    const MacroShape& macro;
    const uint64_t seed;
    const int threads;
    const int n = kWorldSize;

    std::vector<float>& h;          // = t.h_
    std::vector<uint8_t> sea;       // outlet samples connected to the western sea
    std::vector<uint8_t> riverDist; // cells to the nearest channel
    std::vector<uint8_t> urban;
    std::vector<uint32_t> parcel;   // field id per sample
    std::vector<Road> streets;      // village streets, before smoothing
    std::vector<int32_t> lakeSites; // sample index of each dug basin
    std::vector<uint8_t> lakeId;    // lake index + 1 per sample, 0 = none
    std::vector<float> lakeBed;     // terrain before the flood
    size_t peakBytes{0};

    double north(int r) const { return kWorldN0 + r * kWorldDx; }
    double east(int c) const { return kWorldE0 + c * kWorldDx; }
    size_t idx(int r, int c) const { return static_cast<size_t>(r) * static_cast<size_t>(n) + static_cast<size_t>(c); }
    // Nearest sample to a position, clamped to the grid.
    size_t sampleAt(double pn, double pe) const { return t.nearest(pn, pe); }
    // Gradient magnitude by central differences.
    float slopeAt(int r, int c) const;

    // Stages, in order.
    void buildTerrain(GenStats& st);   // macro shape, erosion, detail, airfield pad, flow routing
    void buildRivers();
    void buildVillages();              // sites, pads, streets, buildings, airfield sheds
    void buildRoads();
    void placeProps();
    void buildLandcover();
    void placeTrees();
    void finish();                     // quantisation range and checksum

    // Lake steps: basins before routing, masks after the flood, beds and water after the rivers.
    void digLakes(const std::vector<float>& coarseZ, const hydro::FlowGraph& flow, int coarseSize);
    void findLakes(const std::vector<float>& bed);
    void fillLakes();
    // Road helpers.
    void addRoad(std::vector<RoadVertex> line, float width, uint8_t kind, int smoothPasses);
    void gradeRoads(size_t first);
    void buildBridges();
    void clearRoadsOfBuildings();

    // Signed distance outside the airfield pad (hangars included), 0 inside.
    double padDistance(double pn, double pe) const;
    void flattenPad(double blend);
    void softenPadSurroundings();
};

}  // namespace trike
