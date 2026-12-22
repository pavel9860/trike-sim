// The deterministic procedural world: terrain, rivers, villages, buildings, trees and the home airfield.
#pragma once
#include <cstdint>
#include <memory>
#include <vector>

#include "world/heightfield.h"

namespace trike {

struct WorldConfig {
    uint64_t seed{1};
    int threads{1};                       // results do not depend on it
    double windFromRad{4.71238898038469};  // prevailing wind, orients the runway (270 deg)
    bool pavedRunway{false};
    double riverAreaKm2{1.5};             // drainage area at which a river starts
};

struct GenStats {
    double msTotal{0}, msNoise{0}, msErosion{0}, msHydro{0}, msLandcover{0}, msObjects{0};
    size_t peakBytes{0};                  // estimate of peak transient memory
    double minHeight{0}, maxHeight{0};
};

struct RiverVertex {
    float n, e;       // [m]
    float level;      // water surface [m MSL], non-increasing downstream
    float areaKm2;    // drainage area
    float width;      // water surface width [m]
};
struct River {
    std::vector<RiverVertex> v;  // head first, mouth or junction last; spacing < 1.5 grid cells
    int32_t joinsRiver{-1};      // index of the river it flows into, -1 = the sea
};

enum class BuildingType : uint8_t { House, Barn, Church, Hangar };  // building shader `type`
struct Building {
    float n, e;                  // centre [m]
    float baseH;                 // ground floor height [m MSL]
    float heading;               // long axis from North [rad]
    float length, width, height; // [m], height = ridge
    uint32_t village;            // index into villages(), kNoVillage for airfield buildings
    BuildingType type;
    uint8_t reserved[3]{0, 0, 0};  // explicit padding (the cache hashes raw bytes)
};
constexpr uint32_t kNoVillage = 0xffffffffu;

struct Village {
    double n, e;
    int32_t firstBuilding, buildingCount;
};

// Road centreline (max ~12 m vertex spacing).
struct RoadVertex { float n, e; };
struct Road {
    std::vector<RoadVertex> v;
    float width;   // [m]
    uint8_t kind;  // 0 dirt, 1 asphalt, 2 village street
};
struct Bridge {
    float n, e;                  // deck centre [m]
    float heading;               // deck axis from North [rad]
    float length, width, deckH;  // [m], deckH = deck surface MSL
};
// Natural lake with a level surface; radius is that of the equal-area circle.
struct Lake { float n, e, level, radius; };

// Airfield furniture. `length` is the segment length for fences, else the footprint length along `heading`.
enum class PropType : uint8_t { Fence, RunwayLight, EdgeMarker, Windsock, ParkedTrike, ParkedAircraft, Car, FuelStation, Tower, Clubhouse, Bench };
struct Prop {
    float n, e, baseH, heading, length;
    PropType type;
    uint8_t variant;
    uint8_t reserved[2]{0, 0};  // explicit padding (the cache hashes raw bytes)
};

enum class TreeSpecies : uint8_t { Broadleaf, Conifer, Cypress, Poplar, Olive };
constexpr int kTreeSpeciesCount = 5;
// Packed 8 bytes; the first three fields are the tree shader's uvec3.
struct TreeInstance {
    uint16_t n, e;    // 0.5 m quanta from the grid origin
    uint16_t z;       // ground height in World::hMin()/hScale() units
    uint8_t species;  // TreeSpecies
    uint8_t height;   // 0.25 m quanta
};

struct MacroShape;  // analytic large-scale landscape (macro_shape.h)

class World {
public:
    static World generate(const WorldConfig& cfg, GenStats* stats = nullptr);

    const WorldConfig& config() const { return cfg_; }
    const Heightfield& terrain() const { return terrain_; }
    const Airfield& airfield() const { return terrain_.af_; }
    const std::vector<River>& rivers() const { return rivers_; }
    const std::vector<Village>& villages() const { return villages_; }
    const std::vector<Building>& buildings() const { return buildings_; }  // village by village, then airfield
    const std::vector<TreeInstance>& trees() const { return trees_; }      // sorted by 320 m tile (row-major, north first)
    const std::vector<Road>& roads() const { return roads_; }
    const std::vector<Bridge>& bridges() const { return bridges_; }
    const std::vector<Lake>& lakes() const { return lakes_; }
    const std::vector<Prop>& props() const { return props_; }
    const std::vector<float>& flowAreaKm2() const { return areaKm2_; }     // per sample
    const std::vector<int32_t>& receivers() const { return receivers_; }   // per sample downstream neighbour

    double treeN(const TreeInstance& t) const { return terrain_.g_.n0 + 0.5 * t.n; }
    double treeE(const TreeInstance& t) const { return terrain_.g_.e0 + 0.5 * t.e; }
    static double treeHeight(const TreeInstance& t) { return 0.25 * t.height; }

    // Height quantisation shared with the render export: h = hMin + q * hScale.
    float hMin() const { return hMin_; }
    float hScale() const { return hScale_; }
    // Distant landscape outside the play grid (continuous with its border); inside it returns the terrain height.
    double outerHeight(double n, double e) const;

    uint64_t checksum() const { return checksum_; }
    size_t memoryBytes() const;
    // Binary cache with checksum; load fails on a corrupt file or a different configuration.
    bool save(const char* path) const;
    static bool load(const char* path, const WorldConfig& cfg, World* out);

private:
    friend struct WorldBuilder;
    friend struct WorldIo;

    WorldConfig cfg_;
    Heightfield terrain_;
    std::vector<River> rivers_;
    std::vector<Village> villages_;
    std::vector<Building> buildings_;
    std::vector<TreeInstance> trees_;
    std::vector<Road> roads_;
    std::vector<Bridge> bridges_;
    std::vector<Lake> lakes_;
    std::vector<Prop> props_;
    std::vector<float> areaKm2_;
    std::vector<int32_t> receivers_;
    std::shared_ptr<const MacroShape> macro_;
    float hMin_{0}, hScale_{1};
    uint64_t checksum_{0};
};

}  // namespace trike
