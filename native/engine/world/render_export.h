// GPU-ready copies of the world terrain. Texel (u, v) = (east column, north row). Trees, buildings and rivers are
// read directly from World.
#pragma once
#include <cstdint>
#include <vector>

#include "world/world.h"

namespace trike {

struct RenderExport {
    int size{0};                      // play-area samples per side
    double n0{0}, e0{0}, dx{0};
    float hMin{0}, hScale{1};         // h = hMin + height16 * hScale
    std::vector<uint16_t> height16;   // size^2
    std::vector<int8_t> normalNE;     // 2 * size^2: North and East components of the unit normal * 127
    const std::vector<uint8_t>* landcover{nullptr};  // Surface values, owned by the World
    const std::vector<uint8_t>* tint{nullptr};       // parcel colour variation (128 = neutral), owned by the World
    // CDLOD min/max pyramid: level 0 has leafCells x leafCells cells per node; minMax[l] holds
    // {min, max} pairs for nodesPerSide[l]^2 nodes, row-major.
    int leafCells{0};
    std::vector<int> nodesPerSide;
    std::vector<std::vector<float>> minMax;
    // Far terrain: outerSize^2 heights covering domainCells grid cells, the play area offset by `pad` cells.
    int domainCells{4096}, pad{1536}, outerSize{257};
    std::vector<float> outerHeights;

    size_t memoryBytes() const;       // owned arrays only
};

// leafCells must divide size - 1 (else the pyramid stays empty).
RenderExport buildRenderExport(const World& w, int leafCells = 32);

}  // namespace trike
