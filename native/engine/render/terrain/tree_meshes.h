// Procedural low-poly tree and grass-tuft templates (unit height, y up), alpha-free geometry.
#pragma once
#include <cstdint>
#include <vector>

#include "world/world.h"

namespace trike::render::land {

struct TreeVertex {
    float x, y, z;
    float nx, ny, nz;
    float shade;  // baked occlusion multiplier
    float wood;   // 1 = trunk, 0 = foliage
};

struct TreeRange {
    int firstIndex = 0, indexCount = 0;
};

struct TreeMeshes {
    std::vector<TreeVertex> vertices;
    std::vector<uint16_t> indices;
    TreeRange full[kTreeSpeciesCount];    // near and impostor-bake mesh
    TreeRange shadow[kTreeSpeciesCount];  // cheaper shadow caster
};

TreeMeshes buildTreeMeshes();

}  // namespace trike::render::land
