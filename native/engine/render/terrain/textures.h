// Procedurally generated tiling textures (CPU, generated once at start-up).
#pragma once
#include <cstdint>

#include "render/gl/objects.h"

namespace trike::render::land {

// Layers of the ground detail array (indexed by kLayer in the terrain shader).
enum DetailLayer { kGrass, kCrop, kDirt, kRock, kSand, kForestFloor, kSnow, kGravel, kDetailLayers };

// RGBA8 array: rgb = albedo modulation (mean 0.5, applied as 2 * rgb), a = height for blending.
bool buildDetailArray(gl::Texture& t, int size, uint64_t seed, float anisotropy);
// Tiling RGBA noise (four independent channels), 256^2, mipmapped, repeat.
bool buildNoiseTexture(gl::Texture& t, uint64_t seed);
// Water: rg = slope (0.5 = flat), b = foam noise, a = wave strength variation.
bool buildWaterNormal(gl::Texture& t, uint64_t seed);

}  // namespace trike::render::land
