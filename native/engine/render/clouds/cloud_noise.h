// Tileable 3D Perlin-Worley noise (Perlin 2002 gradient noise, Worley 1996 cellular noise; combination after
// Schneider & Vos 2015), generated on the CPU at start-up. Integer hashing: deterministic on every platform.
#pragma once
#include <cstdint>
#include <vector>

namespace trike::render::clouds {

// Gradient noise in about [-1, 1], periodic with `period` lattice units on every axis.
float perlinTileable(float x, float y, float z, int period, uint32_t seed);
// Distance to the nearest feature point (one per lattice cell), clamped to [0, 1]; periodic like perlinTileable.
float worleyTileable(float x, float y, float z, int period, uint32_t seed);

// size^3 RGBA8 volume, x fastest. R: Perlin-Worley base shape; G, B, A: inverted Worley fBm ("billows") starting
// at 2, 4 and 8 times baseCells cells per tile. Rows are computed independently on up to `threads` threads.
void generateCloudNoise(int size, int baseCells, uint32_t seed, std::vector<uint8_t>& rgba, int threads = 4);

}  // namespace trike::render::clouds
