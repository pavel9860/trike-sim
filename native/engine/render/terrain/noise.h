// Small deterministic hash / tiling value noise used by the landscape asset generators.
#pragma once
#include <cmath>
#include <cstdint>

namespace trike::render::land {

inline uint32_t hashU(uint32_t x, uint32_t y, uint32_t s) {
    uint32_t h = x * 0x8da6b343u ^ y * 0xd8163841u ^ s * 0xcb1ab31fu;
    h ^= h >> 15;
    h *= 0x2c1b3c6du;
    h ^= h >> 12;
    h *= 0x297a2d39u;
    return h ^ (h >> 15);
}
inline float hashF(uint32_t x, uint32_t y, uint32_t s) { return float(hashU(x, y, s) >> 8) * (1.0f / 16777216.0f); }

// Value noise in [0, 1] periodic in x and y with period `per` lattice cells (per > 0).
inline float tileNoise(float x, float y, int per, uint32_t seed) {
    const float fx = std::floor(x), fy = std::floor(y);
    const float tx = x - fx, ty = y - fy;
    const int ix = int(fx), iy = int(fy);
    const auto wrap = [per](int i) { const int m = i % per; return uint32_t(m < 0 ? m + per : m); };
    const uint32_t x0 = wrap(ix), x1 = wrap(ix + 1), y0 = wrap(iy), y1 = wrap(iy + 1);
    const float sx = tx * tx * (3.0f - 2.0f * tx), sy = ty * ty * (3.0f - 2.0f * ty);
    const float a = hashF(x0, y0, seed) + (hashF(x1, y0, seed) - hashF(x0, y0, seed)) * sx;
    const float b = hashF(x0, y1, seed) + (hashF(x1, y1, seed) - hashF(x0, y1, seed)) * sx;
    return a + (b - a) * sy;
}
// Fractal sum over the unit square (u, v in [0, 1)), base lattice `per` cells; result in [0, 1].
inline float tileFbm(float u, float v, int per, int octaves, uint32_t seed, float gain = 0.5f) {
    float s = 0.0f, a = 1.0f, t = 0.0f;
    for (int o = 0; o < octaves; ++o) {
        s += a * tileNoise(u * float(per), v * float(per), per, seed + uint32_t(o) * 101u);
        t += a;
        a *= gain;
        per *= 2;
    }
    return s / t;
}

}  // namespace trike::render::land
