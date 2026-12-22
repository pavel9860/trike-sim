#include "render/clouds/cloud_noise.h"

#include <algorithm>
#include <cmath>
#include <cstddef>

#include "world/parallel.h"

namespace trike::render::clouds {
namespace {

inline uint32_t hash3(int x, int y, int z, uint32_t seed) {
    uint32_t h = seed ^ (static_cast<uint32_t>(x) * 0x8da6b343u) ^ (static_cast<uint32_t>(y) * 0xd8163841u) ^
                 (static_cast<uint32_t>(z) * 0xcb1ab31fu);
    h ^= h >> 16;
    h *= 0x7feb352du;
    h ^= h >> 15;
    h *= 0x846ca68bu;
    return h ^ (h >> 16);
}
inline int wrapi(int i, int period) {
    const int m = i % period;
    return m < 0 ? m + period : m;
}
inline float fade(float t) { return t * t * t * (t * (t * 6.0f - 15.0f) + 10.0f); }
inline float lerpf(float a, float b, float t) { return a + (b - a) * t; }
inline float clamp01(float v) { return std::min(std::max(v, 0.0f), 1.0f); }
inline float grad(uint32_t h, float x, float y, float z) {
    const uint32_t g = h & 15u;
    const float u = g < 8u ? x : y;
    const float v = g < 4u ? y : (g == 12u || g == 14u ? x : z);
    return ((g & 1u) ? -u : u) + ((g & 2u) ? -v : v);
}

// Feature points of one periodic lattice, precomputed so that the search only does arithmetic.
struct Cells {
    int n = 0;
    std::vector<float> p;  // xyz per cell
    Cells(int cells, uint32_t seed) : n(cells), p(static_cast<size_t>(cells) * static_cast<size_t>(cells * cells) * 3) {
        size_t i = 0;
        for (int z = 0; z < n; ++z)
            for (int y = 0; y < n; ++y)
                for (int x = 0; x < n; ++x) {
                    const uint32_t h = hash3(x, y, z, seed);
                    p[i++] = static_cast<float>(h & 1023u) / 1023.0f;
                    p[i++] = static_cast<float>((h >> 10) & 1023u) / 1023.0f;
                    p[i++] = static_cast<float>((h >> 20) & 1023u) / 1023.0f;
                }
    }
    // x, y, z in cell units, in [0, n).
    float nearest(float x, float y, float z) const {
        const int ix = static_cast<int>(x), iy = static_cast<int>(y), iz = static_cast<int>(z);
        float best = 3.0f;
        for (int dz = -1; dz <= 1; ++dz) {
            const int cz = wrapi(iz + dz, n);
            for (int dy = -1; dy <= 1; ++dy) {
                const int cy = wrapi(iy + dy, n);
                const size_t row = (static_cast<size_t>(cz) * static_cast<size_t>(n) + static_cast<size_t>(cy)) *
                                   static_cast<size_t>(n);
                for (int dx = -1; dx <= 1; ++dx) {
                    int cx = ix + dx;
                    cx = cx < 0 ? cx + n : (cx >= n ? cx - n : cx);
                    const float* q = &p[(row + static_cast<size_t>(cx)) * 3];
                    const float ex = static_cast<float>(ix + dx) + q[0] - x;
                    const float ey = static_cast<float>(iy + dy) + q[1] - y;
                    const float ez = static_cast<float>(iz + dz) + q[2] - z;
                    best = std::min(best, ex * ex + ey * ey + ez * ez);
                }
            }
        }
        return std::min(std::sqrt(best), 1.0f);
    }
};

uint8_t toByte(float v) { return static_cast<uint8_t>(clamp01(v) * 255.0f + 0.5f); }

}  // namespace

float perlinTileable(float x, float y, float z, int period, uint32_t seed) {
    const float fx = std::floor(x), fy = std::floor(y), fz = std::floor(z);
    const int x0 = wrapi(static_cast<int>(fx), period), y0 = wrapi(static_cast<int>(fy), period),
              z0 = wrapi(static_cast<int>(fz), period);
    const int x1 = wrapi(x0 + 1, period), y1 = wrapi(y0 + 1, period), z1 = wrapi(z0 + 1, period);
    const float tx = x - fx, ty = y - fy, tz = z - fz;
    const float u = fade(tx), v = fade(ty), w = fade(tz);
    const float a = lerpf(grad(hash3(x0, y0, z0, seed), tx, ty, tz), grad(hash3(x1, y0, z0, seed), tx - 1, ty, tz), u);
    const float b = lerpf(grad(hash3(x0, y1, z0, seed), tx, ty - 1, tz),
                          grad(hash3(x1, y1, z0, seed), tx - 1, ty - 1, tz), u);
    const float c = lerpf(grad(hash3(x0, y0, z1, seed), tx, ty, tz - 1),
                          grad(hash3(x1, y0, z1, seed), tx - 1, ty, tz - 1), u);
    const float d = lerpf(grad(hash3(x0, y1, z1, seed), tx, ty - 1, tz - 1),
                          grad(hash3(x1, y1, z1, seed), tx - 1, ty - 1, tz - 1), u);
    return lerpf(lerpf(a, b, v), lerpf(c, d, v), w);
}

float worleyTileable(float x, float y, float z, int period, uint32_t seed) {
    const float fx = std::floor(x), fy = std::floor(y), fz = std::floor(z);
    float best = 3.0f;
    for (int dz = -1; dz <= 1; ++dz)
        for (int dy = -1; dy <= 1; ++dy)
            for (int dx = -1; dx <= 1; ++dx) {
                const int cx = static_cast<int>(fx) + dx, cy = static_cast<int>(fy) + dy, cz = static_cast<int>(fz) + dz;
                const uint32_t h = hash3(wrapi(cx, period), wrapi(cy, period), wrapi(cz, period), seed);
                const float ex = static_cast<float>(cx) + static_cast<float>(h & 1023u) / 1023.0f - x;
                const float ey = static_cast<float>(cy) + static_cast<float>((h >> 10) & 1023u) / 1023.0f - y;
                const float ez = static_cast<float>(cz) + static_cast<float>((h >> 20) & 1023u) / 1023.0f - z;
                best = std::min(best, ex * ex + ey * ey + ez * ez);
            }
    return std::min(std::sqrt(best), 1.0f);
}

void generateCloudNoise(int size, int baseCells, uint32_t seed, std::vector<uint8_t>& rgba, int threads) {
    const size_t n = static_cast<size_t>(size);
    rgba.resize(n * n * n * 4);
    // Worley lattices at baseCells * {1, 2, 4, 8, 16, 32}, each evaluated once per voxel and shared by the channels.
    constexpr int kOct = 6;
    std::vector<Cells> cells;
    cells.reserve(kOct);
    for (int i = 0; i < kOct; ++i) {
        const int c = std::min(baseCells << i, std::max(baseCells, size / 2));  // at least 2 voxels per cell
        cells.emplace_back(c, seed + 17u * static_cast<uint32_t>(i + 1));
    }
    const float inv = 1.0f / static_cast<float>(size);
    parallelRows(threads, size * size, [&](int row) {
        const int z = row / size, y = row % size;
        uint8_t* out = &rgba[static_cast<size_t>(row) * n * 4];
        for (int x = 0; x < size; ++x) {
            const float u = (static_cast<float>(x) + 0.5f) * inv, v = (static_cast<float>(y) + 0.5f) * inv,
                        w = (static_cast<float>(z) + 0.5f) * inv;
            float billow[kOct];
            for (int i = 0; i < kOct; ++i) {
                const Cells& c = cells[static_cast<size_t>(i)];
                const float f = static_cast<float>(c.n);
                billow[i] = 1.0f - c.nearest(u * f, v * f, w * f);
            }
            float perlin = 0.0f, amp = 0.57f;
            for (int i = 0; i < 3; ++i) {
                const int p = baseCells << i;
                const float f = static_cast<float>(p);
                perlin += amp * perlinTileable(u * f, v * f, w * f, p, seed + static_cast<uint32_t>(i));
                amp *= 0.5f;
            }
            const float pf = clamp01(0.5f + 0.8f * perlin);
            auto fbm = [&](int i) { return billow[i] * 0.625f + billow[i + 1] * 0.25f + billow[i + 2] * 0.125f; };
            const float low = fbm(0);
            // Perlin dilated by Worley (Schneider & Vos 2015): connected billows rather than isolated spheres.
            const float pw = clamp01(low + pf * (1.0f - low) * 0.75f - 0.08f);
            // Stretched to use the whole 8-bit range (measured 1..99 % of the raw values).
            out[x * 4 + 0] = toByte((pw - 0.38f) * 2.4f);
            out[x * 4 + 1] = toByte((fbm(1) - 0.22f) * 1.85f);
            out[x * 4 + 2] = toByte((fbm(2) - 0.22f) * 1.85f);
            out[x * 4 + 3] = toByte((fbm(3) - 0.22f) * 1.85f);
        }
    });
}

}  // namespace trike::render::clouds
