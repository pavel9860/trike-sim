#include "render/terrain/textures.h"

#include <algorithm>
#include <cmath>
#include <vector>

#include "render/terrain/noise.h"
#include "render/terrain/parallel_for.h"

namespace trike::render::land {
namespace {

struct Canvas {
    int n;
    std::vector<float> lum, height, warm;  // luminance factor, height [0,1], red-green hue shift
    explicit Canvas(int size) : n(size), lum(size_t(size) * size_t(size), 1.0f), height(lum.size(), 0.0f), warm(lum.size(), 0.0f) {}
    size_t at(int x, int y) const { return size_t((y & (n - 1))) * size_t(n) + size_t(x & (n - 1)); }

    // Anti-aliased tapered stroke in texel units, wrapped; paints over what is lower than `h`.
    void stroke(float x0, float y0, float x1, float y1, float width, float l, float h, float w) {
        const float dx = x1 - x0, dy = y1 - y0;
        const int steps = int(std::max(std::fabs(dx), std::fabs(dy))) + 1;
        for (int i = 0; i <= steps; ++i) {
            const float t = float(i) / float(steps);
            const float px = x0 + dx * t, py = y0 + dy * t;
            const float r = std::max(width * (1.0f - 0.7f * t), 0.6f);
            const int ix = int(std::floor(px)), iy = int(std::floor(py));
            const int ir = int(r) + 1;
            for (int oy = -ir; oy <= ir; ++oy)
                for (int ox = -ir; ox <= ir; ++ox) {
                    const float ex = float(ix + ox) + 0.5f - px, ey = float(iy + oy) + 0.5f - py;
                    const float c = std::min(std::max(r - std::sqrt(ex * ex + ey * ey) + 0.3f, 0.0f), 1.0f);
                    if (c <= 0.0f) continue;
                    const size_t k = at(ix + ox, iy + oy);
                    if (height[k] > h + 0.05f) continue;
                    const float tip = l * (0.75f + 0.5f * t);
                    lum[k] += (tip - lum[k]) * c;
                    height[k] += (h - height[k]) * c;
                    warm[k] += (w - warm[k]) * c;
                }
        }
    }
    // Ellipse blob (leaf, pebble), domed.
    void blob(float cx, float cy, float a, float b, float ang, float l, float h, float w, float dome) {
        const float c = std::cos(ang), s = std::sin(ang);
        const int r = int(std::max(a, b)) + 1;
        const int ix = int(cx), iy = int(cy);
        for (int oy = -r; oy <= r; ++oy)
            for (int ox = -r; ox <= r; ++ox) {
                const float ex = float(ix + ox) + 0.5f - cx, ey = float(iy + oy) + 0.5f - cy;
                const float u = (ex * c + ey * s) / a, v = (-ex * s + ey * c) / b;
                const float d = u * u + v * v;
                if (d >= 1.0f) continue;
                const size_t k = at(ix + ox, iy + oy);
                const float hh = h + dome * (1.0f - d);
                if (height[k] > hh) continue;
                const float edge = std::min((1.0f - d) * 3.0f, 1.0f);
                const float shade = l * (1.0f + dome * (-0.8f * v - 0.4f * u));
                lum[k] += (shade - lum[k]) * edge;
                height[k] = hh;
                warm[k] += (w - warm[k]) * edge;
            }
    }
};

struct Rnd {
    uint32_t s, k = 0;
    float operator()() { return hashF(k++, 17u, s); }
};

void fillNoise(Canvas& c, int per, int oct, uint32_t seed, float amp, float hAmp, float warmAmp, float gain = 0.55f) {
    for (int y = 0; y < c.n; ++y)
        for (int x = 0; x < c.n; ++x) {
            const float u = (float(x) + 0.5f) / float(c.n), v = (float(y) + 0.5f) / float(c.n);
            const float f = tileFbm(u, v, per, oct, seed, gain) - 0.5f;
            const size_t k = c.at(x, y);
            c.lum[k] *= 1.0f + amp * f;
            c.height[k] += hAmp * (f + 0.5f);
            c.warm[k] += warmAmp * (tileFbm(u, v, per, 3, seed + 977u) - 0.5f);
        }
}

// Cellular (Worley) tiling distance: returns F2 - F1 and the id of the nearest cell.
float cracks(float u, float v, int per, uint32_t seed, float* id) {
    const float x = u * float(per), y = v * float(per);
    const int ix = int(std::floor(x)), iy = int(std::floor(y));
    float f1 = 9.0f, f2 = 9.0f;
    for (int j = -1; j <= 1; ++j)
        for (int i = -1; i <= 1; ++i) {
            const uint32_t cx = uint32_t(((ix + i) % per + per) % per), cy = uint32_t(((iy + j) % per + per) % per);
            const float px = float(ix + i) + hashF(cx, cy, seed), py = float(iy + j) + hashF(cx, cy, seed + 1u);
            const float d = std::sqrt((px - x) * (px - x) + (py - y) * (py - y));
            if (d < f1) {
                f2 = f1;
                f1 = d;
                *id = hashF(cx, cy, seed + 2u);
            } else if (d < f2) {
                f2 = d;
            }
        }
    return f2 - f1;
}

void paint(Canvas& c, int layer, uint32_t seed) {
    const float n = float(c.n), s = n / 512.0f;  // feature sizes are given for 512 texels
    const float area = s * s;
    (void)area;
    Rnd r{seed};
    switch (layer) {
        case kGrass: {
            fillNoise(c, 6, 5, seed, 0.55f, 0.25f, 0.9f);
            for (int i = 0; i < 9000; ++i) {
                const float x = r() * n, y = r() * n, ang = r() * 6.2831853f, len = (7.0f + 18.0f * r()) * s;
                const float l = 0.55f + 0.95f * r() * r() + 0.15f;
                const float w = r() < 0.12f ? 0.5f : (r() - 0.6f) * 0.3f;  // dry blades
                c.stroke(x, y, x + std::cos(ang) * len, y + std::sin(ang) * len, 1.7f * s, l, 0.3f + 0.6f * r(), w);
            }
            for (int i = 0; i < 260; ++i)  // small flowers and bare specks
                c.blob(r() * n, r() * n, 2.2f * s, 2.0f * s, r() * 3.0f, r() < 0.3f ? 2.1f : 0.6f, 0.95f, r() * 0.4f, 0.1f);
            break;
        }
        case kCrop: {
            fillNoise(c, 8, 4, seed, 0.4f, 0.15f, 0.5f);
            const int rows = 14;  // furrows along x
            for (int y = 0; y < c.n; ++y)
                for (int x = 0; x < c.n; ++x) {
                    const float u = float(x) / n, v = float(y) / n;
                    const float wob = (tileNoise(u * 8.0f, v * 8.0f, 8, seed + 5u) - 0.5f) * 0.25f;
                    const float ph = std::cos(6.2831853f * (v * float(rows) + wob));
                    const size_t k = c.at(x, y);
                    c.lum[k] *= 0.78f + 0.36f * ph;
                    c.height[k] = 0.25f + 0.25f * ph;
                }
            for (int i = 0; i < 6500; ++i) {
                const int row = int(r() * float(rows));
                const float x = r() * n, y = (float(row) + (r() - 0.5f) * 0.42f) * n / float(rows);
                const float ang = r() * 6.2831853f, len = (5.0f + 9.0f * r()) * s;
                c.stroke(x, y, x + std::cos(ang) * len, y + std::sin(ang) * len, 2.0f * s, 0.8f + 0.8f * r(), 0.5f + 0.4f * r(), (r() - 0.5f) * 0.4f);
            }
            break;
        }
        case kDirt: {
            fillNoise(c, 5, 6, seed, 0.7f, 0.35f, 0.5f, 0.6f);
            for (int i = 0; i < 1400; ++i) {
                const float big = r() < 0.04f ? 2.5f : 1.0f;
                const float a = (2.0f + 5.0f * r() * r()) * s * big;
                c.blob(r() * n, r() * n, a, a * (0.6f + 0.4f * r()), r() * 3.14f, 0.8f + 0.7f * r(), 0.35f + 0.3f * r(), (r() - 0.5f) * 0.3f, 0.3f);
            }
            break;
        }
        case kRock: {
            fillNoise(c, 4, 6, seed, 0.6f, 0.2f, 0.3f, 0.6f);
            for (int y = 0; y < c.n; ++y)
                for (int x = 0; x < c.n; ++x) {
                    const float u = float(x) / n, v = float(y) / n;
                    const float wu = u + 0.06f * (tileFbm(u, v, 4, 3, seed + 7u) - 0.5f);
                    const float wv = v + 0.06f * (tileFbm(u, v, 4, 3, seed + 8u) - 0.5f);
                    float id = 0.0f, id2 = 0.0f;
                    const float f = cracks(wu, wv, 5, seed + 3u, &id);
                    const float g = cracks(wu, wv, 17, seed + 4u, &id2);
                    const size_t k = c.at(x, y);
                    const float crack = std::min(f * 9.0f, 1.0f), fine = std::min(g * 7.0f, 1.0f);
                    c.lum[k] *= (0.5f + 0.5f * crack) * (0.8f + 0.2f * fine) * (0.8f + 0.4f * id);
                    c.height[k] = 0.15f + 0.55f * crack * (0.5f + 0.5f * id) + 0.2f * fine;
                }
            break;
        }
        case kSand: {
            fillNoise(c, 32, 3, seed, 0.35f, 0.2f, 0.15f, 0.7f);
            for (int y = 0; y < c.n; ++y)
                for (int x = 0; x < c.n; ++x) {
                    const float u = float(x) / n, v = float(y) / n;
                    const float ph = std::sin(6.2831853f * (9.0f * v + 2.0f * u) + 5.0f * tileFbm(u, v, 4, 3, seed + 9u));
                    const size_t k = c.at(x, y);
                    c.lum[k] *= 1.0f + 0.09f * ph;
                    c.height[k] += 0.15f * ph;
                }
            for (int i = 0; i < 400; ++i)
                c.blob(r() * n, r() * n, 2.0f * s, 1.6f * s, r() * 3.0f, 0.6f + 0.9f * r(), 0.6f, 0.0f, 0.3f);
            break;
        }
        case kForestFloor: {
            fillNoise(c, 5, 5, seed, 0.7f, 0.2f, 0.4f);
            for (int i = 0; i < 2600; ++i) {
                const float a = (4.0f + 7.0f * r()) * s;
                c.blob(r() * n, r() * n, a, a * 0.55f, r() * 3.14159f, 0.5f + 1.1f * r() * r(), 0.2f + 0.6f * r(), (r() - 0.35f) * 0.7f, 0.25f);
            }
            for (int i = 0; i < 90; ++i) {
                const float x = r() * n, y = r() * n, ang = r() * 6.28f, len = (20.0f + 50.0f * r()) * s;
                c.stroke(x, y, x + std::cos(ang) * len, y + std::sin(ang) * len, 2.0f * s, 0.55f, 0.85f, 0.2f);
            }
            break;
        }
        case kSnow:
            fillNoise(c, 4, 5, seed, 0.14f, 0.5f, 0.0f);
            break;
        default: {  // gravel / hard surfaces
            fillNoise(c, 8, 4, seed, 0.3f, 0.2f, 0.1f);
            for (int i = 0; i < 5200; ++i) {
                const float a = (1.6f + 2.6f * r()) * s;
                c.blob(r() * n, r() * n, a, a * (0.7f + 0.3f * r()), r() * 3.14f, 0.7f + 0.65f * r(), 0.4f + 0.3f * r(), (r() - 0.5f) * 0.15f, 0.2f);
            }
            break;
        }
    }
}

uint8_t byteOf(float v) { return uint8_t(std::min(std::max(v * 255.0f + 0.5f, 0.0f), 255.0f)); }

}  // namespace

bool buildDetailArray(gl::Texture& t, int size, uint64_t seed, float anisotropy) {
    if (!t.create2DArray(GL_RGBA8, size, size, kDetailLayers, 0)) return false;
    const size_t layerBytes = size_t(size) * size_t(size) * 4;
    std::vector<uint8_t> all(layerBytes * kDetailLayers);
    parallelFor(kDetailLayers, [&](int layer) {
        uint8_t* px = all.data() + layerBytes * size_t(layer);
        Canvas c(size);
        paint(c, layer, uint32_t(seed) * 31u + uint32_t(layer) * 1009u + 5u);
        double sum = 0.0, lo = 1e9, hi = -1e9;
        for (size_t i = 0; i < c.lum.size(); ++i) {
            sum += double(c.lum[i]);
            lo = std::min(lo, double(c.height[i]));
            hi = std::max(hi, double(c.height[i]));
        }
        const float mean = float(sum / double(c.lum.size()));
        const float hScale = hi > lo ? float(1.0 / (hi - lo)) : 0.0f;
        for (size_t i = 0; i < c.lum.size(); ++i) {
            const float l = 0.5f * c.lum[i] / mean;
            const float w = 0.12f * c.warm[i];
            px[4 * i] = byteOf(l * (1.0f + w));
            px[4 * i + 1] = byteOf(l);
            px[4 * i + 2] = byteOf(l * (1.0f - 0.8f * w));
            px[4 * i + 3] = byteOf((c.height[i] - float(lo)) * hScale);
        }
    });
    t.upload3D(0, 0, 0, 0, size, size, kDetailLayers, GL_RGBA, GL_UNSIGNED_BYTE, all.data());
    t.generateMips();
    t.setWrap(GL_REPEAT, GL_REPEAT);
    t.setFilter(GL_LINEAR_MIPMAP_LINEAR, GL_LINEAR);
    if (anisotropy > 1.0f) t.setAnisotropy(anisotropy);
    return true;
}

bool buildNoiseTexture(gl::Texture& t, uint64_t seed) {
    constexpr int n = 256;
    if (!t.create2D(GL_RGBA8, n, n, 0)) return false;
    std::vector<uint8_t> px(n * n * 4);
    parallelFor(n, [&](int y) {
        for (int x = 0; x < n; ++x)
            for (int ch = 0; ch < 4; ++ch) {
                const float u = (float(x) + 0.5f) / n, v = (float(y) + 0.5f) / n;
                const float f = tileFbm(u, v, 8, 4, uint32_t(seed) + uint32_t(ch) * 7919u, 0.55f);
                px[size_t((y * n + x) * 4 + ch)] = byteOf(0.5f + (f - 0.5f) * 1.9f);
            }
    });
    t.upload2D(0, 0, 0, n, n, GL_RGBA, GL_UNSIGNED_BYTE, px.data());
    t.generateMips();
    t.setWrap(GL_REPEAT, GL_REPEAT);
    t.setFilter(GL_LINEAR_MIPMAP_LINEAR, GL_LINEAR);
    return true;
}

bool buildWaterNormal(gl::Texture& t, uint64_t seed) {
    constexpr int n = 256;
    if (!t.create2D(GL_RGBA8, n, n, 0)) return false;
    std::vector<float> h(n * n);
    parallelFor(n, [&](int y) {
        for (int x = 0; x < n; ++x) {
            const float u = (float(x) + 0.5f) / n, v = (float(y) + 0.5f) / n;
            const float wu = u + 0.08f * (tileFbm(u, v, 4, 3, uint32_t(seed) + 3u) - 0.5f);
            // Sharpened crests.
            float s = 0.0f, a = 1.0f;
            int per = 6;
            for (int o = 0; o < 4; ++o) {
                const float f = tileNoise(wu * float(per), v * float(per), per, uint32_t(seed) + 11u + uint32_t(o));
                s += a * (1.0f - std::fabs(2.0f * f - 1.0f));
                a *= 0.55f;
                per *= 2;
            }
            h[size_t(y * n + x)] = s;
        }
    });
    std::vector<uint8_t> px(n * n * 4);
    parallelFor(n, [&](int y) {
        for (int x = 0; x < n; ++x) {
            const float dx = h[size_t(y * n + ((x + 1) & (n - 1)))] - h[size_t(y * n + ((x + n - 1) & (n - 1)))];
            const float dy = h[size_t(((y + 1) & (n - 1)) * n + x)] - h[size_t(((y + n - 1) & (n - 1)) * n + x)];
            const float u = (float(x) + 0.5f) / n, v = (float(y) + 0.5f) / n;
            uint8_t* p = &px[size_t((y * n + x) * 4)];
            p[0] = byteOf(0.5f + 1.6f * dx);
            p[1] = byteOf(0.5f + 1.6f * dy);
            p[2] = byteOf(0.5f + 1.8f * (tileFbm(u, v, 16, 3, uint32_t(seed) + 41u) - 0.5f));
            p[3] = byteOf(0.6f + 0.8f * (tileFbm(u, v, 4, 3, uint32_t(seed) + 43u) - 0.5f));
        }
    });
    t.upload2D(0, 0, 0, n, n, GL_RGBA, GL_UNSIGNED_BYTE, px.data());
    t.generateMips();
    t.setWrap(GL_REPEAT, GL_REPEAT);
    t.setFilter(GL_LINEAR_MIPMAP_LINEAR, GL_LINEAR);
    return true;
}

}  // namespace trike::render::land
