#include "render/clouds/weather_map.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace trike::render::clouds {
namespace {

float step01(float a, float b, float x) {
    const float t = std::min(std::max((x - a) / (b - a), 0.0f), 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

// A cloud is a central dome plus 2..6 smaller domes merged around it, spread more along one axis. Offset + radius
// stays below 1.1 so the footprint matches the given radius.
constexpr int kMinTurrets = 2, kMaxTurrets = 6;

uint32_t mix32(uint32_t h) {
    h ^= h >> 16;
    h *= 0x7feb352du;
    h ^= h >> 15;
    h *= 0x846ca68bu;
    return h ^ (h >> 16);
}

}  // namespace

float WeatherMap::coverageProfile(float x) { return 1.0f - step01(0.05f, 1.0f, x); }
float WeatherMap::domeProfile(float x) { return x >= 1.0f ? 0.0f : std::sqrt(1.0f - 0.9f * x * x); }

void WeatherMap::configure(int size, float texelM) {
    size_ = size;
    texel_ = texelM;
    rg_.assign(static_cast<size_t>(size) * static_cast<size_t>(size) * 2, 0);
}

void WeatherMap::stamp(float tx, float tz, float radius, float top, float cover) {
    // Small clouds keep at least a 1.5 texel radius so that they do not alias away in the far map.
    const float r = std::max(radius, 1.5f);
    const int x0 = std::max(0, static_cast<int>(std::ceil(tx - r))), x1 = std::min(size_ - 1, static_cast<int>(tx + r));
    const int z0 = std::max(0, static_cast<int>(std::ceil(tz - r))), z1 = std::min(size_ - 1, static_cast<int>(tz + r));
    const float inv = 1.0f / r;
    for (int z = z0; z <= z1; ++z) {
        uint8_t* row = &rg_[static_cast<size_t>(z) * static_cast<size_t>(size_) * 2];
        const float dz = static_cast<float>(z) - tz;
        for (int x = x0; x <= x1; ++x) {
            const float dx = static_cast<float>(x) - tx;
            const float d = std::sqrt(dx * dx + dz * dz) * inv;
            if (d >= 1.0f) continue;
            const uint8_t c = static_cast<uint8_t>(coverageProfile(d) * cover * 255.0f + 0.5f);
            const uint8_t h = static_cast<uint8_t>(domeProfile(d) * top * 255.0f + 0.5f);
            row[x * 2] = std::max(row[x * 2], c);
            row[x * 2 + 1] = std::max(row[x * 2 + 1], h);
        }
    }
}

void WeatherMap::build(const CumulusCloud* clouds, size_t count, double layerDepthM, double centreX, double centreZ,
                       double periodM, double radiusScale, double heightScale) {
    cx_ = centreX;
    cz_ = centreZ;
    if (size_ <= 0) return;
    std::memset(rg_.data(), 0, rg_.size());
    const double ext = extent(), texel = static_cast<double>(texel_);
    const double x0 = centreX - 0.5 * ext, z0 = centreZ - 0.5 * ext;
    const double invDepth = 1.0 / std::max(layerDepthM, 1.0);
    for (size_t i = 0; i < count; ++i) {
        const CumulusCloud& c = clouds[i];
        const double radius = c.radius * radiusScale;
        if (radius <= 1.0) continue;
        const float top = static_cast<float>(std::min((c.topMsl - c.baseMsl) * heightScale * invDepth, 1.0));
        if (top <= 0.0f) continue;
        // A forming cloud is thin and patchy before it has any depth: fade its coverage in.
        const float cover =
            static_cast<float>(std::min((c.topMsl - c.baseMsl) * heightScale / 160.0, 1.0));
        // Nearest periodic image relative to the map centre, then every image that overlaps the map.
        const double px = c.posNed.y - periodM * std::floor((c.posNed.y - centreX) / periodM + 0.5);
        const double pz = -c.posNed.x - periodM * std::floor((-c.posNed.x - centreZ) / periodM + 0.5);
        const double reach = 0.5 * ext + 1.1 * radius;
        const int n = static_cast<int>(reach / periodM + 0.5);
        // The layout is a property of the thermal (its lifetime is constant while it lives).
        uint32_t seed = mix32(static_cast<uint32_t>(static_cast<int64_t>(c.lifetime * 4096.0)));
        const int turrets = kMinTurrets + static_cast<int>(seed % (kMaxTurrets - kMinTurrets + 1));
        const float axis = static_cast<float>((seed >> 8) & 255u) * (3.14159265f / 255.0f);
        float ox[kMaxTurrets], oz[kMaxTurrets], rad[kMaxTurrets], h[kMaxTurrets];
        for (int k = 0; k < turrets; ++k) {
            seed = mix32(seed + 0x9e3779b9u);
            auto unit = [&](int shift) { return static_cast<float>((seed >> shift) & 255u) / 255.0f; };
            // Alternate ends of the long axis, with scatter.
            const float ang = axis + (k % 2 ? 3.14159265f : 0.0f) + (unit(0) - 0.5f) * 2.0f;
            const float off = 0.30f + 0.40f * unit(8);
            ox[k] = off * std::cos(ang);
            oz[k] = off * std::sin(ang);
            rad[k] = 0.32f + std::min(0.28f * unit(16), 1.08f - 0.32f - off);
            h[k] = 0.35f + 0.60f * unit(24);
        }
        const float tr = static_cast<float>(radius / texel);
        for (int a = -n; a <= n; ++a)
            for (int b = -n; b <= n; ++b) {
                const double ix = px + a * periodM, iz = pz + b * periodM;
                if (std::fabs(ix - centreX) > reach || std::fabs(iz - centreZ) > reach) continue;
                const float tx = static_cast<float>((ix - x0) / texel - 0.5),
                            tz = static_cast<float>((iz - z0) / texel - 0.5);
                stamp(tx, tz, 0.80f * tr, top, cover);
                if (tr < 2.5f) continue;  // turrets are sub-texel
                for (int k = 0; k < turrets; ++k)
                    stamp(tx + tr * ox[k], tz + tr * oz[k], tr * rad[k], top * h[k], cover);
            }
    }
}

float WeatherMap::sample(double x, double z, int channel) const {
    if (size_ <= 0) return 0.0f;
    const double texel = static_cast<double>(texel_);
    const double u = (x - (cx_ - 0.5 * extent())) / texel - 0.5, v = (z - (cz_ - 0.5 * extent())) / texel - 0.5;
    if (u < 0.0 || v < 0.0 || u > size_ - 1 || v > size_ - 1) return 0.0f;
    const int i = std::min(static_cast<int>(u), size_ - 2), j = std::min(static_cast<int>(v), size_ - 2);
    const float fu = static_cast<float>(u - i), fv = static_cast<float>(v - j);
    auto at = [&](int a, int b) {
        return static_cast<float>(rg_[(static_cast<size_t>(b) * static_cast<size_t>(size_) + static_cast<size_t>(a)) * 2 +
                                      static_cast<size_t>(channel)]);
    };
    const float lo = at(i, j) + (at(i + 1, j) - at(i, j)) * fu;
    const float hi = at(i, j + 1) + (at(i + 1, j + 1) - at(i, j + 1)) * fu;
    return (lo + (hi - lo) * fv) / 255.0f;
}

}  // namespace trike::render::clouds
