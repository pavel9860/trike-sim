#include "core/noise.h"

#include <cmath>

#include "core/rng.h"

namespace trike {
namespace {
constexpr double kF2 = 0.36602540378443864676;  // (sqrt(3) - 1) / 2
constexpr double kG2 = 0.21132486540518711775;  // (3 - sqrt(3)) / 6
constexpr double kGx[12] = {1, -1, 1, -1, 1, -1, 1, -1, 0, 0, 0, 0};
constexpr double kGy[12] = {1, 1, -1, -1, 0, 0, 0, 0, 1, -1, 1, -1};
// Octave rotation (36.87 deg, exact 3-4-5 triangle).
constexpr double kRc = 0.8, kRs = 0.6;

inline double corner(double x, double y, int g) {
    double t = 0.5 - x * x - y * y;
    if (t <= 0.0) return 0.0;
    t *= t;
    return t * t * (kGx[g] * x + kGy[g] * y);
}
}  // namespace

Noise2D::Noise2D(uint64_t seed) {
    Rng rng(seed, 0x6e6f697365ULL);
    for (int i = 0; i < 256; ++i) perm_[i] = static_cast<uint8_t>(i);
    for (int i = 255; i > 0; --i) {
        const int j = static_cast<int>(rng.next() % static_cast<uint32_t>(i + 1));
        const uint8_t t = perm_[i];
        perm_[i] = perm_[j];
        perm_[j] = t;
    }
    for (int i = 0; i < 256; ++i) perm_[256 + i] = perm_[i];
}

double Noise2D::simplex(double x, double y) const {
    const double s = (x + y) * kF2;
    const double fi = std::floor(x + s), fj = std::floor(y + s);
    const double t = (fi + fj) * kG2;
    const double x0 = x - (fi - t), y0 = y - (fj - t);
    const int i1 = x0 > y0 ? 1 : 0, j1 = 1 - i1;
    const int i = static_cast<int>(static_cast<int64_t>(fi) & 255), j = static_cast<int>(static_cast<int64_t>(fj) & 255);
    const double x1 = x0 - i1 + kG2, y1 = y0 - j1 + kG2;
    const double x2 = x0 - 1.0 + 2.0 * kG2, y2 = y0 - 1.0 + 2.0 * kG2;
    return 70.0 * (corner(x0, y0, perm_[i + perm_[j]] % 12) + corner(x1, y1, perm_[i + i1 + perm_[j + j1]] % 12) +
                   corner(x2, y2, perm_[i + 1 + perm_[j + 1]] % 12));
}

double Noise2D::fbm(double x, double y, int octaves, double lacunarity, double gain) const {
    double sum = 0.0, amp = 1.0, norm = 0.0;
    for (int o = 0; o < octaves; ++o) {
        sum += amp * simplex(x, y);
        norm += amp;
        amp *= gain;
        const double rx = (kRc * x - kRs * y) * lacunarity + 17.31;
        y = (kRs * x + kRc * y) * lacunarity + 5.77;
        x = rx;
    }
    return norm > 0.0 ? sum / norm : 0.0;
}

double Noise2D::ridged(double x, double y, int octaves, double lacunarity, double gain, double offset,
                       double weightGain) const {
    double sum = 0.0, amp = 1.0, weight = 1.0;
    for (int o = 0; o < octaves; ++o) {
        double s = offset - std::fabs(simplex(x, y));
        s = s * s * weight;
        sum += amp * s;
        weight = s * weightGain;
        weight = weight < 0.0 ? 0.0 : (weight > 1.0 ? 1.0 : weight);
        amp *= gain;
        const double rx = (kRc * x - kRs * y) * lacunarity + 31.13;
        y = (kRs * x + kRc * y) * lacunarity + 11.9;
        x = rx;
    }
    return sum;
}

double Noise2D::warpedFbm(double x, double y, int octaves, double warp) const {
    const double wx = fbm(x + 3.1, y + 7.4, 3), wy = fbm(x - 8.2, y + 1.9, 3);
    return fbm(x + warp * wx, y + warp * wy, octaves);
}

}  // namespace trike
