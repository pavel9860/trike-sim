// Seeded 2D simplex noise (Perlin 2001, after Gustavson's public-domain description) with fractal combinators.
// Uses only IEEE basic operations and floor: bit-identical across platforms.
#pragma once
#include <cstdint>

namespace trike {

class Noise2D {
public:
    explicit Noise2D(uint64_t seed = 0);
    // Gradient noise, approximately in [-1, 1].
    double simplex(double x, double y) const;
    // Normalised fractal sum, rotated between octaves to hide lattice directions; in [-1, 1].
    double fbm(double x, double y, int octaves, double lacunarity = 2.0, double gain = 0.5) const;
    // Ridged multifractal (Musgrave): sum gain^i * (offset - |n|)^2 weighted by the previous octave; >= 0.
    double ridged(double x, double y, int octaves, double lacunarity, double gain, double offset,
                  double weightGain) const;
    // fbm of a domain warped by a low-octave fbm vector field of amplitude `warp` (input units).
    double warpedFbm(double x, double y, int octaves, double warp) const;

private:
    uint8_t perm_[512];
};

}  // namespace trike
