#include "sim/env/wind.h"

namespace trike {
namespace {
constexpr double kBlendHeight = 60.0;  // internal boundary layer: regional wind above [m] [low]
constexpr double kCell = 200.0;        // roughness grid spacing [m]
constexpr double kZ0Open = 0.03;
constexpr double kFreeDepth = 200.0;   // inversion layer thickness above zi [m] [low]
}  // namespace

double MeanWind::roughness(Surface s) {
    switch (s) {
        case Surface::Water: return 0.0002;
        case Surface::Sand: return 0.005;
        case Surface::Grass: return kZ0Open;
        case Surface::Crop: return 0.1;
        case Surface::Dirt: return 0.01;
        case Surface::Asphalt: return 0.01;
        case Surface::Forest: return 1.0;
        case Surface::Rock: return 0.05;
        case Surface::Urban: return 1.0;
        case Surface::Snow: return 0.001;
    }
    return kZ0Open;
}

void MeanWind::init(const MeanWindParams& p, const ITerrain* terrain) {
    p_ = p;
    terrain_ = terrain;
    top_ = std::fmax(0.1 * p.zi, kBlendHeight);  // surface layer ~ lowest tenth of the boundary layer
    refScale_ = p.u10 / std::log1p(10.0 / kZ0Open);
    cache_ = {};
}

double MeanWind::openSpeed(double z) const { return refScale_ * std::log1p(clamp(z, 0.0, top_) / kZ0Open); }

double MeanWind::nodeLnZ0(long i, long j) const {
    Node& c = cache_[static_cast<size_t>((i & 7) * 8 + (j & 7))];
    if (!c.valid || c.i != i || c.j != j) {
        const Surface s = terrain_->sample(static_cast<double>(i) * kCell, static_cast<double>(j) * kCell).surface;
        c = {i, j, std::log(roughness(s)), true};
    }
    return c.lnZ0;
}

Vec3 MeanWind::at(double n, double e, double agl) const {
    const double z = std::fmax(agl, 0.0);
    double speed;
    if (z >= kBlendHeight || terrain_ == nullptr) {
        speed = openSpeed(z);
    } else {
        const double fn = n / kCell, fe = e / kCell;
        const double in = std::floor(fn), ie = std::floor(fe);
        const long i = static_cast<long>(in), j = static_cast<long>(ie);
        const double a = fn - in, b = fe - ie;
        const double lnZ0 = lerp(lerp(nodeLnZ0(i, j), nodeLnZ0(i, j + 1), b),
                                 lerp(nodeLnZ0(i + 1, j), nodeLnZ0(i + 1, j + 1), b), a);
        const double z0 = std::exp(lnZ0);
        speed = openSpeed(kBlendHeight) * std::log1p(z / z0) / std::log1p(kBlendHeight / z0);
    }
    const double turn = p_.veerRad * clamp((z - 10.0) / std::fmax(p_.zi - 10.0, 1.0), 0.0, 1.0);
    const double from = p_.fromRad + turn;
    Vec3 v{-speed * std::cos(from), -speed * std::sin(from), 0.0};
    if (p_.freeSpeed >= 0.0 && z > p_.zi) {
        const Vec3 f{-p_.freeSpeed * std::cos(p_.freeFromRad), -p_.freeSpeed * std::sin(p_.freeFromRad), 0.0};
        v += (f - v) * smoothstep(p_.zi, p_.zi + kFreeDepth, z);
    }
    return v;
}

}  // namespace trike
