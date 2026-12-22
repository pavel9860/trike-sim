// Mean wind: log law ln(1 + z/z0) below the surface layer, roughness by landcover under an internal blending
// height, uniform mixed layer, veer through the boundary layer and an optional free-atmosphere wind above zi.
#pragma once
#include <array>

#include "core/math.h"
#include "world/terrain.h"

namespace trike {

struct MeanWindParams {
    double u10{0.0};          // speed at 10 m over open grass [m/s]
    double fromRad{0.0};      // direction the surface wind blows from, clockwise from North
    double zi{1401.0};        // boundary-layer depth [m]
    double veerRad{0.0};      // clockwise turning of the direction from 10 m to zi
    double freeSpeed{-1.0};   // wind above the boundary layer [m/s]; negative = same as the mixed layer
    double freeFromRad{0.0};  // its direction (used only when freeSpeed >= 0)
};

class MeanWind {
public:
    // Roughness length by surface [m] (Davenport-Wieringa classes, from memory) [low].
    static double roughness(Surface s);

    void init(const MeanWindParams& p, const ITerrain* terrain);
    // Wind velocity (NED, the direction of air motion) at height agl above the ground at (n, e).
    // Not thread safe (node cache).
    Vec3 at(double n, double e, double agl) const;
    // Speed over open grass at height z [m].
    double openSpeed(double z) const;
    const MeanWindParams& params() const { return p_; }

private:
    struct Node {
        long i{0}, j{0};
        double lnZ0{0.0};
        bool valid{false};
    };
    double nodeLnZ0(long i, long j) const;

    MeanWindParams p_{};
    const ITerrain* terrain_{nullptr};
    double top_{140.0}, refScale_{0.0};
    mutable std::array<Node, 64> cache_{};
};

}  // namespace trike
