// Flow disturbed by the terrain (ridge lift, lee sink, rotor turbulence) and by obstacles (building and tree-row
// wakes). Both are continuous in space, deterministic and exactly neutral on flat ground / without obstacles.
#pragma once
#include <array>
#include <vector>

#include "core/math.h"
#include "world/terrain.h"

namespace trike {

struct Obstacle {
    double n{0}, e{0};           // centre [m]
    double width{0}, height{0};  // horizontal extent (diameter) and height above ground [m]
};

struct FlowDisturbance {
    double updraft{0.0};     // up positive [m/s]
    double turbulence{0.0};  // added fraction of turbulence intensity
};

class TerrainFlow {
public:
    void init(const ITerrain* terrain);
    // wind = horizontal mean wind at the point, zMsl/agl its height. Not thread safe (node cache).
    FlowDisturbance at(double n, double e, double zMsl, double agl, const Vec3& wind) const;

private:
    struct Node {
        long i{0}, j{0};
        double h{0}, gn{0}, ge{0};  // height and gradient smoothed over +- one cell
        bool valid{false};
    };
    struct Smooth {
        double h, gn, ge;
    };
    const Node& node(long i, long j) const;
    Smooth smooth(double n, double e) const;

    const ITerrain* terrain_{nullptr};
    mutable std::array<Node, 256> cache_{};
};

class ObstacleWakes {
public:
    // Builds the lookup grid (allocates).
    void set(const std::vector<Obstacle>& obstacles);
    bool empty() const { return obs_.empty(); }
    // Fraction (0..0.8) of the horizontal wind removed at the point.
    double deficit(double n, double e, double agl, const Vec3& wind) const;

private:
    std::vector<Obstacle> obs_;
    std::vector<int> start_, item_;  // cell -> obstacles whose wake can reach it
    double n0_{0}, e0_{0}, cell_{64.0};
    int nn_{0}, ne_{0};
};

}  // namespace trike
