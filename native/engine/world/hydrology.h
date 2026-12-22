// Grid hydrology: priority-flood depression filling (Barnes et al. 2014), stochastic D8 flow routing (after
// Fairfield & Leymarie 1991), implicit stream-power erosion (Braun & Willett 2013) and a slope limiter.
#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>

namespace trike::hydro {

// D8 neighbour offsets; odd k are diagonals.
constexpr int kDr[8] = {0, 1, 1, 1, 0, -1, -1, -1};
constexpr int kDc[8] = {1, 1, 0, -1, -1, -1, 0, 1};

struct Grid {
    int w{0}, h{0};
    double dx{1.0};
    size_t count() const { return static_cast<size_t>(w) * static_cast<size_t>(h); }
};

struct FlowGraph {
    std::vector<int32_t> rcv;    // receiver cell (itself for outlets)
    std::vector<int32_t> stack;  // every receiver precedes its donors
    std::vector<float> area;     // drainage area [m^2]
    std::vector<float> dist;     // distance to the receiver [m]
};

// Raises depressions so that every non-outlet cell reachable from an outlet has a strictly lower neighbour.
// `jitter` randomises the gradient left on filled flats. Returns the number of raised cells.
size_t priorityFloodFill(const Grid& g, std::vector<float>& z, const std::vector<uint8_t>& outlet, float jitter,
                         uint64_t seed);
// Receivers (randomly weighted steepest descent), topological stack and drainage area. `scratch` is reused.
void computeFlow(const Grid& g, const std::vector<float>& z, const std::vector<uint8_t>& outlet, FlowGraph& f,
                 std::vector<int32_t>& scratch, uint64_t seed);
// Elevations in equilibrium with the slope-area law: S = min(ks A^-1/2, smax) + slopeBias along each link, plus a
// per-cell height step; cells below `seaLevel` keep their height.
void steadyState(const FlowGraph& f, std::vector<float>& z, const std::vector<uint8_t>& outlet,
                 const std::vector<float>& ks, const std::vector<float>& smax, const std::vector<float>& slopeBias,
                 const std::vector<float>& step, double seaLevel);
// One implicit step of dz/dt = -K A^0.5 S; kdt = K*dt, optionally scaled per cell.
void streamPowerStep(const FlowGraph& f, std::vector<float>& z, const std::vector<uint8_t>& outlet, double kdt,
                     const std::vector<float>* scale = nullptr);
// Lowers cells until z_i - z_neighbour <= maxSlope_i * distance (outlets untouched).
void talusLimit(const Grid& g, std::vector<float>& z, const std::vector<uint8_t>& outlet,
                const std::vector<float>& maxSlope, int iterations);

}  // namespace trike::hydro
