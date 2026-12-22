// Terrain height data over the extended domain (play grid + distant ring) and CDLOD quadtree selection
// (Strugar 2010, "Continuous distance-dependent level of detail for rendering heightmaps"). CPU only.
// Domain coordinates are texels of the play grid: u = east column, v = north row, the play area starts at `pad`.
#pragma once
#include <array>
#include <cstdint>
#include <vector>

#include "render/camera.h"
#include "world/render_export.h"

namespace trike::render {

struct TerrainDomain {
    int playCells = 1024, domainCells = 4096, pad = 1536, outerSize = 257;
    double n0 = 0.0, e0 = 0.0, dx = 20.0;  // position of play sample (0, 0) and texel spacing
    float outerStride() const { return float(domainCells) / float(outerSize - 1); }
    double uOf(double e) const { return pad + (e - e0) / dx; }
    double vOf(double n) const { return pad + (n - n0) / dx; }
    double eOf(double u) const { return e0 + (u - pad) * dx; }
    double nOf(double v) const { return n0 + (v - pad) * dx; }
};

class TerrainData {
public:
    void build(const World& w, int leafCells, uint64_t seed = 0);
    const TerrainDomain& domain() const { return dom_; }
    const RenderExport& exportData() const { return x_; }
    double buildMs() const { return buildMs_; }
    uint64_t seed() const { return seed_; }
    // Bilinear height [m MSL] at domain coordinates; the same arithmetic as the vertex shader (heightAt).
    float height(float u, float v) const;
    // Leaf (leafCells x leafCells) min/max pyramid over the whole domain: level 0 first.
    int levels() const { return int(minMax_.size()); }
    int leafCells() const { return leaf_; }
    void nodeMinMax(int level, int x, int y, float* lo, float* hi) const {
        const size_t i = 2 * (size_t(y) * size_t(dom_.domainCells / (leaf_ << level)) + size_t(x));
        *lo = minMax_[size_t(level)][i];
        *hi = minMax_[size_t(level)][i + 1];
    }

private:
    float inner(float qx, float qy) const;
    float outer(float u, float v) const;
    RenderExport x_;
    TerrainDomain dom_;
    int leaf_ = 16;
    uint64_t seed_ = 0;
    double buildMs_ = 0.0;
    std::vector<std::vector<float>> minMax_;
};

struct CdlodSettings {
    int leafCells = 16;    // texels per leaf node side
    int gridDim = 16;      // quads per node side (even)
    float lodRange0 = 900.0f;
    float morphRatio = 0.3f;  // last fraction of each LOD interval used for morphing
    bool enforceRangeCondition = true;
};

struct CdlodNode {
    float u0, v0, size, step;  // domain texels
    uint8_t level;
    bool half;                 // quadrant of a node drawn with half the grid (same step)
};

struct CdlodSelection {
    static constexpr int kMax = 1024;
    std::array<CdlodNode, kMax> nodes;
    int count = 0;
    bool overflow = false;
    long long triangles(int gridDim) const {
        long long t = 0;
        for (int i = 0; i < count; ++i) {
            const int g = nodes[size_t(i)].half ? gridDim / 2 : gridDim;
            t += 2LL * g * g;
        }
        return t;
    }
};

class CdlodTree {
public:
    void build(const TerrainData& d, const CdlodSettings& s);
    const CdlodSettings& settings() const { return s_; }
    int levels() const { return levels_; }
    float range(int k) const { return range_[size_t(k)]; }
    float morphStart(int k) const { return start_[size_t(k)]; }
    float morphEnd(int k) const { return end_[size_t(k)]; }
    float maxDiagonal(int k) const { return diag_[size_t(k)]; }
    // Camera in domain coordinates and metres MSL; frustum (camera-relative) may be null. Front-to-back order.
    void select(double camU, double camV, double camH, const Frustum* fr, CdlodSelection& out) const;
    // CPU replica of the terrain vertex shader: morphed position of grid vertex (i, j) of a node.
    void vertex(const TerrainData& d, const CdlodNode& n, int i, int j, double camU, double camV, double camH,
                float* u, float* v, float* h, float* morph) const;

private:
    struct Ctx {
        double u, v, h;
        const Frustum* fr;
        CdlodSelection* out;
    };
    bool selectNode(const Ctx& c, int level, int x, int y, bool root) const;
    bool visit(const Ctx& c, int level, int x, int y, float* dist2) const;
    static constexpr int kMaxLevels = 16;
    const TerrainData* data_ = nullptr;
    CdlodSettings s_;
    int levels_ = 0;
    std::array<float, kMaxLevels> range_{}, start_{}, end_{}, diag_{};
};

}  // namespace trike::render
