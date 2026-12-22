// Ocean (camera-centred polar grid), rivers (ribbons along the world polylines) and lakes (flat cells).
#pragma once
#include <cstdint>
#include <vector>

#include "render/terrain/cdlod.h"
#include "render/terrain/ranges.h"
#include "render/terrain/scene_common.h"

namespace trike::render {

struct WaterStats {
    long long triangles = 0;
};

struct InlandVertex {
    float u, v, level;  // domain texels, water surface [m MSL]
    float fe, fn;       // surface drift [m/s]
    float side, rapid;  // -1..1 across a river (0 on lakes); 0..1 white water on steep reaches
};

// Rivers and lakes as one indexed mesh, binned into world tiles (CPU only, deterministic).
struct InlandMesh {
    std::vector<InlandVertex> verts;
    std::vector<uint32_t> indices;
    std::vector<land::Range> ranges;
    // Per river, per segment: 1 = drawn as ribbon, 2 = both ends inside a lake sheet, 3 = sea (both ends at level 0).
    std::vector<std::vector<uint8_t>> segments;
    // Per river, per vertex: drawn water level (lowered onto the bed where the reach is too steep for a level sheet).
    std::vector<std::vector<float>> levels;
};
InlandMesh buildInlandMesh(const World& w, const TerrainData& d);
// Extra height [m] by which distant inland water is pulled towards the eye so that the coarse terrain LODs do not
// swallow it (mirrors the vertex shader).
float waterDepthLift(float distance);

class WaterFeature final : public IRenderFeature {
public:
    const char* name() const override { return "water"; }
    uint32_t passMask() const override { return passBit(Pass::Transparent); }
    void draw(const FrameContext& ctx) override;

    bool build(const World& w, const TerrainData& d, const SceneQuality& q, const land::Shared* shared,
               std::string* log);
    void setWind(float east, float north) {
        windE_ = east;
        windN_ = north;
    }
    float windEast() const { return windE_; }
    float windNorth() const { return windN_; }
    const WaterStats& stats() const { return stats_; }
    int drawsLastFrame() const { return draws_; }
    void beginFrame() {
        stats_.triangles = 0;
        draws_ = 0;
    }

private:
    const land::Shared* shared_ = nullptr;
    gl::Program inland_, ocean_;
    gl::Texture normal_;
    gl::VertexArray inlandVao_, oceanVao_;
    gl::Buffer inlandVbo_, inlandIbo_, oceanVbo_, oceanIbo_;
    std::vector<land::Range> ranges_;
    int oceanIndices_ = 0;
    float windE_ = 3.0f, windN_ = 0.0f;
    WaterStats stats_;
    int draws_ = 0;
};

}  // namespace trike::render
