// CDLOD terrain: height / normal / landcover / albedo textures built from the world, the procedural ground detail
// array, the baked sun-visibility (self-shadow) texture and the terrain draw.
#pragma once
#include <array>
#include <memory>
#include <vector>

#include "render/terrain/cdlod.h"
#include "render/terrain/scene_common.h"

namespace trike::render {

struct TerrainStats {
    int nodes = 0;
    long long triangles = 0;
    double selectMs = 0.0, submitMs = 0.0, sunVisMs = 0.0;
};

class TerrainFeature final : public IRenderFeature {
public:
    const char* name() const override { return "terrain"; }
    uint32_t passMask() const override { return passBit(Pass::Opaque); }
    void draw(const FrameContext& ctx) override;

    bool build(Renderer& r, const World& w, const SceneQuality& q, uint64_t seed, land::Shared* shared,
               std::string* log);
    // Selects the nodes for the camera and advances the amortised sun-visibility refresh.
    void prepare(const Camera& cam, const Vec3f& sunDir);

    const TerrainData& data() const { return data_; }
    const CdlodTree& tree() const { return tree_; }
    const TerrainStats& stats() const { return stats_; }
    GLuint landcoverTexture() const { return landcover_.id(); }
    GLuint macroTexture() const { return macro_.id(); }
    int drawsLastFrame() const { return draws_; }

private:
    bool buildTextures(const World& w, const SceneQuality& q, std::string* log);
    bool buildGrid(int dim);
    void startSunVis(const Vec3f& sunDir);
    void stepSunVis(int lines);

    TerrainData data_;
    CdlodTree tree_;
    std::unique_ptr<CdlodSelection> sel_ = std::make_unique<CdlodSelection>();
    std::vector<float> instances_;
    land::Shared* shared_ = nullptr;
    gl::Texture height_, outerHeight_, sunVis_[2], landcover_, normal_, outerNormal_, macro_, outerAlbedo_, detail_,
        noise_;
    gl::Program program_;
    gl::VertexArray vao_[2];
    gl::Buffer grid_[2], index_[2], instanceVbo_;
    int indexCount_[2] = {0, 0}, instanceCount_[2] = {0, 0};
    TerrainStats stats_;
    int draws_ = 0;
    float detailFade_ = 600.0f;

    // Sun visibility line sweep (play area): heights, result and sweep state.
    std::vector<float> sunH_;
    std::vector<uint8_t> sunOut_;
    std::vector<float> horizon_, horizonPrev_;
    Vec3f sunBaked_{0, 0, 0}, sunTarget_{0, 0, 0};
    int sweepLine_ = -1, uploadRow_ = -1, front_ = 0;
};

}  // namespace trike::render
