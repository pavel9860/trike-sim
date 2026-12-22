// Trees (instanced near meshes, hemi-octahedral impostors baked at start-up, tile culling and density LOD) and the
// 3D grass around a low camera. Extra render-only trees thicken the forests of the world.
#pragma once
#include <vector>

#include "render/terrain/scene_common.h"
#include "render/terrain/tree_meshes.h"
#include "world/world.h"

namespace trike::render {

struct VegetationStats {
    int meshTrees = 0, impostors = 0, shadowTrees = 0, visibleCells = 0;
    double gatherMs = 0.0, submitMs = 0.0, bakeMs = 0.0;
};

class VegetationFeature final : public IRenderFeature, public IShadowCaster {
public:
    // Impostors and grass: drawn after the other opaque features (discard).
    class Late final : public IRenderFeature {
    public:
        explicit Late(VegetationFeature& v) : v_(v) {}
        const char* name() const override { return "vegetation_impostors"; }
        uint32_t passMask() const override { return passBit(Pass::Opaque); }
        void draw(const FrameContext& ctx) override { v_.drawLate(ctx); }

    private:
        VegetationFeature& v_;
    };

    VegetationFeature() : late_(*this) {}
    const char* name() const override { return "vegetation"; }
    uint32_t passMask() const override { return passBit(Pass::Opaque); }
    void draw(const FrameContext& ctx) override;
    void drawShadow(const ShadowContext& ctx) override;
    Late& late() { return late_; }

    bool build(Renderer& r, const World& w, const SceneQuality& q, const land::Shared* shared, GLuint landcover,
               GLuint macro, std::string* log);
    // Gathers the visible trees; shadowFocus (camera-relative) selects the shadow casters.
    // agl: camera height above the ground [m] (grass is drawn only near it).
    void prepare(const Camera& cam, float timeSec, const Vec3f& shadowFocus, float windEast, float windSouth,
                 float agl);

    size_t treeCount() const { return trees_.size(); }
    bool alphaToCoverage() const { return a2c_; }
    const VegetationStats& stats() const { return stats_; }
    int drawsLastFrame() const { return draws_; }

private:
    struct Tile {
        uint32_t first = 0, count = 0;
        float lo = 1e9f, hi = -1e9f;
    };
    struct Visible {
        float dist;
        uint32_t tile;
    };
    static constexpr int kMeshCap = 1536;       // per species
    static constexpr int kShadowCap = 1024;     // per species

    void collectTrees(const World& w, float extraPerSample);
    bool bake(std::string* log);
    void drawLate(const FrameContext& ctx);
    void setTreeUniforms(const gl::Program& p) const;
    void drawMeshList(Renderer& r, const gl::Buffer& vbo, const gl::VertexArray& vao, const int* count, int cap,
                      const land::TreeRange* ranges);

    Late late_;
    SceneQuality q_;
    const land::Shared* shared_ = nullptr;
    GLuint landcover_ = 0, macro_ = 0;
    std::vector<TreeInstance> trees_;
    std::vector<Tile> tiles_;
    std::vector<Visible> visible_;
    std::vector<TreeInstance> meshList_, shadowList_, impostorList_;
    int meshCount_[kTreeSpeciesCount] = {}, shadowCount_[kTreeSpeciesCount] = {};
    int impostorCount_ = 0, impostorCap_ = 0;
    double originN_ = 0.0, originE_ = 0.0;
    float hMin_ = 0.0f, hScale_ = 1.0f;

    land::TreeMeshes meshes_;
    gl::Buffer meshVbo_, meshIbo_, meshInst_, shadowInst_, impInst_, quad_, tuftVbo_;
    gl::VertexArray meshVao_, shadowVao_, impVao_, tuftVao_;
    gl::Program mesh_, meshShadow_, impostor_, grass_;
    gl::Texture atlas_, atlasNormal_;
    int tuftVertices_ = 0, grassSide_ = 0;
    float grassSpacing_ = 0.55f;
    bool grassOn_ = false;
    float grassUniform_[4] = {}, runway_[4] = {}, runwayCentre_[2] = {}, wind_[2] = {};
    float time_ = 0.0f, groundAgl_ = 1e9f;
    bool a2c_ = false;
    VegetationStats stats_;
    int draws_ = 0;
};

}  // namespace trike::render
