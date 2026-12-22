// Static man-made objects: buildings, bridges and airfield props merged into one mesh (ranges per village), plus
// the terrain-draped road and runway ribbons.
#pragma once
#include <vector>

#include "render/terrain/cdlod.h"
#include "render/terrain/ranges.h"
#include "render/terrain/scene_common.h"

namespace trike::render {

class StructuresFeature final : public IRenderFeature, public IShadowCaster {
public:
    const char* name() const override { return "building"; }
    uint32_t passMask() const override { return passBit(Pass::Opaque); }
    void draw(const FrameContext& ctx) override;
    void drawShadow(const ShadowContext& ctx) override;

    bool build(const World& w, const TerrainData& d, const land::Shared* shared, std::string* log);
    int drawsLastFrame() const { return draws_; }
    void beginFrame() { draws_ = 0; }

private:
    void drawRange(Renderer& r, int first, int count);
    const land::Shared* shared_ = nullptr;
    gl::Program program_, shadow_;
    gl::VertexArray vao_;
    gl::Buffer vbo_, ibo_;
    std::vector<land::Range> buildings_, props_;
    int draws_ = 0;
};

// Roads and the runway surface, alpha blended over the terrain with soft edges. Must be drawn right after it.
class RibbonFeature final : public IRenderFeature {
public:
    const char* name() const override { return "ribbons"; }
    uint32_t passMask() const override { return passBit(Pass::Opaque); }
    void draw(const FrameContext& ctx) override;

    bool build(const World& w, const TerrainData& d, const land::Shared* shared, std::string* log);
    int drawsLastFrame() const { return draws_; }
    void beginFrame() { draws_ = 0; }

private:
    const land::Shared* shared_ = nullptr;
    gl::Program program_;
    gl::VertexArray vao_;
    gl::Buffer vbo_, ibo_;
    std::vector<land::Range> ranges_;
    float runwayHalf_ = 320.0f;
    int draws_ = 0;
};

}  // namespace trike::render
