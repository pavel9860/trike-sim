// Parked trikes, parked light aircraft and windsocks of the airfield (World::props()). Instanced, one draw per mesh
// (two for the trikes: near and far level of detail), culled beyond 1 km.
#pragma once
#include <array>
#include <vector>

#include "render/aircraft/trike_geometry.h"
#include "render/renderer.h"
#include "world/world.h"

namespace trike::render::clouds {
class CloudRenderer;
}

namespace trike::render::aircraft {

class PropRenderer final : public IRenderFeature, public IShadowCaster {
public:
    static constexpr float kCullDistance = 1000.0f;
    static constexpr float kNearDistance = 35.0f;  // parked trikes use the finer mesh inside this

    const char* name() const override { return "airfield_props"; }
    uint32_t passMask() const override { return passBit(Pass::Opaque); }
    bool init(Renderer& r, std::string* log) override;
    void draw(const FrameContext& ctx) override;
    void drawShadow(const ShadowContext& ctx) override;
    void onContextLost() override;

    void setClouds(clouds::CloudRenderer* c) { clouds_ = c; }
    void setProps(const std::vector<Prop>& props);  // copies the kinds drawn here (allocates; call on world load)
    void setWind(const Vec3& windNed) { wind_ = windNed; }  // velocity of the air at windsock height
    void update(double dt) { time_ += dt; }
    size_t lastVisible() const { return lastVisible_; }

private:
    enum Kind { kTrikeNear, kTrikeFar, kAircraft, kPole, kSock, kKinds };
    static constexpr size_t kMaxInstances = 16;
    struct Inst {
        float model[16];
        float variant;
    };
    struct Gpu {
        gl::VertexArray vao;
        gl::Buffer vbo, ibo, inst;
        uint32_t indexCount = 0;
        size_t n = 0;
        std::array<Inst, kMaxInstances> data{};
    };
    void create(Gpu& g, const Mesh& m, uint32_t indexCount);
    void gather(const Camera& cam, const Frustum& frustum);

    clouds::CloudRenderer* clouds_ = nullptr;
    std::vector<Prop> props_;
    Vec3 wind_{};
    double time_ = 0.0;
    std::array<Gpu, kKinds> gpu_;
    gl::Program surface_, shadow_;
    gl::Buffer noCloudUbo_;
    gl::Texture noCloudTex_, noShadowTex_;
    size_t lastVisible_ = 0;
};

}  // namespace trike::render::aircraft
