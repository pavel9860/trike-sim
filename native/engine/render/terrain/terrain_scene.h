// The landscape: owns the terrain, roads, structures, vegetation, water and sun shadow map and registers them with
// the renderer.
//
//   setShadowHook(hook);                                 // optional, before init (clouds + aircraft shadows)
//   init(renderer, world, SceneQuality::preset(q), seed, &log);   // after renderer.init; registers the features
//   each frame: renderer.beginFrame(cam, params); clouds.prepare(); prepare(renderer, cam, params);
//               renderer.endFrame(fbo);      water().setWind(east, north) whenever the wind changes
// Context loss: renderer.onContextLost(), renderer.init(), then init() again.
#pragma once
#include <memory>
#include <string>
#include <vector>

#include "render/terrain/shadow_map.h"
#include "render/terrain/structures.h"
#include "render/terrain/terrain_feature.h"
#include "render/terrain/vegetation.h"
#include "render/terrain/water.h"

namespace trike::render {

struct SceneStats {
    int draws = 0;        // scene-pass draw calls of the landscape
    int shadowDraws = 0;  // draw calls into the shadow map (all casters)
    double prepareMs = 0.0;
};

class TerrainScene {
public:
    // Further off-screen work to run at the end of prepare().
    class PrepareHook {
    public:
        virtual ~PrepareHook() = default;
        virtual void prepare(Renderer& r, const Camera& cam, const FrameParams& params) = 0;
    };

    TerrainScene();
    ~TerrainScene();
    TerrainScene(const TerrainScene&) = delete;
    TerrainScene& operator=(const TerrainScene&) = delete;

    bool init(Renderer& r, const World& w, const SceneQuality& q, uint64_t seed, std::string* log);
    // Unregisters from the renderer and frees everything (only needed if the renderer outlives the scene).
    void release(Renderer& r);
    // Between beginFrame and endFrame: node selection, tree lists, shadow map, hooks.
    void prepare(Renderer& r, const Camera& cam, const FrameParams& params);

    // Provider of `float sceneShadow(vec3)` for every landscape surface (may be null). Call before init().
    void setShadowHook(ISceneShadow* s) { hook_ = s; }
    // Centre of the shadow map [NED]; without it a point ahead of the camera is used.
    void setShadowFocus(const Vec3& ned) {
        focus_ = ned;
        haveFocus_ = true;
    }
    void addPrepareHook(PrepareHook* h) { hooks_.push_back(h); }

    const TerrainFeature& terrain() const;
    const VegetationFeature& vegetation() const;
    WaterFeature& water();  // setWind(east, north) [m/s] drives the waves and the grass sway
    const WaterFeature& water() const;
    const ShadowMap& shadow() const;
    const SceneStats& stats() const;

private:
    struct Impl;
    std::unique_ptr<Impl> d_;
    ISceneShadow* hook_ = nullptr;
    std::vector<PrepareHook*> hooks_;
    Renderer* renderer_ = nullptr;
    Vec3 focus_{};
    bool haveFocus_ = false;
    mutable SceneStats stats_;
};

}  // namespace trike::render
