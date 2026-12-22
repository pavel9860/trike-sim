#include "render/terrain/terrain_scene.h"

#include <chrono>
#include <cmath>

namespace trike::render {

struct TerrainScene::Impl {
    SceneQuality q;
    land::Shared shared;
    ShadowMap shadow;
    TerrainFeature terrain;
    RibbonFeature ribbons;
    StructuresFeature structures;
    VegetationFeature vegetation;
    WaterFeature water;
};

TerrainScene::TerrainScene() : d_(std::make_unique<Impl>()) {}
TerrainScene::~TerrainScene() = default;

void TerrainScene::release(Renderer& r) {
    if (renderer_ == &r) {
        for (IRenderFeature* f : {static_cast<IRenderFeature*>(&d_->terrain), static_cast<IRenderFeature*>(&d_->ribbons),
                                  static_cast<IRenderFeature*>(&d_->structures),
                                  static_cast<IRenderFeature*>(&d_->vegetation),
                                  static_cast<IRenderFeature*>(&d_->vegetation.late()),
                                  static_cast<IRenderFeature*>(&d_->water)})
            r.removeFeature(f);
        r.removeShadowCaster(&d_->structures);
        r.removeShadowCaster(&d_->vegetation);
    }
    renderer_ = nullptr;
    d_ = std::make_unique<Impl>();
}

bool TerrainScene::init(Renderer& r, const World& w, const SceneQuality& q, uint64_t seed, std::string* log) {
    release(r);
    Impl& d = *d_;
    d.q = q;
    d.shared.logDepth = r.quality().depth == DepthMode::Logarithmic;
    d.shared.hook = hook_;
    if (!d.shadow.init(q.shadowSize, q.shadowRadius, q.shadowTaps, log)) return false;
    d.shared.shadow = d.shadow.texture().id();
    if (!d.terrain.build(r, w, q, seed, &d.shared, log)) return false;
    if (!d.ribbons.build(w, d.terrain.data(), &d.shared, log)) return false;
    if (!d.structures.build(w, d.terrain.data(), &d.shared, log)) return false;
    if (!d.vegetation.build(r, w, q, &d.shared, d.terrain.landcoverTexture(), d.terrain.macroTexture(), log))
        return false;
    if (!d.water.build(w, d.terrain.data(), q, &d.shared, log)) return false;
    r.state().invalidate();
    // Registration order is draw order: near occluders first so that early depth testing spares the terrain shader,
    // then the terrain, what lies on it, the alpha-tested impostors and grass, and the water last.
    for (IRenderFeature* f : {static_cast<IRenderFeature*>(&d.structures), static_cast<IRenderFeature*>(&d.vegetation),
                              static_cast<IRenderFeature*>(&d.terrain), static_cast<IRenderFeature*>(&d.ribbons),
                              static_cast<IRenderFeature*>(&d.vegetation.late()),
                              static_cast<IRenderFeature*>(&d.water)})
        if (!r.addFeature(f, log)) return false;
    r.addShadowCaster(&d.structures);
    r.addShadowCaster(&d.vegetation);
    renderer_ = &r;
    return gl::check("terrain scene init");
}

void TerrainScene::prepare(Renderer& r, const Camera& camera, const FrameParams& params) {
    const auto t0 = std::chrono::steady_clock::now();
    Impl& d = *d_;
    const Camera& cam = r.camera();  // the renderer's copy carries the active depth mode
    (void)camera;
    const TerrainData& data = d.terrain.data();
    const TerrainDomain& dom = data.domain();
    const Vec3 p = cam.positionNed();
    const double u = dom.uOf(p.y), v = dom.vOf(p.x);
    d.shared.camU = u;
    d.shared.camV = v;
    d.shared.camDom[0] = float(std::floor(u));
    d.shared.camDom[1] = float(std::floor(v));
    d.shared.camDom[2] = float(u - std::floor(u));
    d.shared.camDom[3] = float(v - std::floor(v));
    d.shared.camH = float(-p.z);
    const float agl = float(-p.z) - std::max(data.height(float(u), float(v)), 0.0f);

    d.shared.shadowParams[2] = 0.0f;
    d.terrain.prepare(cam, params.sunDir);
    d.water.beginFrame();
    d.structures.beginFrame();
    d.ribbons.beginFrame();

    Vec3 focus = focus_;
    if (!haveFocus_) {
        const Vec3f f = cam.forward();
        const double fl = std::sqrt(double(f.x) * double(f.x) + double(f.z) * double(f.z)) + 1e-6;
        const double ahead = 0.65 * double(d.q.shadowRadius);
        const double fn = p.x - double(f.z) / fl * ahead, fe = p.y + double(f.x) / fl * ahead;
        focus = {fn, fe, -double(data.height(float(dom.uOf(fe)), float(dom.vOf(fn))))};
    }
    d.vegetation.prepare(cam, params.timeSec, cam.relative(focus), d.water.windEast(), -d.water.windNorth(), agl);
    if (!debugOptions().skips("shadow")) d.shadow.render(r, cam, normalize(params.sunDir), focus);
    d.shared.shadowMatrix = d.shadow.matrix();
    d.shadow.params(d.shared.shadowParams);
    for (PrepareHook* h : hooks_) h->prepare(r, cam, params);
    stats_.prepareMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

const TerrainFeature& TerrainScene::terrain() const { return d_->terrain; }
const VegetationFeature& TerrainScene::vegetation() const { return d_->vegetation; }
WaterFeature& TerrainScene::water() { return d_->water; }
const WaterFeature& TerrainScene::water() const { return d_->water; }
const ShadowMap& TerrainScene::shadow() const { return d_->shadow; }

const SceneStats& TerrainScene::stats() const {
    stats_.draws = d_->terrain.drawsLastFrame() + d_->ribbons.drawsLastFrame() + d_->structures.drawsLastFrame() +
                   d_->vegetation.drawsLastFrame() + d_->water.drawsLastFrame();
    stats_.shadowDraws = d_->shadow.lastDraws();
    return stats_;
}

}  // namespace trike::render
