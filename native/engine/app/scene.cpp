#include "app/scene.h"

#include <algorithm>
#include <cmath>
#include <string>

#include "app/resolution.h"
#include "app/sun.h"
#include "render/clouds/cloud_shaders.h"
#include "render/renderer.h"
#include "render/sky/atmosphere.h"
#include "render/terrain/terrain_scene.h"
#include "render/ui/scene_objects.h"

namespace trike::app {

using namespace trike::render;

namespace {

constexpr double kCloudListPeriodS = 1.0;
constexpr double kMinCameraHeight = 0.7;       // chase / orbit camera above the ground [m]
constexpr double kFovCockpit = 68.0 * kDeg, kFovExternal = 50.0 * kDeg;
constexpr double kCockpitPitch = -17.0 * kDeg; // resting view: horizon above the middle, instruments in sight

Quality toRender(QualityTier q) {
    return q == QualityTier::Low ? Quality::Low : (q == QualityTier::High ? Quality::High : Quality::Medium);
}

// Shadows of the cumulus layer and of the trike on every landscape surface.
class ShadowHook final : public ISceneShadow {
public:
    ShadowHook(ui::SceneObjects& o, const Camera& c)
        : objects_(o), camera_(c),
          glsl_(std::string(clouds::kCloudShadow) + aircraft::AircraftRenderer::shadowGlsl() +
                "float sceneShadow(vec3 p) { return cloudShadow(p) * trikeShadow(p); }\n") {}
    const char* glsl() const override { return glsl_.c_str(); }
    void setup(gl::Program& p) override {
        p.bindBlock("CloudShadow", clouds::kShadowUboBinding);
        p.sampler("uCloudShadowMap", clouds::kUnitShadow);
    }
    void apply(gl::StateCache& s, gl::Program& p) override {
        objects_.clouds().bindShadow(s);
        objects_.aircraft().bindShadowUniforms(p, camera_);
    }

private:
    ui::SceneObjects& objects_;
    const Camera& camera_;
    std::string glsl_;
};

// Near plane that nothing in the landscape can cross: limited by the clearance above ground, trees and buildings.
float landscapeNear(const Vec3& eye, const World& w) {
    constexpr double kObstacleTop = 30.0, kMin = 0.4, kMax = 60.0;
    double ground = std::fmax(w.terrain().height(eye.x, eye.y), 0.0);
    for (double r : {60.0, 130.0})
        for (int i = 0; i < 8; ++i) {
            const double a = i * kPi / 4.0;
            ground = std::fmax(ground, w.terrain().height(eye.x + r * std::cos(a), eye.y + r * std::sin(a)));
        }
    return static_cast<float>(clamp(0.5 * (-eye.z - ground - kObstacleTop), kMin, kMax));
}

}  // namespace

// Everything that depends on the GL context; rebuilt as a whole.
struct GlScene {
    explicit GlScene(Quality q, uint32_t seed) : objects(q, seed), hook(objects, camera) {}
    Renderer renderer;
    Camera camera;
    TerrainScene landscape;
    ui::SceneObjects objects;
    ShadowHook hook;
};

struct Scene::Impl {
    std::unique_ptr<GlScene> gl;
    QualityTier tier{QualityTier::Medium};
    bool dynamicRes{false};
    double targetS{1.0 / 60.0};
    ResolutionController resolution;
    double cloudAge{1e9};
    double orbit{0.0};
    bool snap{true};

    void placeCamera(const SceneFrame& f, const World& w) {
        Vec3 p;
        Quat q;
        const bool split = gl->renderer.quality().depth == DepthMode::Split;
        aircraft::AircraftRenderer& ac = gl->objects.aircraft();
        const float aspect = static_cast<float>(gl->renderer.width()) / static_cast<float>(gl->renderer.height());
        if (f.camera == Game::CameraMode::Cockpit) {
            ac.cockpitCamera(static_cast<float>(f.headYaw), static_cast<float>(f.headPitch + kCockpitPitch), p, q);
            gl->camera.setLens(static_cast<float>(kFovCockpit), aspect, split ? landscapeNear(p, w) : 0.06f, 80000.0f);
            gl->renderer.setNearRange(0.06f, 60.0f);
        } else {
            orbit = f.camera == Game::CameraMode::Orbit ? wrapPi(orbit + 0.15 * f.dt) : 0.0;
            ac.chaseCamera(static_cast<float>(wrapPi(kPi + f.headYaw + orbit)),
                           static_cast<float>(clamp(12.0 * kDeg + f.headPitch, -8.0 * kDeg, 65.0 * kDeg)), 11.0f, p, q);
            const double floor = std::fmax(w.terrain().height(p.x, p.y), 0.0) + kMinCameraHeight;
            p.z = std::fmin(p.z, -floor);
            gl->camera.setLens(static_cast<float>(kFovExternal), aspect, split ? landscapeNear(p, w) : 0.2f, 80000.0f);
            gl->renderer.setNearRange(0.2f, 100.0f);
        }
        gl->camera.setPose(p, q);
    }

    void updateClouds(Session& s, double dt) {
        cloudAge += dt;
        if (cloudAge < kCloudListPeriodS && !snap) return;
        cloudAge = 0.0;
        Environment& e = s.env();
        e.updateRenderLists();
        clouds::CloudFieldInput c;
        c.clouds = e.clouds().data();
        c.count = e.clouds().size();
        c.baseMsl = e.cloudBase();
        c.periodM = 2.0 * e.config().thermalAreaHalfSize;
        c.windNed = e.meanWind({0.0, 0.0, -e.cloudBase()});
        c.present = e.hasCumulus() && e.config().wStar > 0.3;
        gl->objects.setCloudField(c);
        const Airfield& af = s.world().airfield();
        const Vec3 w = e.meanWind({af.n, af.e, -(af.elevation + 6.0)});
        gl->objects.props().setWind(w);
        gl->landscape.water().setWind(static_cast<float>(w.y), static_cast<float>(w.x));
    }

    // dt is the real interval between frames, also while paused.
    void adaptResolution(double dt) {
        if (debugOptions().scale > 0.0f) {
            gl->renderer.setRenderScale(debugOptions().scale);
            return;
        }
        if (dynamicRes) gl->renderer.setRenderScale(static_cast<float>(resolution.update(dt, targetS)));
    }
};

Scene::Scene() : d_(std::make_unique<Impl>()) {}
Scene::~Scene() = default;

bool Scene::ready() const { return d_->gl != nullptr; }

bool Scene::init(Session& s, QualityTier tier, int w, int h, float, std::string* err) {
    d_->tier = tier;
    const Quality q = toRender(tier);
    std::string log;
    auto g = std::make_unique<GlScene>(q, static_cast<uint32_t>(s.config().seed));
    QualitySettings qs = QualitySettings::preset(q);
    // No reversed-Z on Mali: split ranges instead of the logarithmic fallback, whose gl_FragDepth defeats early depth
    // tests and made hidden surfaces cost as much as visible ones.
    if (!gl::Caps::query().clipControl || debugOptions().skips("clipcontrol")) qs.depth = DepthMode::Split;
    qs.dynamicResolution = false;  // done here: the off-screen cloud pass counts towards the budget too
    g->landscape.setShadowHook(&g->hook);
    const bool ok = g->renderer.init(w, h, qs, &log) &&
                    g->landscape.init(g->renderer, s.world(), SceneQuality::preset(q), s.config().seed, &log) &&
                    g->objects.init(g->renderer, &log);
    if (!ok) {
        if (err) *err = log;
        return false;
    }
    g->objects.props().setProps(s.world().props());
    d_->gl = std::move(g);
    d_->resolution.reset(static_cast<double>(d_->gl->renderer.renderScale()));
    setWorldChanged();
    return true;
}

void Scene::resize(int w, int h) {
    if (d_->gl) d_->gl->renderer.resize(w, h);
}

void Scene::setWorldChanged() {
    d_->snap = true;
    d_->orbit = 0.0;
    if (d_->gl) d_->gl->objects.clouds().resetHistory();
}

void Scene::shutdown() {
    if (!d_->gl) return;
    d_->gl->renderer.shutdown();
    d_->gl.reset();
}

void Scene::onContextLost() {
    if (!d_->gl) return;
    d_->gl->renderer.onContextLost();
    d_->gl.reset();
}

void Scene::draw(Session& s, const SceneFrame& f) {
    Impl& d = *d_;
    GlScene& g = *d.gl;
    GLint target = 0;
    glGetIntegerv(GL_FRAMEBUFFER_BINDING, &target);

    d.updateClouds(s, f.dt);
    const Telemetry& t = s.aircraft().telemetry();
    ui::SceneInputs in;
    in.cockpitView = f.camera == Game::CameraMode::Cockpit;
    ui::fillFromSim(in, f.pose, f.controls, t);
    in.hud.layout = f.layout;
    in.hud.touch = f.touch;
    in.hud.paused = f.paused;
    in.hud.message = f.message;
    for (int i = 0; i < input::kMaxButtons; ++i) {
        in.hud.labels[i] = f.buttons[i].label;
        in.hud.buttonsLit |= f.buttons[i].lit ? 1u << i : 0u;
    }
    if (d.snap) {
        g.objects.gauges().setValues(in.gauges);
        g.objects.gauges().snap();
        d.snap = false;
    }
    g.objects.update(f.dt, in);
    d.placeCamera(f, s.world());

    const SunAngles sun = sunAngles(s.config().timeOfDayH);
    FrameParams fp;
    fp.sunDir = sunDirectionFromAngles(static_cast<float>(sun.elevation), static_cast<float>(sun.azimuth));
    fp.exposureCompensation = 0.35f;  // [EV] the meter reads the sky; the ground is what the pilot looks at
    fp.timeSec = static_cast<float>(std::fmod(f.simTime, 3600.0));
    g.renderer.beginFrame(g.camera, fp);
    g.objects.prepare(g.renderer, g.camera);  // cloud shadows first: the landscape receives them
    g.landscape.setShadowFocus(f.pose.posNed);
    g.landscape.prepare(g.renderer, g.camera, fp);
    g.renderer.endFrame(static_cast<GLuint>(target));
    d.adaptResolution(f.wallDt);
}

void Scene::setDynamicResolution(bool on) {
    d_->dynamicRes = on;
    if (!on && d_->gl) d_->gl->renderer.setRenderScale(1.0f);
}

void Scene::setFrameInterval(double s) { d_->targetS = s; }

void Scene::fillStats(Game::Stats* out) const {
    if (!d_->gl) return;
    const FrameStats& st = d_->gl->renderer.stats();
    out->draws = st.drawCalls;
    out->tris = st.triangles;
    out->renderCpuMs = st.cpuFrameMs;
    out->gpuMs = st.gpuTimer ? st.frameMs + d_->gl->objects.clouds().lastPrepareGpuMs() : 0.0;
    out->renderScale = st.renderScale;
}

}  // namespace trike::app
