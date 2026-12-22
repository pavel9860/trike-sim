// Screenshot tests for render 7b scene objects: trike on plain ground from a 3/4 chase camera, cockpit view with
// instruments and HUD at cruise; prints draw calls, triangles and timings (llvmpipe, CPU-rasterised).
#include <chrono>
#include <cmath>
#include "test_7b_util.h"
#include "render/aircraft/aircraft_renderer.h"
#include "render/ui/scene_objects.h"
#include "render/sky/atmosphere.h"

using namespace trike;
using namespace trike::render;
using namespace trike::render::test7b;

namespace {
struct ShadowBind {
    aircraft::AircraftRenderer* ac;
    const Camera* cam;
};
void bindTrikeShadow(void* u, gl::Program& p) {
    auto* s = static_cast<ShadowBind*>(u);
    s->ac->bindShadowUniforms(p, *s->cam);
}
}  // namespace

TEST_CASE("7b scene: trike on plain ground from a 3/4 chase camera") {
    REQUIRE(test::context().valid());
    const int W = 960, H = 540;
    EnvClouds ec;
    Renderer r;
    std::string log;
    REQUIRE_MESSAGE(r.init(W, H, fullScale(Quality::Medium), &log), log);
    clouds::CloudRenderer cr(Quality::Medium, 11);
    aircraft::AircraftRenderer ac;
    Camera cam;
    ShadowBind sb{&ac, &cam};
    GroundFeature ground;
    ground.clouds = &cr;
    ground.extraGlsl = std::string(aircraft::AircraftRenderer::shadowGlsl()) +
                       "float extraShadow(vec3 p) { return trikeShadow(p); }\n";
    ground.bindExtra = bindTrikeShadow;
    ground.user = &sb;
    REQUIRE_MESSAGE(r.addFeature(&ground, &log), log);
    REQUIRE_MESSAGE(r.addFeature(&ac, &log), log);
    REQUIRE_MESSAGE(r.addFeature(&cr, &log), log);
    cr.setField(ec.field());
    ac.setClouds(&cr);
    aircraft::AircraftPose pose;
    pose.q_nb = Quat::fromEuler(0.0, 0.0, 30.0 * kDeg);
    pose.positionNed = {150.0, 80.0, -double(ac.contactDepthBelowRef())};
    pose.propAngle = 0.4f;
    pose.wingPitch = float(-2.0 * kDeg);
    ac.setPose(pose);
    Vec3 cp;
    Quat cq;
    ac.chaseCamera(float(-130.0 * kDeg), float(16.0 * kDeg), 9.5f, cp, cq);
    cam.setLens(float(50.0 * kDeg), float(W) / float(H), 0.1f, 30000.0f);
    cam.setPose(cp, cq);
    FrameParams fp;
    fp.sunDir = sunDirectionFromAngles(float(40.0 * kDeg), float(140.0 * kDeg));
    OffscreenTarget target;
    REQUIRE(target.create(W, H, GL_RGBA8, 0));
    for (int i = 0; i < 6; ++i) {
        fp.timeSec = float(i) / 60.0f;
        r.beginFrame(cam, fp);
        cr.prepare(r, cam);
        r.endFrame(target.fbo().id());
    }
    r.timer().flushBlocking();
    CHECK(target.savePng(out("7b_trike_chase.png")));
    std::vector<uint8_t> px;
    target.read(px);
    const Rgb centre = meanRect(px, W, H, W / 2 - 40, H / 2 - 40, W / 2 + 40, H / 2 + 40);
    std::printf("7b_trike_chase.png: LOD%d, draws %d tris %lld | opaque %.2f ms, transparent %.2f ms, frame %.2f ms "
                "(llvmpipe, CPU-rasterised); centre luma %.3f\n",
                ac.lastLod(), r.stats().drawCalls, r.stats().triangles, r.stats().passMs[size_t(Pass::Opaque)],
                r.stats().passMs[size_t(Pass::Transparent)], r.stats().frameMs, centre.lum());
    CHECK(ac.lastLod() == 0);
    CHECK(gl::check("chase"));
}

TEST_CASE("7b scene: cockpit view with instruments and HUD at cruise") {
    REQUIRE(test::context().valid());
    const int W = 1280, H = 720;
    EnvClouds ec;
    Renderer r;
    std::string log;
    REQUIRE_MESSAGE(r.init(W, H, fullScale(Quality::Medium), &log), log);
    GroundFeature ground;
    Camera cam;
    ui::SceneObjects so(Quality::Medium, 11);
    ShadowBind sb{&so.aircraft(), &cam};
    ground.clouds = &so.clouds();
    ground.extraGlsl = std::string(aircraft::AircraftRenderer::shadowGlsl()) +
                       "float extraShadow(vec3 p) { return trikeShadow(p); }\n";
    ground.bindExtra = bindTrikeShadow;
    ground.user = &sb;
    REQUIRE_MESSAGE(r.addFeature(&ground, &log), log);
    const auto t0 = std::chrono::steady_clock::now();
    REQUIRE_MESSAGE(so.init(r, &log), log);
    const double initMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    so.setCloudField(ec.field());

    ui::SceneInputs in;
    in.cockpitView = true;
    in.pose.positionNed = {0.0, 0.0, -600.0};
    in.pose.q_nb = Quat::fromEuler(8.0 * kDeg, 2.0 * kDeg, 205.0 * kDeg);
    in.pose.wingRoll = float(-1.5 * kDeg);
    in.pose.propRpm = 4800.0f / 2.43f;   // Rotax 912 reduction 2.43:1
    in.gauges.iasKmh = 112.0f;
    in.gauges.altitudeM = 600.0f;
    in.gauges.vsiMs = 0.4f;
    in.gauges.rpm = 4800.0f;
    in.gauges.chtC = 98.0f;
    in.gauges.egtC = 690.0f;
    in.gauges.oilTC = 96.0f;
    in.gauges.oilPBar = 3.8f;
    in.gauges.fuelL = 42.0f;
    in.hud.iasKmh = 112.0f;
    in.hud.altitudeM = 600.0f;
    in.hud.vsMs = 0.4f;
    in.hud.headingDeg = 205.0f;
    in.hud.bankDeg = 8.0f;
    in.hud.rpm = 4800.0f;
    in.hud.fuelL = 42.0f;
    in.hud.engineRunning = true;
    in.hud.throttle = 0.72f;
    in.hud.lookX = 0.1f;
    so.gauges().setValues(in.gauges);
    so.gauges().snap();
    Vec3 cp;
    Quat cq;
    FrameParams fp;
    fp.sunDir = sunDirectionFromAngles(float(45.0 * kDeg), float(160.0 * kDeg));
    OffscreenTarget target;
    REQUIRE(target.create(W, H, GL_RGBA8, 0));
    cam.setLens(float(70.0 * kDeg), float(W) / float(H), 0.05f, 30000.0f);
    for (int i = 0; i < 8; ++i) {
        so.update(1.0 / 60.0, in);
        so.aircraft().cockpitCamera(0.0f, float(-24.0 * kDeg), cp, cq);
        cam.setPose(cp, cq);
        fp.timeSec = float(i) / 60.0f;
        r.beginFrame(cam, fp);
        so.prepare(r, cam);
        r.endFrame(target.fbo().id());
    }
    r.timer().flushBlocking();
    CHECK(target.savePng(out("7b_cockpit.png")));
    const FrameStats& s = r.stats();
    std::printf("7b_cockpit.png: init %.1f ms (font atlas %.2f ms), LOD%d, draws %d tris %lld, gauge instances %zu, "
                "HUD instances %zu | opaque %.2f ms, transparent %.2f ms, ui %.2f ms, cloud off-screen %.2f ms, "
                "frame %.2f ms (llvmpipe, CPU-rasterised)\n",
                initMs, so.gauges().font().buildMs(), so.aircraft().lastLod(), s.drawCalls, s.triangles,
                so.gauges().lastInstances(), so.hud().lastInstances(), s.passMs[size_t(Pass::Opaque)],
                s.passMs[size_t(Pass::Transparent)], s.passMs[size_t(Pass::UI)], so.clouds().lastPrepareGpuMs(),
                s.frameMs);
    CHECK(so.aircraft().lastLod() == 0);
    CHECK(gl::check("cockpit"));
}
