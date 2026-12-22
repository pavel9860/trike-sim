// GLES 3.0 compile/link of every render 7b program in both depth modes (reversed-Z and logarithmic) and with the
// half-float fallback (LDR cloud history), plus one rendered frame per configuration without GL errors.
#include <chrono>
#include "test_7b_util.h"
#include "render/ui/scene_objects.h"

using namespace trike;
using namespace trike::render;
using namespace trike::render::test7b;

TEST_CASE("7b shaders: all programs compile and link (reversed-Z, log depth, LDR fallback)") {
    REQUIRE(test::context().valid());
    struct Cfg { const char* name; DepthMode depth; bool noHalf; } cfgs[] = {
        {"reversed-Z", DepthMode::ReversedZ, false}, {"log depth + LDR clouds", DepthMode::Logarithmic, true}};
    for (const Cfg& c : cfgs) {
        gl::Caps caps = test::caps();
        if (c.noHalf) caps.colorBufferHalfFloat = caps.colorBufferFloat = false;
        QualitySettings q = fullScale(Quality::Low);
        q.depth = c.depth;
        q.hdrTarget = false;
        q.gpuLuts = false;
        Renderer r;
        std::string log;
        const auto t0 = std::chrono::steady_clock::now();
        REQUIRE_MESSAGE(r.init(320, 180, q, &log, &caps), log);
        ui::SceneObjects so(Quality::Low, 3);
        REQUIRE_MESSAGE(so.init(r, &log), log);
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        CHECK(so.clouds().ldr() == c.noHalf);
        EnvClouds ec;
        so.setCloudField(ec.field());
        ui::SceneInputs in;
        in.pose.positionNed = {0.0, 0.0, -300.0};
        in.pose.propRpm = 2000.0f;
        so.update(1.0 / 60.0, in);
        Camera cam;
        Vec3 cp;
        Quat cq;
        so.aircraft().chaseCamera(0.0f, 0.2f, 12.0f, cp, cq);
        cam.setLens(1.0f, 16.0f / 9.0f, 0.1f, 30000.0f);
        cam.setPose(cp, cq);
        OffscreenTarget t;
        REQUIRE(t.create(320, 180, GL_RGBA8, 0));
        FrameParams fp;
        r.beginFrame(cam, fp);
        so.prepare(r, cam);
        r.endFrame(t.fbo().id());
        CHECK(gl::check(c.name));
        std::printf("[7b shaders] %s: renderer + 7b programs init %.1f ms, depth %s\n", c.name, ms,
                    r.quality().depth == DepthMode::ReversedZ ? "reversed-Z" : "log");
    }
}
