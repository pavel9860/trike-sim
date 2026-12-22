// DepthMode::Split (GPUs without EXT_clip_control): same picture as reversed-Z, no gl_FragDepth in scene shaders.
#include <cmath>
#include <cstdlib>
#include <string>
#include <vector>

#include "app/game.h"
#include "doctest/doctest.h"
#include "render/headless.h"
#include "render/renderer.h"

using namespace trike;

namespace {
std::vector<uint8_t> frame(const char* skip, Game::CameraMode mode, bool air) {
    render::debugOptions().skip = skip;
    render::OffscreenTarget t;
    REQUIRE(t.create(800, 360));
    t.bind();
    Game g;
    GameConfig c;
    c.seed = 1;
    c.startInAir = air;
    c.timeOfDayH = 11.0;
    std::string err;
    REQUIRE_MESSAGE(g.init(c, 800, 360, 160.0f, &err), err);
    g.setCameraMode(mode);
    for (int i = 0; i < 12; ++i) {
        t.bind();
        g.frame(10.0 + i / 60.0);
    }
    std::vector<uint8_t> px;
    t.bind();
    t.read(px);
    g.shutdown();
    render::debugOptions().skip.clear();
    return px;
}
}  // namespace

TEST_CASE("split depth: cockpit and chase views match reversed-Z, on the ground and in the air") {
    render::HeadlessContext ctx;
    std::string err;
    REQUIRE_MESSAGE(ctx.create(&err), err);
    for (bool air : {false, true})
        for (Game::CameraMode m : {Game::CameraMode::Cockpit, Game::CameraMode::Chase}) {
            CAPTURE(air);
            CAPTURE(static_cast<int>(m));
            const std::vector<uint8_t> a = frame("", m, air), b = frame(",clipcontrol,", m, air);
            REQUIRE(a.size() == b.size());
            size_t bad = 0;
            for (size_t i = 0; i < a.size(); i += 4)
                bad += std::abs(a[i] - b[i]) + std::abs(a[i + 1] - b[i + 1]) + std::abs(a[i + 2] - b[i + 2]) > 36;
            CHECK(double(bad) / (double(a.size()) / 4.0) < 0.006);
        }
}
