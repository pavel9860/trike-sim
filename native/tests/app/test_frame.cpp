// Item 10 (d) pause/resume and context loss, (e) a headless frame at each quality tier with the Medium budget,
// (f) startup time, (g) audio callback output with the engine running.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <vector>

#include "app_gl.h"
#include "app_util.h"
#include "doctest/doctest.h"

using namespace trike;
using namespace apptest;

namespace {

constexpr int kW = 1280, kH = 720;

// Mean and standard deviation of the luminance of the bound target: a rendered scene is neither blank nor flat.
void imageStats(const render::OffscreenTarget& t, double* mean, double* sd) {
    std::vector<uint8_t> px;
    t.bind();
    t.read(px);
    double s = 0.0, s2 = 0.0;
    const size_t n = px.size() / 4;
    for (size_t i = 0; i < n; ++i) {
        const double y = 0.2126 * px[4 * i] + 0.7152 * px[4 * i + 1] + 0.0722 * px[4 * i + 2];
        s += y;
        s2 += y * y;
    }
    *mean = s / static_cast<double>(n);
    *sd = std::sqrt(std::fmax(0.0, s2 / static_cast<double>(n) - *mean * *mean));
}

void runFrames(Game& g, render::OffscreenTarget& t, double* now, int n) {
    for (int i = 0; i < n; ++i) {
        t.bind();
        *now += 1.0 / 60.0;
        g.frame(*now);
    }
}

}  // namespace

TEST_CASE("app: pause freezes the clock, resume continues without catch-up") {
    Game g;
    std::string err;
    GameConfig cfg = circuitConfig(5);
    cfg.startInAir = true;
    REQUIRE(g.initSim(cfg, &err));
    double now = 100.0;
    g.frame(now);
    for (int i = 0; i < 60; ++i) g.frame(now += 1.0 / 60.0);
    const uint64_t s1 = g.simStep();
    CHECK(s1 >= 238);  // ~1 s of 240 Hz steps
    CHECK(s1 <= 242);
    g.onPause();
    CHECK(g.paused());
    for (int i = 0; i < 30; ++i) g.frame(now += 1.0);  // 30 s pass while paused
    CHECK(g.simStep() == s1);
    std::vector<float> buf(512 * 2, 1.0f);
    g.renderAudio(buf.data(), 512, 2, 48000);
    bool silent = true;
    for (float v : buf) silent = silent && v == 0.0f;
    CHECK(silent);
    g.onResume();
    g.frame(now += 1.0 / 60.0);
    CHECK(g.simStep() - s1 <= 5);  // one frame of steps, not 30 s (the clock re-bases on resume)
    // onBack toggles pause.
    g.onBack();
    CHECK(g.paused());
    g.onBack();
    CHECK_FALSE(g.paused());
    // A long hitch is capped at 0.25 s of simulation (60 steps).
    g.frame(now += 1.0 / 60.0);  // first frame after resume re-bases the clock
    const uint64_t s2 = g.simStep();
    g.frame(now += 5.0);
    CHECK(g.simStep() - s2 == 60);
}

TEST_CASE("app: context loss and re-init keep the simulation and render again") {
    GlEnv gl;
    REQUIRE(gl.create(kW, kH));
    Game g;
    std::string err;
    GameConfig cfg = circuitConfig(5);
    cfg.startInAir = true;
    REQUIRE(g.init(cfg, kW, kH, 420.0f, &err));
    double now = 0.0;
    runFrames(g, *gl.target, &now, 30);
    const Game::Stats s0 = g.stats();
    CHECK(s0.draws > 0);
    const uint64_t step = g.simStep();

    gl.destroy();        // context gone (as on Android when the surface/context is destroyed)
    g.onContextLost();   // no context current: wrappers dropped without touching GL
    g.onPause();
    g.onResume();
    REQUIRE(gl.create(kW, kH));
    REQUIRE(g.init(cfg, kW, kH, 420.0f, &err));  // same config: world and flight state kept
    CHECK(g.simStep() == step);
    runFrames(g, *gl.target, &now, 10);
    CHECK(g.simStep() > step);
    CHECK(g.stats().draws > 0);
    double mean = 0.0, sd = 0.0;
    imageStats(*gl.target, &mean, &sd);
    std::printf("[context] after re-init: draws %d tris %lld luminance mean %.1f sd %.1f\n", g.stats().draws,
                g.stats().tris, mean, sd);
    CHECK(mean > 20.0);
    CHECK(sd > 5.0);
    CHECK(gl::check("context re-init"));
    g.shutdown();
}

TEST_CASE("app: on-screen buttons are drawn where they are touched, clear of the other controls, and work") {
    GlEnv gl;
    REQUIRE(gl.create(kW, kH));
    for (float dpi : {160.0f, 320.0f, 420.0f}) {
        Game g;
        std::string err;
        REQUIRE(g.init(circuitConfig(3), kW, kH, dpi, &err));
        const input::TouchLayout& l = g.touchLayout();
        REQUIRE(l.buttonCount == 8);
        const double u = kH / 720.0, tapeX0 = 0.5 * kW - 190.0 * u, tapeX1 = 0.5 * kW + 190.0 * u;
        auto overlap = [](const input::RectPx& a, const input::RectPx& b) {
            return a.x0 < b.x1 && b.x0 < a.x1 && a.y0 < b.y1 && b.y0 < a.y1;
        };
        for (int i = 0; i < l.buttonCount; ++i) {
            const input::RectPx& b = l.buttons[i];
            CHECK(b.x0 >= 0.0);
            CHECK(b.x1 <= kW);
            CHECK(b.y0 >= 0.0);
            CHECK(b.y1 <= kH);
            CHECK((b.x1 <= tapeX0 || b.x0 >= tapeX1));      // heading tape at top centre stays readable
            CHECK_FALSE(overlap(b, l.throttleZone));
            CHECK_FALSE(overlap(b, l.brakeZone));
            CHECK_FALSE(overlap(b, l.lookZone));
            for (int j = i + 1; j < l.buttonCount; ++j) CHECK_FALSE(overlap(b, l.buttons[j]));
        }
        // Pause is index 7 (game.cpp kBtnPause): a tap at its centre pauses, a second tap resumes.
        const input::RectPx& pb = l.buttons[7];
        const double x = 0.5 * (pb.x0 + pb.x1), y = 0.5 * (pb.y0 + pb.y1);
        double now = 0.0;
        CHECK_FALSE(g.paused());
        g.onTouch({input::TouchType::Down, 1, x, y});
        g.onTouch({input::TouchType::Up, 1, x, y});
        runFrames(g, *gl.target, &now, 2);
        CHECK(g.paused());
        g.onTouch({input::TouchType::Down, 2, x, y});
        g.onTouch({input::TouchType::Up, 2, x, y});
        runFrames(g, *gl.target, &now, 2);
        CHECK_FALSE(g.paused());
        g.shutdown();
    }
}

TEST_CASE("app: headless frame at each quality tier; Medium within 150 draws and 300k triangles") {
    GlEnv gl;
    REQUIRE(gl.create(kW, kH));
    const char* names[] = {"low", "medium", "high"};
    for (int q = 0; q < 3; ++q) {
        for (int cam = 0; cam < 2; ++cam) {
            Game g;
            std::string err;
            GameConfig cfg = circuitConfig(1);
            cfg.quality = static_cast<QualityTier>(q);
            cfg.startInAir = cam == 1;
            REQUIRE(g.init(cfg, kW, kH, 420.0f, &err));
            g.setDynamicResolution(false);
            g.setCameraMode(cam == 0 ? Game::CameraMode::Chase : Game::CameraMode::Cockpit);
            double now = 0.0;
            runFrames(g, *gl.target, &now, 8);
            const Game::Stats s = g.stats();
            double mean = 0.0, sd = 0.0;
            imageStats(*gl.target, &mean, &sd);
            std::printf("[tier] %-6s %-7s %4dx%d draws %3d tris %7lld cpu %.1f ms gpu %.1f ms sim %.2f ms lum %.0f/%.0f\n",
                        names[q], cam == 0 ? "chase" : "cockpit", kW, kH, s.draws, s.tris, s.renderCpuMs, s.gpuMs,
                        s.simMsPerFrame, mean, sd);
            const std::string png = std::string("/tmp/render_out/app_tier_") + names[q] + (cam == 0 ? "_chase" : "_cockpit") + ".png";
            gl.target->savePng(png);
            CHECK(s.draws > 0);
            CHECK(sd > 5.0);
            if (q == 1) {
                CHECK(s.draws <= 150);
                CHECK(s.tris <= 300000);
            }
            CHECK(gl::check("tier frame"));
            g.shutdown();
        }
    }
}

TEST_CASE("app: startup time (cold world generation vs cache)") {
    const std::string dir = "/tmp/trike_app_startup";
    ::mkdir(dir.c_str(), 0755);
    std::remove((dir + "/world_11.bin").c_str());
    GlEnv gl;
    REQUIRE(gl.create(kW, kH));
    for (int pass = 0; pass < 2; ++pass) {
        Game g;
        std::string err;
        GameConfig cfg = circuitConfig(11);
        cfg.dataDir = dir;
        const auto t0 = std::chrono::steady_clock::now();
        REQUIRE(g.init(cfg, kW, kH, 420.0f, &err));
        double now = 0.0;
        runFrames(g, *gl.target, &now, 1);
        const double firstFrameMs =
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        const Game::Startup st = g.startup();
        std::printf("[startup] %s: world %.0f ms (%s), GL %.0f ms, init total %.0f ms, to first frame %.0f ms\n",
                    pass == 0 ? "cold" : "warm", st.worldMs, st.worldFromCache ? "cache" : "generated", st.glMs,
                    st.totalMs, firstFrameMs);
        CHECK(st.worldFromCache == (pass == 1));
        CHECK(st.totalMs > 0.0);
        CHECK(st.totalMs < 120000.0);
        g.shutdown();
    }
}

TEST_CASE("app: audio callback gives finite, bounded samples with the engine running") {
    Game g;
    std::string err;
    GameConfig cfg = circuitConfig(9);
    cfg.startInAir = true;  // engine running at cruise rpm
    REQUIRE(g.initSim(cfg, &err));
    double now = 0.0;
    const int rates[] = {48000, 44100};
    const int chans[] = {2, 1, 4};
    for (int r : rates)
        for (int ch : chans) {
            double sum2 = 0.0, peak = 0.0;
            long n = 0;
            bool finite = true;
            std::vector<float> buf(static_cast<size_t>(480 * ch));
            for (int frame = 0; frame < 120; ++frame) {  // 2 s
                g.frame(now += 1.0 / 60.0);
                for (int k = 0; k < 2; ++k) {  // audio pulls in callbacks of ~10 ms
                    g.renderAudio(buf.data(), 480, ch, r);
                    for (int i = 0; i < 480; ++i)
                        for (int c = 0; c < ch; ++c) {
                            const float v = buf[static_cast<size_t>(i * ch + c)];
                            finite = finite && std::isfinite(v);
                            if (c < 2) {
                                peak = std::fmax(peak, std::fabs(static_cast<double>(v)));
                                sum2 += static_cast<double>(v) * static_cast<double>(v);
                                ++n;
                            } else if (v != 0.0f) {
                                finite = false;  // extra channels are silent
                            }
                        }
                }
            }
            const double rms = std::sqrt(sum2 / static_cast<double>(n));
            std::printf("[audio] %d Hz %d ch: rms %.3f peak %.3f rpm %.0f\n", r, ch, rms, peak,
                        g.aircraft().telemetry().power.rpm);
            CHECK(finite);
            CHECK(peak <= 1.0);
            CHECK(rms > 0.01);
        }
    CHECK(g.aircraft().telemetry().power.state == EngineState::Running);
}
