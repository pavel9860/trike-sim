#include <algorithm>
#include <chrono>
#include <cmath>
#include "test_7b_util.h"
#include "render/clouds/cloud_noise.h"
#include "render/clouds/weather_map.h"

using namespace trike;
using namespace trike::render;
using namespace trike::render::test7b;

TEST_CASE("7b clouds: cloud field from 800 m AGL toward and away from the sun") {
    REQUIRE(test::context().valid());
    const int W = 960, H = 540;
    EnvClouds ec;
    MESSAGE("env clouds: " << ec.env.clouds().size() << ", base " << ec.env.cloudBase() << " m");
    REQUIRE(ec.env.clouds().size() > 10);
    Renderer r;
    std::string log;
    REQUIRE_MESSAGE(r.init(W, H, fullScale(Quality::Medium), &log), log);
    clouds::CloudRenderer cr(Quality::Medium, 11);
    GroundFeature ground;
    ground.clouds = &cr;
    REQUIRE_MESSAGE(r.addFeature(&ground, &log), log);
    REQUIRE_MESSAGE(r.addFeature(&cr, &log), log);
    cr.setField(ec.field());
    OffscreenTarget target;
    REQUIRE(target.create(W, H, GL_RGBA8, 0));
    const float sunAz = float(200.0 * kDeg), sunEl = float(35.0 * kDeg);
    for (int view = 0; view < 2; ++view) {
        Camera cam;
        cam.setLens(float(60.0 * kDeg), float(W) / float(H), 0.2f, 30000.0f);
        cam.setPoseEuler({0, 0, -800}, sunAz + (view ? kPi : 0.0), 8.0 * kDeg);
        FrameParams fp;
        fp.sunDir = sunDirectionFromAngles(sunEl, sunAz);
        cr.resetHistory();
        for (int i = 0; i < 10; ++i) {
            fp.timeSec = float(i) / 60.0f;
            cr.update(1.0 / 60.0);
            r.beginFrame(cam, fp);
            cr.prepare(r, cam);
            r.endFrame(target.fbo().id());
        }
        r.timer().flushBlocking();
        const char* f = view ? "7b_clouds_antisun.png" : "7b_clouds_sun.png";
        CHECK(target.savePng(out(f)));
        std::printf("%s: draws %d tris %lld | cloud off-screen %.2f ms, transparent %.2f ms, frame %.2f ms (llvmpipe, CPU-rasterised)\n",
                    f, r.stats().drawCalls, r.stats().triangles, cr.lastPrepareGpuMs(),
                    r.stats().passMs[size_t(Pass::Transparent)], r.stats().frameMs);
    }
    CHECK(gl::check("clouds"));
}

namespace {
// Full-screen kernel timed with GL timer queries (llvmpipe: CPU-rasterised).
double timeKernel(const char* fs, int w, int h, int reps, GLuint tex3d) {
    gl::Program p;
    std::string log;
    const char* vs[] = {shaderlib::snippet(shaderlib::Snippet::Header), shaderlib::snippet(shaderlib::Snippet::FullscreenVS)};
    const char* fsp[] = {shaderlib::snippet(shaderlib::Snippet::Header), fs};
    if (!p.build(vs, 2, fsp, 2, &log, "calib")) { std::printf("%s\n", log.c_str()); return -1.0; }
    OffscreenTarget t;
    t.create(w, h, GL_RGBA8, 0);
    t.bind();
    glViewport(0, 0, w, h);
    glDisable(GL_DEPTH_TEST);
    glUseProgram(p.id());
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_3D, tex3d);
    p.sampler("uTex", 0);
    gl::VertexArray vao;
    vao.create();
    glBindVertexArray(vao.id());
    double best = 1e30;
    for (int i = 0; i < reps; ++i) {
        glUniform1f(p.loc("uSeed"), float(i));
        glFinish();
        const auto t0 = std::chrono::steady_clock::now();
        glDrawArrays(GL_TRIANGLES, 0, 3);
        glFinish();
        best = std::min(best, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
    }
    glBindVertexArray(0);
    return best;
}
}  // namespace

TEST_CASE("7b clouds: cost calibration (llvmpipe throughput -> Mali-G52 MC2 estimate) and method decision") {
    REQUIRE(test::context().valid());
    // 3D noise texture for the fetch kernel.
    std::vector<uint8_t> vol;
    clouds::generateCloudNoise(32, 4, 3, vol);
    GLuint tex = 0;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_3D, tex);
    glTexStorage3D(GL_TEXTURE_3D, 1, GL_RGBA8, 32, 32, 32);
    glTexSubImage3D(GL_TEXTURE_3D, 0, 0, 0, 0, 32, 32, 32, GL_RGBA, GL_UNSIGNED_BYTE, vol.data());
    glTexParameteri(GL_TEXTURE_3D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_3D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    for (GLenum wr : {GL_TEXTURE_WRAP_S, GL_TEXTURE_WRAP_T, GL_TEXTURE_WRAP_R}) glTexParameteri(GL_TEXTURE_3D, wr, GL_REPEAT);
    const int W = 480, H = 270;
    const double px = double(W) * H;
    // ALU: 256 iterations x vec4 FMA (8 flops/lane-op x 4) = 2048 FP32 flops per pixel.
    const char* alu = R"(
uniform float uSeed; uniform highp sampler3D uTex; in vec2 vUv; out vec4 o;
void main() { vec4 a = vec4(vUv, uSeed, 1.0), b = vec4(1.0001, 0.9999, 1.00001, 0.99999), c = vec4(1e-4);
  for (int i = 0; i < 256; ++i) a = a * b + c;
  o = a; })";
    const char* fetch = R"(
uniform float uSeed; uniform highp sampler3D uTex; in vec2 vUv; out vec4 o;
void main() { vec4 s = vec4(0.0); vec3 p = vec3(vUv * 3.0, uSeed * 0.01);
  for (int i = 0; i < 64; ++i) { s += textureLod(uTex, p, 0.0); p += vec3(0.0131, 0.0071, 0.0173); }
  o = s; })";
    const double aluMs = timeKernel(alu, W, H, 5, tex);
    const double fetchMs = timeKernel(fetch, W, H, 5, tex);
    REQUIRE(aluMs > 0.0);
    REQUIRE(fetchMs > 0.0);
    const double gflops = px * 2048.0 / (aluMs * 1e6);
    const double gfetch = px * 64.0 / (fetchMs * 1e6);
    // Mali-G52 MC2 at ~950 MHz: ~64 GFLOPS FP32 (docs/render.md) and ~1.9 G trilinear 3D fetches/s (2 cores x 1/clk) [low].
    const double maliGflops = 64.0, maliGfetch = 1.9;
    const double kAlu = gflops / maliGflops, kTex = gfetch / maliGfetch;
    std::printf("calibration (llvmpipe, CPU-rasterised): %.2f GFLOPS FP32, %.3f G trilinear 3D fetches/s -> "
                "device/llvmpipe time factor ALU %.2f, texture %.2f\n", gflops, gfetch, kAlu, kTex);
    glDeleteTextures(1, &tex);

    // Raymarch cost per ray, measured with one ray per pixel at 854x480 so llvmpipe's 64x64 tiles keep all cores
    // busy (small targets serialise on a few tiles); device estimate = per-ray cost x rays per frame x factor.
    EnvClouds ec;
    const int OW = 854, OH = 480;
    auto run = [&](const clouds::CloudSettings& s, double* march, double* resolve, double* comp, int* rays, int* hist) {
        Renderer r;
        std::string log;
        QualitySettings qs = QualitySettings::preset(Quality::Medium);
        qs.renderScale = qs.maxRenderScale = 1.0f;
        REQUIRE_MESSAGE(r.init(OW, OH, qs, &log), log);
        clouds::CloudRenderer cr(Quality::Medium, 5);
        REQUIRE(r.addFeature(&cr, &log));
        cr.setSettings(s);
        cr.setField(ec.field());
        OffscreenTarget target;
        REQUIRE(target.create(OW, OH, GL_RGBA8, 0));
        Camera cam;
        cam.setLens(float(60.0 * kDeg), float(OW) / float(OH), 0.2f, 30000.0f);
        cam.setPoseEuler({0, 0, -800}, 0.4, 6.0 * kDeg);
        FrameParams fp;
        fp.sunDir = sunDirectionFromAngles(float(35.0 * kDeg), 0.0f);
        double m = 0, rs = 0, c = 0;
        int n = 0;
        for (int i = 0; i < 7; ++i) {
            r.beginFrame(cam, fp);
            cr.prepare(r, cam);
            r.endFrame(target.fbo().id());
            r.timer().flushBlocking();
            if (i >= 3) { m += cr.lastMarchMs(); rs += cr.lastResolveMs(); c += r.stats().passMs[size_t(Pass::Transparent)]; ++n; }
        }
        *march = m / n; *resolve = rs / n; *comp = c / n;
        *rays = cr.rayWidth() * cr.rayHeight();
        *hist = cr.lowWidth() * cr.lowHeight();
    };
    const double kDev = std::max(kAlu, kTex);
    double perRayUs[3] = {0, 0, 0}, est[3] = {0, 0, 0};
    for (Quality q : {Quality::Low, Quality::Medium, Quality::High}) {
        clouds::CloudSettings s = clouds::CloudSettings::preset(q);
        s.div = 1;
        s.checker = false;
        double m, rs, c;
        int rays, hist;
        run(s, &m, &rs, &c, &rays, &hist);
        perRayUs[int(q)] = m * 1000.0 / rays;
        const double resolvePx = rs * 1000.0 / hist;  // us per history pixel
        const double compMs = c;                       // full-res composite at 854x480
        clouds::CloudSettings p = clouds::CloudSettings::preset(q);
        const int hw = (OW + p.div - 1) / p.div, hh = (OH + p.div - 1) / p.div;
        const int rw = p.checker ? (hw + 1) / 2 : hw, rh = p.checker ? (hh + 1) / 2 : hh;
        const double devMs = kDev * (perRayUs[int(q)] * rw * rh + resolvePx * hw * hh) / 1000.0 + kDev * compMs;
        std::printf("clouds %-6s: llvmpipe %.3f us/ray (%d steps, %d light), resolve %.3f us/px, composite %.2f ms | "
                    "preset div %d checker %d -> %dx%d rays/frame, history %dx%d -> est. Mali-G52 MC2 %.2f ms\n",
                    q == Quality::Low ? "Low" : (q == Quality::Medium ? "Medium" : "High"), perRayUs[int(q)], p.steps,
                    p.lightSteps, resolvePx, compMs, p.div, int(p.checker), rw, rh, hw, hh, devMs);
        est[int(q)] = devMs;
    }
    // Timing on a shared CPU is noisy: check the ordering and a loose bound only (analysis in
    // docs/render_scene_objects.md).
    CHECK(est[0] < est[1]);
    CHECK(est[1] < est[2]);
    CHECK(est[1] < 8.0);
    // Same scene with the shipping Medium preset (as rendered), for reference.
    {
        double m, rs, c;
        int rays, hist;
        run(clouds::CloudSettings::preset(Quality::Medium), &m, &rs, &c, &rays, &hist);
        std::printf("clouds Medium as shipped on llvmpipe: raymarch %.2f ms (%d rays), resolve %.2f ms, composite %.2f ms\n",
                    m, rays, rs, c);
    }

    // Impostor proxy: 4 full-screen alpha-blended layers of a lit-sprite shader (2 fetches + ~40 ALU) at 854x480.
    {
        OffscreenTarget t;
        REQUIRE(t.create(854, 480, GL_RGBA8, 0));
        gl::Program p;
        const char* vs[] = {shaderlib::snippet(shaderlib::Snippet::Header), shaderlib::snippet(shaderlib::Snippet::FullscreenVS)};
        const char* fsSrc = R"(
uniform sampler2D uA; in vec2 vUv; out vec4 o;
void main() { vec4 a = texture(uA, vUv * 3.0); vec4 b = texture(uA, vUv * 7.0 + 0.3);
  vec3 n = normalize(b.xyz * 2.0 - 1.0); float l = max(dot(n, vec3(0.3, 0.8, 0.5)), 0.0);
  float ph = 0.07 / pow(1.64 - 1.6 * l, 1.5); o = vec4(vec3(l * 0.8 + ph * a.r + 0.2) * a.a, a.a * 0.5); })";
        const char* fs[] = {shaderlib::snippet(shaderlib::Snippet::Header), fsSrc};
        std::string log;
        REQUIRE_MESSAGE(p.build(vs, 2, fs, 2, &log, "impostor_proxy"), log);
        gl::Texture tx;
        tx.create2D(GL_RGBA8, 256, 256, 1);
        std::vector<uint8_t> img(256 * 256 * 4);
        for (size_t i = 0; i < img.size(); ++i) img[i] = uint8_t((i * 2654435761u) >> 24);
        tx.upload2D(0, 0, 0, 256, 256, GL_RGBA, GL_UNSIGNED_BYTE, img.data());
        tx.setWrap(GL_REPEAT, GL_REPEAT);
        t.bind();
        glViewport(0, 0, 854, 480);
        glEnable(GL_BLEND);
        glBlendFunc(GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
        glUseProgram(p.id());
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, tx.id());
        p.sampler("uA", 0);
        gl::VertexArray vao;
        vao.create();
        glBindVertexArray(vao.id());
        double best = 1e30;
        for (int k = 0; k < 5; ++k) {
            glFinish();
            const auto t0 = std::chrono::steady_clock::now();
            for (int l = 0; l < 4; ++l) glDrawArrays(GL_TRIANGLES, 0, 3);
            glFinish();
            best = std::min(best, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
        }
        glDisable(GL_BLEND);
        glBindVertexArray(0);
        std::printf("impostor proxy (overdraw 4, 854x480): llvmpipe %.2f ms -> est. Mali-G52 MC2 %.2f ms\n", best,
                    best * std::max(kAlu, kTex));
    }
    CHECK(gl::check("calibration"));
}
