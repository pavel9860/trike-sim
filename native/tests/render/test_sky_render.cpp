#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <initializer_list>
#include <string>
#include <vector>
#include "gl_fixture.h"
#include "render/renderer.h"

using namespace trike;
using namespace trike::render;

namespace {

constexpr int kW = 640, kH = 360;

struct Rgb { double r = 0, g = 0, b = 0; };

// Mean sRGB colour (0..1) of a pixel rectangle; y measured from the image top.
Rgb meanRect(const std::vector<uint8_t>& px, int w, int h, int x0, int y0, int x1, int y1) {
    Rgb m;
    long n = 0;
    for (int y = y0; y < y1; ++y)
        for (int x = x0; x < x1; ++x) {
            const uint8_t* p = &px[(size_t(h - 1 - y) * size_t(w) + size_t(x)) * 4];
            m.r += p[0]; m.g += p[1]; m.b += p[2];
            ++n;
        }
    m.r /= 255.0 * double(n); m.g /= 255.0 * double(n); m.b /= 255.0 * double(n);
    return m;
}

// Simple camera-relative mesh feature (example of a render part B feature): coloured quads.
class QuadsFeature final : public IRenderFeature {
public:
    struct Quad { Vec3 centerNed; Vec3 axisU, axisV; Vec3f albedo; };
    std::vector<Quad> quads;
    const char* name() const override { return "test_quads"; }
    uint32_t passMask() const override { return 1u << uint32_t(Pass::Opaque); }
    bool init(Renderer&, std::string* log) override {
        if (!shaderlib::buildProgram(prog_, "test_mesh", shaderlib::kTestMeshVS, shaderlib::kTestMeshFS, "", log))
            return false;
        vbo_.create(GL_ARRAY_BUFFER, 64 * 6 * 6 * sizeof(float), nullptr, GL_DYNAMIC_DRAW);
        vao_.create();
        vao_.attrib(0, vbo_, 3, GL_FLOAT, false, 24, 0);
        vao_.attrib(1, vbo_, 3, GL_FLOAT, false, 24, 12);
        glBindVertexArray(0);
        return true;
    }
    void draw(const FrameContext& ctx) override {
        ctx.state.depth(true, true, ctx.renderer.sceneDepthFunc());
        ctx.state.blend(gl::Blend::Off);
        ctx.state.cull(gl::Cull::Off);
        ctx.state.useProgram(prog_.id());
        ctx.state.bindVertexArray(vao_.id());
        for (const Quad& q : quads) {
            float v[36];
            const Vec3 c[4] = {q.centerNed - q.axisU - q.axisV, q.centerNed + q.axisU - q.axisV,
                               q.centerNed + q.axisU + q.axisV, q.centerNed - q.axisU + q.axisV};
            const Vec3f nrm = normalize(nedToRender(cross(q.axisV, q.axisU)));
            const int order[6] = {0, 1, 2, 0, 2, 3};
            for (int i = 0; i < 6; ++i) {
                const Vec3f p = ctx.camera.relative(c[order[i]]);
                v[i * 6 + 0] = p.x; v[i * 6 + 1] = p.y; v[i * 6 + 2] = p.z;
                v[i * 6 + 3] = nrm.x; v[i * 6 + 4] = nrm.y; v[i * 6 + 5] = nrm.z;
            }
            vbo_.update(0, sizeof v, v, true);
            glUniform3f(prog_.loc("uAlbedo"), q.albedo.x, q.albedo.y, q.albedo.z);
            glDrawArrays(GL_TRIANGLES, 0, 6);
            ctx.renderer.countDraw(2);
        }
    }

private:
    gl::Program prog_;
    gl::Buffer vbo_;
    gl::VertexArray vao_;
};

struct Shot {
    std::vector<uint8_t> px;
    FrameStats stats;
};

QualitySettings settings(Quality q, DepthMode depth = DepthMode::ReversedZ) {
    QualitySettings s = QualitySettings::preset(q);
    s.renderScale = 1.0f;
    s.maxRenderScale = 1.0f;
    s.depth = depth;
    return s;
}

Shot renderFrames(Renderer& r, const Camera& cam, const FrameParams& fp, OffscreenTarget& out, int frames = 1) {
    Shot s;
    for (int i = 0; i < frames; ++i) {
        r.beginFrame(cam, fp);
        r.endFrame(out.fbo().id());
    }
    r.timer().flushBlocking();
    out.read(s.px);
    s.stats = r.stats();
    return s;
}

Camera skyCamera(float sunAzimuth, float pitchDeg, int w = kW, int h = kH) {
    Camera c;
    c.setLens(float(60.0 * kDeg), float(w) / float(h), 0.2f, 30000.0f);
    c.setPoseEuler({0, 0, -500}, sunAzimuth, pitchDeg * kDeg);
    return c;
}

std::string out(const char* name) { return std::string(test::outDir()) + "/" + name; }

double relErr(double a, double b) { return std::fabs(a - b) / std::max(std::fabs(b), 1e-6); }

}  // namespace

TEST_CASE("sky: GPU sky-view and aerial-perspective LUTs match the CPU reference") {
    REQUIRE(test::context().valid());
    QualitySettings q = settings(Quality::High);
    q.lut.apSteps = 32;
    Renderer r;
    std::string log;
    REQUIRE_MESSAGE(r.init(kW, kH, q, &log), log);
    REQUIRE(r.sky().gpuLuts());
    const Camera cam = skyCamera(0.3f, 5.0f);
    FrameParams fp;
    fp.sunDir = sunDirectionFromAngles(float(20 * kDeg), 0.3f);
    r.beginFrame(cam, fp);
    glFinish();
    const LutConfig& lc = r.sky().atmosphere().config();
    const float rKm = r.frameBlock().atmo[2];

    gl::Framebuffer fb;
    fb.create();
    fb.attachColor(r.sky().skyViewTex());
    REQUIRE(fb.complete());
    std::vector<float> gpu(size_t(lc.skyW * lc.skyH * 4)), cpu;
    glReadPixels(0, 0, lc.skyW, lc.skyH, GL_RGBA, GL_FLOAT, gpu.data());
    r.sky().atmosphere().computeSkyView(rKm, normalize(fp.sunDir).y, cpu);
    std::vector<double> errs;
    for (size_t i = 0; i < gpu.size(); i += 4)
        for (int c = 0; c < 3; ++c)
            if (cpu[i + size_t(c)] > 1e-4f) errs.push_back(relErr(gpu[i + size_t(c)], cpu[i + size_t(c)]));
    std::sort(errs.begin(), errs.end());
    const double med = errs[errs.size() / 2], p99 = errs[errs.size() * 99 / 100];
    MESSAGE("sky-view GPU vs CPU relative error: median " << med << ", p99 " << p99 << " (" << errs.size() << " samples)");
    CHECK(med < 0.01);
    CHECK(p99 < 0.05);

    std::vector<float> apCpu;
    r.sky().atmosphere().computeAerialPerspective(rKm, normalize(fp.sunDir), cam.forward(), cam.right(), cam.up(),
                                                  cam.tanHalfX(), cam.tanHalfY(), apCpu);
    std::vector<float> layer(size_t(lc.apW * lc.apH * 4));
    double maxT = 0.0;
    std::vector<double> apErr;
    for (int z = 0; z < lc.apD; ++z) {
        gl::Framebuffer lf;
        lf.create();
        lf.attachColor(r.sky().aerialTex(), 0, 0, z);
        REQUIRE(lf.complete());
        glReadPixels(0, 0, lc.apW, lc.apH, GL_RGBA, GL_FLOAT, layer.data());
        for (int i = 0; i < lc.apW * lc.apH; ++i) {
            const float* g = &layer[size_t(i) * 4];
            const float* c = &apCpu[(size_t(z) * size_t(lc.apW * lc.apH) + size_t(i)) * 4];
            maxT = std::max(maxT, double(std::fabs(g[3] - c[3])));
            if (c[2] > 1e-4f) apErr.push_back(relErr(g[2], c[2]));
        }
    }
    std::sort(apErr.begin(), apErr.end());
    MESSAGE("aerial GPU vs CPU: max |dT| " << maxT << ", in-scatter median rel " << apErr[apErr.size() / 2]
                                           << ", p99 " << apErr[apErr.size() * 99 / 100]);
    CHECK(maxT < 0.02);
    CHECK(apErr[apErr.size() / 2] < 0.03);
    CHECK(apErr[apErr.size() * 99 / 100] < 0.12);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    CHECK(gl::check("lut compare"));
}

TEST_CASE("sky: golden statistics at sun elevation 60, 10, 2 deg (PNG in /tmp/render_out)") {
    REQUIRE(test::context().valid());
    Renderer r;
    std::string log;
    REQUIRE_MESSAGE(r.init(kW, kH, settings(Quality::Medium), &log), log);
    OffscreenTarget target;
    REQUIRE(target.create(kW, kH, GL_RGBA8, 0));
    struct Case { float elev; const char* file; Rgb upper, nearSunHorizon; double br; float ev; };
    Case cases[] = {{60.0f, "sky_sun60.png", {}, {}, 0, 0}, {10.0f, "sky_sun10.png", {}, {}, 0, 0},
                    {2.0f, "sky_sun02.png", {}, {}, 0, 0}};
    const float az = float(135.0 * kDeg);
    for (Case& c : cases) {
        const Camera cam = skyCamera(az, 15.0f);
        FrameParams fp;
        fp.sunDir = sunDirectionFromAngles(float(c.elev * kDeg), az);
        const Shot s = renderFrames(r, cam, fp, target);
        CHECK(target.savePng(out(c.file)));
        c.upper = meanRect(s.px, kW, kH, 0, 0, kW, kH / 2);
        // Horizon band (camera pitched 15 deg, vfov 60 deg => horizon 0.232 * H below centre), centred on the sun.
        const int hy = int(kH * (0.5 + 0.5 * std::tan(15.0 * kDeg) / std::tan(30.0 * kDeg)));
        c.nearSunHorizon = meanRect(s.px, kW, kH, kW / 2 - 60, hy - 25, kW / 2 + 60, hy - 3);
        c.br = c.upper.b / std::max(c.upper.r, 1e-3);
        c.ev = s.stats.ev100;
        std::printf("sun %4.1f deg: upper mean sRGB (%.3f %.3f %.3f) B/R %.2f | horizon@sun (%.3f %.3f %.3f) | EV100 %.2f\n",
                    double(c.elev), c.upper.r, c.upper.g, c.upper.b, c.br, c.nearSunHorizon.r, c.nearSunHorizon.g,
                    c.nearSunHorizon.b, double(c.ev));
    }
    // Physical behaviour: sky is blue at high sun, bluishness drops and the solar horizon reddens as the sun sets,
    // and the auto-exposure EV100 falls with illuminance (sunny-16 ~ EV 15 at high sun).
    CHECK(cases[0].br > 1.6);
    CHECK(cases[0].br > cases[1].br);
    CHECK(cases[1].br > cases[2].br);
    CHECK(cases[2].nearSunHorizon.r > cases[2].nearSunHorizon.b);
    CHECK(cases[0].nearSunHorizon.b > cases[0].nearSunHorizon.r);
    CHECK(cases[0].ev == doctest::Approx(15.0).epsilon(0.08));
    CHECK(cases[0].ev > cases[1].ev);
    CHECK(cases[1].ev > cases[2].ev);
    // Golden regression statistics (recorded on Mesa llvmpipe; tolerance 0.04 in sRGB units).
    const Rgb golden[3] = {{0.188, 0.328, 0.524}, {0.560, 0.689, 0.811}, {0.850, 0.869, 0.910}};
    for (int i = 0; i < 3; ++i) {
        INFO("case " << i);
        CHECK(std::fabs(cases[i].upper.r - golden[i].r) < 0.04);
        CHECK(std::fabs(cases[i].upper.g - golden[i].g) < 0.04);
        CHECK(std::fabs(cases[i].upper.b - golden[i].b) < 0.04);
    }
    // Anti-solar view at 10 deg for the report.
    {
        const Camera cam = skyCamera(az + float(kPi), 15.0f);
        FrameParams fp;
        fp.sunDir = sunDirectionFromAngles(float(10.0 * kDeg), az);
        renderFrames(r, cam, fp, target);
        CHECK(target.savePng(out("sky_sun10_antisolar.png")));
    }
    CHECK(gl::check("golden"));
}

TEST_CASE("sky: CPU-LUT fallback, HDR target and dynamic resolution agree with the default path") {
    REQUIRE(test::context().valid());
    OffscreenTarget target;
    REQUIRE(target.create(kW, kH, GL_RGBA8, 0));
    const float az = float(200.0 * kDeg);
    const Camera cam = skyCamera(az, 10.0f);
    FrameParams fp;
    fp.sunDir = sunDirectionFromAngles(float(25.0 * kDeg), az);
    fp.ditherLsb = 0.0f;
    std::string log;
    Renderer base;
    REQUIRE_MESSAGE(base.init(kW, kH, settings(Quality::Medium), &log), log);
    const Rgb m0 = meanRect(renderFrames(base, cam, fp, target).px, kW, kH, 0, 0, kW, kH);
    base.shutdown();

    QualitySettings cpuQ = settings(Quality::Medium);
    cpuQ.gpuLuts = false;
    Renderer cpuR;
    REQUIRE_MESSAGE(cpuR.init(kW, kH, cpuQ, &log), log);
    CHECK_FALSE(cpuR.sky().gpuLuts());
    const Shot cs = renderFrames(cpuR, cam, fp, target);
    const Rgb m1 = meanRect(cs.px, kW, kH, 0, 0, kW, kH);
    MESSAGE("CPU LUT path: sky-view " << cpuR.sky().lastSkyViewCpuMs() << " ms, aerial "
                                      << cpuR.sky().lastAerialCpuMs() << " ms per update (host CPU)");
    cpuR.shutdown();

    Renderer hdr;
    REQUIRE_MESSAGE(hdr.init(kW, kH, settings(Quality::High), &log), log);
    CHECK(hdr.hdr());
    const Rgb m2 = meanRect(renderFrames(hdr, cam, fp, target).px, kW, kH, 0, 0, kW, kH);
    CHECK(target.savePng(out("sky_hdr_high.png")));
    hdr.shutdown();

    QualitySettings dq = settings(Quality::Medium);
    dq.renderScale = 0.5f;
    Renderer dyn;
    REQUIRE_MESSAGE(dyn.init(kW, kH, dq, &log), log);
    const Shot ds = renderFrames(dyn, cam, fp, target);
    CHECK(ds.stats.renderW == kW / 2);
    CHECK(ds.stats.renderH == kH / 2);
    const Rgb m3 = meanRect(ds.px, kW, kH, 0, 0, kW, kH);
    CHECK(target.savePng(out("sky_scale050.png")));
    dyn.setRenderScale(2.0f);
    CHECK(dyn.renderScale() == doctest::Approx(1.0));
    CHECK(dyn.suggestRenderScale(33.3, 16.7) < 1.0f);
    CHECK(dyn.suggestRenderScale(8.0, 16.7) == doctest::Approx(1.0));

    std::printf("mean sRGB: gpu-lut (%.3f %.3f %.3f) cpu-lut (%.3f %.3f %.3f) hdr (%.3f %.3f %.3f) scale0.5 (%.3f %.3f %.3f)\n",
                m0.r, m0.g, m0.b, m1.r, m1.g, m1.b, m2.r, m2.g, m2.b, m3.r, m3.g, m3.b);
    for (const Rgb& m : {m1, m3}) {
        CHECK(std::fabs(m.r - m0.r) < 0.015);
        CHECK(std::fabs(m.g - m0.g) < 0.015);
        CHECK(std::fabs(m.b - m0.b) < 0.015);
    }
    // HDR path tone-maps after a half-float target and uses the High LUT sizes: same look within 0.03.
    CHECK(std::fabs(m2.r - m0.r) < 0.03);
    CHECK(std::fabs(m2.g - m0.g) < 0.03);
    CHECK(std::fabs(m2.b - m0.b) < 0.03);
    CHECK(gl::check("paths"));
}

TEST_CASE("sky: depth strategies resolve surfaces 2 m apart at 10 km (log and reversed-Z; standard fails)") {
    REQUIRE(test::context().valid());
    OffscreenTarget target;
    REQUIRE(target.create(kW, kH, GL_RGBA8, 0));
    Camera cam;
    cam.setLens(float(60.0 * kDeg), float(kW) / float(kH), 0.2f, 30000.0f);
    cam.setPoseEuler({0, 0, -300}, 0.0, 0.0);
    FrameParams fp;
    fp.sunDir = sunDirectionFromAngles(float(40.0 * kDeg), float(kPi));  // sun behind the camera
    fp.aerialPerspective = false;
    for (DepthMode m : {DepthMode::Logarithmic, DepthMode::ReversedZ, DepthMode::Standard}) {
        Renderer r;
        std::string log;
        REQUIRE_MESSAGE(r.init(kW, kH, settings(Quality::Medium, m), &log), log);
        QuadsFeature quads;
        // Green (near, drawn first) at 9998 m, red (far, drawn second) at 10000 m; both 2 km wide.
        quads.quads.push_back({{9998, 0, -300}, {0, 1000, 0}, {0, 0, 1000}, {0.05f, 0.6f, 0.05f}});
        quads.quads.push_back({{10000, 0, -300}, {0, 1000, 0}, {0, 0, 1000}, {0.6f, 0.05f, 0.05f}});
        REQUIRE(r.addFeature(&quads, &log));
        const Shot s = renderFrames(r, cam, fp, target);
        const Rgb c = meanRect(s.px, kW, kH, kW / 2 - 20, kH / 2 - 20, kW / 2 + 20, kH / 2 + 20);
        const char* name = m == DepthMode::Logarithmic ? "log" : (m == DepthMode::ReversedZ ? "reversed" : "standard");
        std::printf("depth %-9s centre (%.3f %.3f %.3f) -> %s\n", name, c.r, c.g, c.b, c.g > c.r ? "near surface wins" : "WRONG surface");
        if (m != DepthMode::Standard) CHECK(c.g > c.r * 2.0);
        if (m == DepthMode::Standard) CHECK(c.r > c.g);  // documents the failure mode the decision avoids
        target.savePng(out(m == DepthMode::Logarithmic ? "depth_log.png"
                                                       : (m == DepthMode::ReversedZ ? "depth_reversed.png" : "depth_standard.png")));
    }
    CHECK(gl::check("depth"));
}

TEST_CASE("sky: aerial perspective fades distant surfaces toward the horizon sky (scene PNG)") {
    REQUIRE(test::context().valid());
    OffscreenTarget target;
    REQUIRE(target.create(kW, kH, GL_RGBA8, 0));
    Renderer r;
    std::string log;
    REQUIRE_MESSAGE(r.init(kW, kH, settings(Quality::Medium), &log), log);
    QuadsFeature quads;
    const double alt = 300.0;
    // Ground plane (60 km square) and dark grey panels at 0.3, 2, 6, 15 km along the view (North).
    quads.quads.push_back({{15000, 0, 0}, {0, 30000, 0}, {30000, 0, 0}, {0.12f, 0.16f, 0.08f}});
    const double dists[4] = {300, 2000, 6000, 15000};
    const double east[4] = {-0.33, -0.11, 0.11, 0.33};
    for (int i = 0; i < 4; ++i) {
        const double d = dists[i], hw = d * 0.05;
        quads.quads.push_back({{d, east[i] * d * std::tan(0.5236) * 1.6, -alt - 0.0 + hw * 0.2},
                               {0, hw, 0}, {0, 0, hw}, {0.08f, 0.08f, 0.08f}});
    }
    REQUIRE(r.addFeature(&quads, &log));
    Camera cam;
    cam.setLens(float(60.0 * kDeg), float(kW) / float(kH), 0.2f, 30000.0f);
    cam.setPoseEuler({0, 0, -alt}, 0.0, 0.0);
    FrameParams fp;
    fp.sunDir = sunDirectionFromAngles(float(35.0 * kDeg), float(150.0 * kDeg));
    const Shot s = renderFrames(r, cam, fp, target);
    CHECK(target.savePng(out("scene_aerial_perspective.png")));
    double prevL = -1.0;
    for (int i = 0; i < 4; ++i) {
        const Vec3f p = cam.relative(quads.quads[size_t(i + 1)].centerNed);
        const Vec3f ndc = cam.viewProj().transformPoint(p);
        const int px = int((ndc.x * 0.5f + 0.5f) * kW), py = int((0.5f - ndc.y * 0.5f) * kH);
        const Rgb c = meanRect(s.px, kW, kH, px - 2, py - 2, px + 3, py + 3);
        const double L = 0.2126 * c.r + 0.7152 * c.g + 0.0722 * c.b;
        std::printf("panel at %6.0f m: sRGB (%.3f %.3f %.3f) L %.3f\n", dists[i], c.r, c.g, c.b, L);
        CHECK(L > prevL);  // farther dark panel => more in-scattered light
        if (dists[i] >= 2000) CHECK(c.b >= c.r);  // distant haze is bluish; the 300 m panel is albedo-dominated
        prevL = L;
    }
    const Rgb horizonSky = meanRect(s.px, kW, kH, kW / 2 - 40, kH / 2 - 30, kW / 2 + 40, kH / 2 - 20);
    std::printf("horizon sky sRGB (%.3f %.3f %.3f), draws %d\n", horizonSky.r, horizonSky.g, horizonSky.b, s.stats.drawCalls);
    CHECK(s.stats.drawCalls == 5 + 1 + 1);
    CHECK(gl::check("aerial scene"));
}

TEST_CASE("sky: frame timing per quality preset at 1280x720 output (llvmpipe = CPU rasteriser)") {
    REQUIRE(test::context().valid());
    const int W = 1280, H = 720;
    OffscreenTarget target;
    REQUIRE(target.create(W, H, GL_RGBA8, 0));
    for (Quality q : {Quality::Low, Quality::Medium, Quality::High}) {
        Renderer r;
        std::string log;
        QualitySettings qs = QualitySettings::preset(q);
        REQUIRE_MESSAGE(r.init(W, H, qs, &log), log);
        const Camera cam = skyCamera(1.0f, 8.0f, W, H);
        FrameParams fp;
        fp.sunDir = sunDirectionFromAngles(float(30.0 * kDeg), 1.2f);
        const int frames = 12;
        std::array<double, kPassCount + 1> acc{};
        double frameAcc = 0.0, cpuAcc = 0.0;
        for (int i = 0; i < frames; ++i) {
            fp.timeSec = float(i) / 60.0f;
            r.beginFrame(cam, fp);
            r.endFrame(target.fbo().id());
            glFinish();
            r.timer().flushBlocking();
            if (i < 2) continue;  // warm-up
            for (size_t k = 0; k < acc.size(); ++k) acc[k] += r.stats().passMs[k];
            frameAcc += r.stats().frameMs;
            cpuAcc += r.stats().cpuFrameMs;
        }
        const double n = frames - 2;
        const FrameStats& st = r.stats();
        std::printf("quality %d: render %dx%d (scale %.2f) gpuTimer=%d | luts %.2f | opaque %.2f | sky %.2f | transp %.2f | post %.2f | ui %.2f | frame %.2f ms | cpu submit %.2f ms\n",
                    int(q), st.renderW, st.renderH, double(st.renderScale), int(st.gpuTimer), acc[size_t(kTimerLuts)] / n,
                    acc[0] / n, acc[1] / n, acc[2] / n, acc[3] / n, acc[4] / n, frameAcc / n, cpuAcc / n);
        CHECK(frameAcc / n < 2000.0);
        CHECK(st.drawCalls == 2);
    }
    CHECK(gl::check("timing"));
}
