// Render part 7a GL tests on the headless context: program compile/link per tier and depth mode, draw and triangle
// budgets (docs/render.md), screenshots at the home airfield, over the hills and at the coast, CPU timings.
#include <sys/stat.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>
#include "gl_fixture.h"
#include "render/renderer.h"
#include "render/sky/atmosphere.h"
#include "render/terrain/terrain_scene.h"
#include "test_7a_world.h"

using namespace trike;
using namespace trike::render;

namespace {

constexpr int kW = 1280, kH = 720;

QualitySettings settings(Quality q, DepthMode depth) {
    QualitySettings s = QualitySettings::preset(q);
    s.renderScale = 1.0f;
    s.maxRenderScale = 1.0f;
    s.depth = depth;
    return s;
}

struct View {
    const char* name;
    Vec3 pos;
    double heading, pitch;
};

double ground(const World& w, double n, double e) { return std::max(w.terrain().height(n, e), 0.0); }

// Home airfield (eye 1.7 m above the threshold, looking down the runway), 300 m AGL over the highest hills of a
// 7 km square east of the field, 1500 m over the sea west of the coast looking inland at the mountains.
std::vector<View> views(const World& w) {
    std::vector<View> v;
    const Airfield& af = w.airfield();
    const double n0 = af.n - 280.0 * std::cos(af.heading), e0 = af.e - 280.0 * std::sin(af.heading);
    v.push_back({"airfield", {n0, e0, -(ground(w, n0, e0) + 1.7)}, af.heading, -1.0 * kDeg});
    double bn = 0, be = 0, bh = -1;
    for (double n = 0; n <= 7000; n += 200)
        for (double e = 1000; e <= 8000; e += 200)
            if (ground(w, n, e) > bh) { bh = ground(w, n, e); bn = n; be = e; }
    const double hn = bn - 2500.0, he = be - 2500.0;
    v.push_back({"hills_300m", {hn, he, -(ground(w, hn, he) + 300.0)}, std::atan2(be - he, bn - hn), -8.0 * kDeg});
    v.push_back({"coast_1500m", {500.0, -8500.0, -1500.0}, 80.0 * kDeg, -9.0 * kDeg});
    return v;
}

Camera makeCamera(const View& v) {
    Camera c;
    c.setLens(float(55.0 * kDeg), float(kW) / float(kH), 0.3f, 80000.0f);
    c.setPoseEuler(v.pos, v.heading, v.pitch);
    return c;
}

FrameParams sunParams() {
    FrameParams fp;
    fp.sunDir = sunDirectionFromAngles(float(32.0 * kDeg), float(215.0 * kDeg));
    return fp;
}

struct Frame {
    FrameStats fs;
    SceneStats ss;
    TerrainStats ts;
    VegetationStats vs;
    WaterStats ws;
};

Frame renderView(Renderer& r, TerrainScene& scene, const Camera& cam, const FrameParams& fp, OffscreenTarget& out,
                 int frames = 2) {
    Frame f;
    for (int i = 0; i < frames; ++i) {
        r.beginFrame(cam, fp);
        scene.prepare(r, cam, fp);
        r.endFrame(out.fbo().id());
    }
    glFinish();
    f.fs = r.stats();
    f.ss = scene.stats();
    f.ts = scene.terrain().stats();
    f.vs = scene.vegetation().stats();
    f.ws = scene.water().stats();
    return f;
}

struct ImageStats { double meanTop = 0, meanBottom = 0, stdev = 0; int distinct = 0; };

ImageStats imageStats(const std::vector<uint8_t>& px, int w, int h) {
    ImageStats s;
    std::vector<int> hist(4096, 0);
    double sum = 0, sum2 = 0;
    long n = 0;
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) {
            const uint8_t* p = &px[(size_t(y) * size_t(w) + size_t(x)) * 4];
            const double l = (0.2126 * p[0] + 0.7152 * p[1] + 0.0722 * p[2]) / 255.0;
            sum += l; sum2 += l * l; ++n;
            (y >= h / 2 ? s.meanTop : s.meanBottom) += l;  // GL rows are bottom-up
            ++hist[size_t((p[0] >> 4) << 8 | (p[1] >> 4) << 4 | (p[2] >> 4))];
        }
    s.meanTop /= double(n) / 2.0;
    s.meanBottom /= double(n) / 2.0;
    const double m = sum / double(n);
    s.stdev = std::sqrt(std::max(sum2 / double(n) - m * m, 0.0));
    for (int c : hist) s.distinct += c > 20 ? 1 : 0;
    return s;
}

const char* tierName(Quality q) { return q == Quality::Low ? "Low" : (q == Quality::Medium ? "Medium" : "High"); }

}  // namespace

TEST_CASE("7a scene: programs link, draw and triangle budgets per tier, screenshots (headless)") {
    REQUIRE(test::context().valid());
    ::mkdir(test::outDir(), 0755);
    const World& w = test::sceneWorld();
    const std::vector<View> vs = views(w);
    OffscreenTarget target;
    REQUIRE(target.create(kW, kH, GL_RGBA8, 0));
    std::printf("7a views: airfield (%.0f, %.0f) heading %.1f deg; hills (%.0f, %.0f, %.0f m) ; coast (%.0f, %.0f)\n",
                vs[0].pos.x, vs[0].pos.y, vs[0].heading / kDeg, vs[1].pos.x, vs[1].pos.y, -vs[1].pos.z, vs[2].pos.x,
                vs[2].pos.y);
    for (Quality q : {Quality::Low, Quality::Medium, Quality::High}) {
        Renderer r;
        std::string log;
        REQUIRE_MESSAGE(r.init(kW, kH, settings(q, DepthMode::ReversedZ), &log), log);
        TerrainScene scene;
        REQUIRE_MESSAGE(scene.init(r, w, SceneQuality::preset(q), 7, &log), log);
        const FrameParams fp = sunParams();
        std::printf("7a %-6s depth %s, trees %zu, impostor bake %.1f ms, A2C %d\n", tierName(q),
                    r.quality().depth == DepthMode::ReversedZ ? "reversed-Z" : "log", scene.vegetation().treeCount(),
                    scene.vegetation().stats().bakeMs, int(scene.vegetation().alphaToCoverage()));
        for (const View& v : vs) {
            const Camera cam = makeCamera(v);
            const Frame f = renderView(r, scene, cam, fp, target);
            std::printf("  %-11s draws %3d (7a %2d, shadow %2d) tris %7lld | terrain nodes %3d tris %6lld | trees mesh %4d "
                        "imp %5d shadow %4d cells %3d | water tris %6lld | CPU ms: select %.3f terrain submit %.3f "
                        "veg gather %.3f veg submit %.3f prepare(all, incl. shadow pass) %.3f\n",
                        v.name, f.fs.drawCalls, f.ss.draws, f.ss.shadowDraws, f.fs.triangles, f.ts.nodes, f.ts.triangles,
                        f.vs.meshTrees, f.vs.impostors, f.vs.shadowTrees, f.vs.visibleCells, f.ws.triangles, f.ts.selectMs,
                        f.ts.submitMs, f.vs.gatherMs, f.vs.submitMs, f.ss.prepareMs);
            CHECK(f.fs.drawCalls <= 150);
            if (q == Quality::Medium) CHECK(f.fs.triangles <= 300000);
            CHECK(f.ts.nodes > 0);
            std::vector<uint8_t> px;
            target.read(px);
            const ImageStats is = imageStats(px, kW, kH);
            std::printf("  %-11s image: mean top %.3f bottom %.3f stdev %.3f colour bins %d\n", v.name, is.meanTop,
                        is.meanBottom, is.stdev, is.distinct);
            CHECK(is.stdev > 0.03);
            CHECK(is.distinct > 40);
            if (q == Quality::Medium) CHECK(target.savePng(std::string(test::outDir()) + "/7a_" + v.name + ".png"));
            if (q != Quality::Medium) {
                CHECK(target.savePng(std::string(test::outDir()) + "/7a_" + v.name + "_" + tierName(q) + ".png"));
            }
        }
        std::printf("  sun visibility (CPU line sweep, %d^2): %.1f ms\n", scene.terrain().data().domain().playCells + 1,
                    scene.terrain().stats().sunVisMs);
        CHECK(gl::check("7a tier"));
    }
}

TEST_CASE("7a scene: logarithmic depth variant (no EXT_clip_control) links and renders") {
    REQUIRE(test::context().valid());
    const World& w = test::sceneWorld();
    const std::vector<View> vs = views(w);
    OffscreenTarget target;
    REQUIRE(target.create(kW, kH, GL_RGBA8, 0));
    Renderer r;
    std::string log;
    REQUIRE_MESSAGE(r.init(kW, kH, settings(Quality::Medium, DepthMode::Logarithmic), &log), log);
    REQUIRE(r.quality().depth == DepthMode::Logarithmic);
    TerrainScene scene;
    REQUIRE_MESSAGE(scene.init(r, w, SceneQuality::preset(Quality::Medium), 7, &log), log);
    const Camera cam = makeCamera(vs[0]);
    const Frame f = renderView(r, scene, cam, sunParams(), target);
    std::vector<uint8_t> px;
    target.read(px);
    const ImageStats is = imageStats(px, kW, kH);
    std::printf("7a log depth airfield: draws %d tris %lld, image stdev %.3f\n", f.fs.drawCalls, f.fs.triangles, is.stdev);
    CHECK(f.fs.drawCalls <= 150);
    CHECK(is.stdev > 0.03);
    CHECK(target.savePng(std::string(test::outDir()) + "/7a_airfield_logdepth.png"));
    CHECK(gl::check("7a log"));
}

TEST_CASE("7a scene: shadow map follows the focus and is exposed to other features") {
    REQUIRE(test::context().valid());
    const World& w = test::sceneWorld();
    const std::vector<View> vs = views(w);
    OffscreenTarget target;
    REQUIRE(target.create(320, 180, GL_RGBA8, 0));
    Renderer r;
    std::string log;
    REQUIRE_MESSAGE(r.init(320, 180, settings(Quality::Medium, DepthMode::ReversedZ), &log), log);
    TerrainScene scene;
    REQUIRE_MESSAGE(scene.init(r, w, SceneQuality::preset(Quality::Medium), 7, &log), log);
    const Camera cam = makeCamera(vs[0]);
    const Vec3 focus = vs[0].pos + Vec3{60.0, 0.0, -20.0};
    scene.setShadowFocus(focus);
    const FrameParams fp = sunParams();
    r.beginFrame(cam, fp);
    scene.prepare(r, cam, fp);
    r.endFrame(target.fbo().id());
    const ShadowMap& sm = scene.shadow();
    REQUIRE(sm.active());
    CHECK(sm.texture().id() != 0);
    CHECK(sm.lastDraws() >= 1);
    // The focus point (camera-relative) projects inside the shadow texture.
    const Vec3f rel = cam.relative(focus);
    const Mat4& m = sm.matrix();
    const float x = m.m[0] * rel.x + m.m[4] * rel.y + m.m[8] * rel.z + m.m[12];
    const float y = m.m[1] * rel.x + m.m[5] * rel.y + m.m[9] * rel.z + m.m[13];
    const float z = m.m[2] * rel.x + m.m[6] * rel.y + m.m[10] * rel.z + m.m[14];
    std::printf("7a shadow: focus -> (%.3f %.3f %.3f), %d draws, %d px, radius %.0f m\n", double(x), double(y),
                double(z), sm.lastDraws(), sm.size(), double(sm.radius()));
    CHECK(std::fabs(x - 0.5f) < 0.1f);
    CHECK(std::fabs(y - 0.5f) < 0.1f);
    CHECK(z > 0.0f);
    CHECK(z < 1.0f);
    // Sun below the horizon: no shadow pass, receivers see the inactive flag.
    FrameParams night = fp;
    night.sunDir = sunDirectionFromAngles(float(-5.0 * kDeg), 0.0f);
    r.beginFrame(cam, night);
    scene.prepare(r, cam, night);
    r.endFrame(target.fbo().id());
    CHECK_FALSE(sm.active());
    CHECK(gl::check("7a shadow"));
}
