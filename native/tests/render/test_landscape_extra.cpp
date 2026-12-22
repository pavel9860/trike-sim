// Extra landscape views (villages, roads, bridges, lakes, airfield furniture, low sun) with per-tier budgets.
#include <sys/stat.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>
#include "gl_fixture.h"
#include "render/renderer.h"
#include "render/sky/atmosphere.h"
#include "render/terrain/terrain_scene.h"
#include "render/terrain/water.h"
#include "test_7a_world.h"

using namespace trike;
using namespace trike::render;

namespace {

struct Shot {
    std::string name;
    double n, e, agl;          // camera
    double tn, te, tagl;       // look-at point
    double sunElev = 32.0, sunAz = 215.0;
};

double ground(const World& w, double n, double e) { return std::max(w.terrain().height(n, e), 0.0); }

std::vector<Shot> shots(const World& w) {
    std::vector<Shot> s;
    s.push_back({"field_club", -20, -60, 6, 60, 40, 2});
    s.push_back({"field_50m", -200, -450, 50, 30, 0, 0});
    s.push_back({"field_300m", -500, -700, 300, 100, 100, 0});
    s.push_back({"field_lowsun", 0, -300, 4, 0, 300, 2, 7.0, 262.0});
    if (!w.villages().empty()) {
        const Village& v = w.villages()[1];
        s.push_back({"village_60m", v.n - 260, v.e - 200, 70, v.n, v.e, 5});
        s.push_back({"village_ground", v.n - 90, v.e - 60, 8, v.n, v.e, 5});
    }
    if (!w.bridges().empty()) {
        const Bridge& b = w.bridges()[0];
        s.push_back({"bridge", double(b.n) - 70, double(b.e) - 55, 18, b.n, b.e, 2});
    }
    if (!w.lakes().empty()) {
        const Lake& l = w.lakes()[2];
        s.push_back({"lake_120m", double(l.n) - 550, double(l.e) - 350, 160, l.n, l.e, 0});
    }
    {
        // A forest edge seen from low over open ground.
        const Heightfield& t = w.terrain();
        for (double e = 700; e < 6000; e += 40) {
            const double n = -900.0;
            if (t.surface(n, e) == Surface::Forest && t.surface(n, e + 100) == Surface::Forest) {
                s.push_back({"forest_edge", n - 30, e - 140, 14, n, e + 40, 6});
                break;
            }
        }
    }
    s.push_back({"cascade", 5150, 1600, 110, 5320, 1356, 0});
    s.push_back({"river_top", 5250, 1650, 500, 5300, 1651, 0});
    {
        // Worst case for the near meshes: eye height inside dense forest.
        const Heightfield& t = w.terrain();
        for (double e = 1500; e < 8000; e += 40) {
            bool all = true;
            for (int k = -3; k <= 3; ++k) all = all && t.surface(-900.0 + 30.0 * k, e) == Surface::Forest && t.surface(-900.0, e + 30.0 * k) == Surface::Forest;
            if (all) {
                s.push_back({"inside_forest", -900, e - 40, 12, -900, e + 60, 6});
                break;
            }
        }
    }
    s.push_back({"mountains_900m", 0, 5200, 700, 500, 9000, 300, 14.0, 250.0});
    s.push_back({"inland_1500m", -3000, -1000, 1500, 1000, 1500, 0});
    s.push_back({"river_50m", -316.877 - 250, 1132.3 - 150, 55, -316.877, 1132.3, 0});
    return s;
}

}  // namespace

TEST_CASE("landscape: extra views stay inside the budget (screenshots)") {
    REQUIRE(test::context().valid());
    ::mkdir(test::outDir(), 0755);
    const World& w = test::sceneWorld();
    constexpr int kW = 1280, kH = 720;
    OffscreenTarget target;
    REQUIRE(target.create(kW, kH, GL_RGBA8, 0));
    const char* tierEnv = std::getenv("LAND_TIER");
    const Quality q = !tierEnv ? Quality::Medium : (tierEnv[0] == 'L' ? Quality::Low : (tierEnv[0] == 'H' ? Quality::High : Quality::Medium));
    Renderer r;
    std::string log;
    QualitySettings qs = QualitySettings::preset(q);
    qs.renderScale = qs.maxRenderScale = 1.0f;
    REQUIRE_MESSAGE(r.init(kW, kH, qs, &log), log);
    TerrainScene scene;
    const auto t0 = std::chrono::steady_clock::now();
    REQUIRE_MESSAGE(scene.init(r, w, SceneQuality::preset(q), 7, &log), log);
    std::printf("extra scene init %.0f ms\n", std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
    scene.water().setWind(4.0f, 1.0f);
    for (const Shot& s : shots(w)) {
        const Vec3 p{s.n, s.e, -(ground(w, s.n, s.e) + s.agl)};
        const Vec3 t{s.tn, s.te, -(ground(w, s.tn, s.te) + s.tagl)};
        const Vec3 d = t - p;
        Camera cam;
        cam.setLens(float(55.0 * kDeg), float(kW) / float(kH), 0.3f, 80000.0f);
        cam.setPoseEuler(p, std::atan2(d.y, d.x), std::atan2(-d.z, std::hypot(d.x, d.y)));
        FrameParams fp;
        fp.sunDir = sunDirectionFromAngles(float(s.sunElev * kDeg), float(s.sunAz * kDeg));
        fp.timeSec = 12.0f;
        for (int i = 0; i < 2; ++i) {
            r.beginFrame(cam, fp);
            scene.prepare(r, cam, fp);
            r.endFrame(target.fbo().id());
        }
        glFinish();
        const FrameStats fs = r.stats();
        const VegetationStats vs = scene.vegetation().stats();
        std::printf("extra %-16s draws %3d (land %2d shadow %2d) tris %7lld | terrain %6lld trees mesh %4d imp %5d shadow %4d | prepare %.2f ms\n",
                    s.name.c_str(), fs.drawCalls, scene.stats().draws, scene.stats().shadowDraws, fs.triangles,
                    scene.terrain().stats().triangles, vs.meshTrees, vs.impostors, vs.shadowTrees, scene.stats().prepareMs);
        CHECK(fs.drawCalls <= 90);
        if (q == Quality::Medium) CHECK(fs.triangles <= 230000);
        CHECK(target.savePng(std::string(test::outDir()) + "/land_" + s.name + ".png"));
    }
    CHECK(gl::check("landscape extra"));
}

TEST_CASE("landscape: rivers have no gaps and stay above the terrain at LOD0-2") {
    const World& w = test::sceneWorld();
    TerrainData d;
    d.build(w, 16, 7);
    const TerrainDomain& dom = d.domain();
    const InlandMesh m = buildInlandMesh(w, d);
    // Rendered height of the grid mesh at a LOD with `step` texels between vertices.
    const auto rendered = [&](double n, double e, float step) {
        const float u = float(dom.uOf(e)), v = float(dom.vOf(n));
        const float u0 = std::floor(u / step) * step, v0 = std::floor(v / step) * step;
        const float fu = (u - u0) / step, fv = (v - v0) / step;
        const float a = d.height(u0, v0), b = d.height(u0 + step, v0);
        const float c = d.height(u0, v0 + step), e1 = d.height(u0 + step, v0 + step);
        return (a * (1 - fu) + b * fu) * (1 - fv) + (c * (1 - fu) + e1 * fu) * fv;
    };
    const float lift[3] = {0.0f, waterDepthLift(1500.0f), waterDepthLift(3200.0f)};
    int segments = 0, lakeSegments = 0, dry[3] = {0, 0, 0}, gaps = 0, uncovered = 0;
    float worstLod2 = 0.0f, worstLod1 = 0.0f;
    std::vector<uint8_t> quad;
    for (size_t r = 0; r < w.rivers().size(); ++r) {
        const River& river = w.rivers()[r];
        REQUIRE(m.segments[r].size() + 1 == river.v.size());
        for (size_t i = 0; i + 1 < river.v.size(); ++i) {
            const int kind = m.segments[r][i];
            if (kind == 3) continue;
            ++segments;
            if (kind == 2) { ++lakeSegments; continue; }
            if (kind != 1) ++gaps;
            for (int k = 0; k <= 4; ++k) {
                const float t = float(k) / 4.0f;
                const double n = river.v[i].n + (river.v[i + 1].n - river.v[i].n) * t;
                const double e = river.v[i].e + (river.v[i + 1].e - river.v[i].e) * t;
                const float level = m.levels[r][i] + (m.levels[r][i + 1] - m.levels[r][i]) * t;
                for (int l = 0; l < 3; ++l) {
                    const float over = rendered(n, e, float(1 << l)) - (level + lift[l]);
                    if (over > 0.0f) ++dry[l];
                    if (l == 2) worstLod2 = std::max(worstLod2, over);
                    if (l == 1) worstLod1 = std::max(worstLod1, over);
                }
            }
        }
    }
    // Lake segments: every end point must lie under a lake quad.
    for (size_t r = 0; r < w.rivers().size(); ++r)
        for (size_t i = 0; i + 1 < w.rivers()[r].v.size(); ++i) {
            if (m.segments[r][i] != 2) continue;
            const RiverVertex& p = w.rivers()[r].v[i];
            const float u = float(dom.uOf(p.e)), v = float(dom.vOf(p.n));
            bool hit = false;
            for (size_t q = 0; q + 6 <= m.indices.size() && !hit; q += 6) {
                const InlandVertex &a = m.verts[m.indices[q]], &b = m.verts[m.indices[q + 4]];
                hit = a.side == 0.0f && u >= a.u && u <= b.u && v >= a.v && v <= b.v;
            }
            if (!hit) ++uncovered;
        }
    std::printf("rivers: %d segments (%d inside lakes, %d uncovered), gaps %d, samples under terrain LOD0 %d LOD1 %d LOD2 %d (worst %.2f m, LOD1 worst %.2f m), %zu tris\n",
                segments, lakeSegments, uncovered, gaps, dry[0], dry[1], dry[2], double(worstLod2), double(worstLod1), m.indices.size() / 3);
    CHECK(gaps == 0);
    CHECK(uncovered == 0);
    CHECK(dry[0] == 0);
    CHECK(dry[1] == 0);
    CHECK(dry[2] == 0);
}
