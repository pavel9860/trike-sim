// CDLOD terrain CPU tests: height domain, range condition, selection coverage/bounds, crack-free morphing at LOD
// boundaries (CPU replica of the vertex shader), selection timing.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include "doctest/doctest.h"
#include "render/terrain/cdlod.h"
#include "test_7a_world.h"

using namespace trike;
using namespace trike::render;

namespace {

const TerrainData& data16() {
    static const TerrainData d = [] {
        TerrainData t;
        t.build(test::sceneWorld(), 16, 7);
        return t;
    }();
    return d;
}

CdlodTree makeTree(int gridDim, float range0, bool enforce = true) {
    CdlodSettings s;
    s.leafCells = 16;
    s.gridDim = gridDim;
    s.lodRange0 = range0;
    s.enforceRangeCondition = enforce;
    CdlodTree t;
    t.build(data16(), s);
    return t;
}

struct Cam { double n, e, agl; };
const Cam kCams[] = {{0, 0, 1.7}, {0, 0, 300}, {2500, 4000, 300}, {-6000, -5000, 1500}, {8000, 9000, 2500},
                     {9800, 13500, 50}, {-10000, -6000, 10}, {3000, 1000, 800}};

void camDomain(const TerrainData& d, const Cam& c, double* u, double* v, double* h) {
    const TerrainDomain& dom = d.domain();
    *u = dom.uOf(c.e);
    *v = dom.vOf(c.n);
    *h = std::max(0.0, double(d.height(float(*u), float(*v)))) + c.agl;
}

// Largest height mismatch between edge vertices of finer nodes and the polyline of coarser neighbours.
double maxCrack(const TerrainData& d, const CdlodTree& t, const CdlodSelection& sel, double cu, double cv, double ch,
                int* pairs) {
    double worst = 0.0;
    *pairs = 0;
    const int G = t.settings().gridDim;
    for (int a = 0; a < sel.count; ++a)
        for (int b = 0; b < sel.count; ++b) {
            const CdlodNode& A = sel.nodes[size_t(a)];
            const CdlodNode& B = sel.nodes[size_t(b)];
            if (A.step >= B.step) continue;  // A strictly finer
            const int ga = A.half ? G / 2 : G, gb = B.half ? G / 2 : G;
            // Shared edge: A's side s (0 W, 1 E, 2 S, 3 N) on B's opposite side.
            for (int s = 0; s < 4; ++s) {
                const bool vertical = s < 2;
                const float edgeA = vertical ? (s == 0 ? A.u0 : A.u0 + A.size) : (s == 2 ? A.v0 : A.v0 + A.size);
                const float edgeB = vertical ? (s == 0 ? B.u0 + B.size : B.u0) : (s == 2 ? B.v0 + B.size : B.v0);
                if (edgeA != edgeB) continue;
                const float a0 = vertical ? A.v0 : A.u0, b0 = vertical ? B.v0 : B.u0;
                if (a0 + A.size <= b0 || b0 + B.size <= a0) continue;
                ++*pairs;
                for (int k = 0; k <= ga; ++k) {
                    const int i = vertical ? (s == 0 ? 0 : ga) : k, j = vertical ? k : (s == 2 ? 0 : ga);
                    float u, v, h, m;
                    t.vertex(d, A, i, j, cu, cv, ch, &u, &v, &h, &m);
                    const float along = vertical ? v : u;
                    if (along < b0 || along > b0 + B.size) continue;
                    // Coarse polyline: B's edge vertices bracketing `along`.
                    const float pos = (along - b0) / B.step;
                    const int k0 = std::min(int(std::floor(pos)), gb - 1);
                    float hb[2], pb[2];
                    for (int q = 0; q < 2; ++q) {
                        const int kk = k0 + q;
                        const int bi = vertical ? (s == 0 ? gb : 0) : kk, bj = vertical ? kk : (s == 2 ? gb : 0);
                        float bu, bv, bm;
                        t.vertex(d, B, bi, bj, cu, cv, ch, &bu, &bv, &hb[q], &bm);
                        pb[q] = vertical ? bv : bu;
                    }
                    const float f = pb[1] > pb[0] ? (along - pb[0]) / (pb[1] - pb[0]) : 0.0f;
                    const float hc = hb[0] + (hb[1] - hb[0]) * clamp(f, 0.0f, 1.0f);
                    worst = std::max(worst, double(std::fabs(h - hc)));
                }
            }
        }
    return worst;
}

}  // namespace

TEST_CASE("terrain: extended height domain matches the play-area texels and the outer ring is continuous") {
    const TerrainData& d = data16();
    const TerrainDomain& dom = d.domain();
    CHECK(dom.playCells == 1024);
    CHECK(dom.domainCells == 4096);
    CHECK(dom.outerSize == 257);
    const Heightfield& hf = test::sceneWorld().terrain();
    double maxErr = 0.0;
    for (int r = 0; r <= 1024; r += 37)
        for (int c = 0; c <= 1024; c += 41)
            maxErr = std::max(maxErr, std::fabs(double(d.height(float(c + dom.pad), float(r + dom.pad))) - hf.at(r, c)));
    MESSAGE("u16 quantisation error vs float heights: " << maxErr << " m (hScale " << d.exportData().hScale << ")");
    CHECK(maxErr <= 0.51 * d.exportData().hScale + 1e-4);
    // Outer samples on the play area coincide with play texels; just outside the border the step is bounded by
    // the relief within one outer cell (320 m).
    double maxStep = 0.0;
    for (int k = 0; k <= 1024; k += 16) {
        const float u = float(dom.pad + dom.playCells), v = float(dom.pad + k);
        maxStep = std::max(maxStep, double(std::fabs(d.height(u, v) - d.height(u + 0.01f, v))));
    }
    MESSAGE("largest height step across the east border: " << maxStep << " m");
    CHECK(maxStep < 5.0);
    // West of the coast the outer ring is sea.
    CHECK(d.height(200.0f, 2048.0f) < 0.0f);
    MESSAGE("TerrainData::build " << d.buildMs() << " ms");
}

TEST_CASE("terrain: LOD ranges satisfy the crack-free morph condition and reach 25 km") {
    for (int g : {16, 32}) {
        const CdlodTree t = makeTree(g, 900.0f);
        const float m = t.settings().morphRatio;
        CHECK(t.levels() == 9);
        for (int k = 0; k + 1 < t.levels(); ++k) {
            CHECK((1.0f - m) * (t.range(k + 1) - t.range(k)) >= t.maxDiagonal(k));
            CHECK(t.morphStart(k) < t.morphEnd(k));
        }
        CHECK(t.range(t.levels() - 1) >= 25000.0f);
        MESSAGE("grid " << g << ": range0 " << t.range(0) << " m, D0 " << t.maxDiagonal(0) << " m, top range "
                        << t.range(t.levels() - 1) << " m");
    }
}

TEST_CASE("terrain: selection tiles the domain exactly, neighbours differ by <= 1 LOD, counts bounded") {
    const CdlodTree t = makeTree(16, 900.0f);
    const TerrainData& d = data16();
    for (const Cam& c : kCams) {
        double cu, cv, ch;
        camDomain(d, c, &cu, &cv, &ch);
        CdlodSelection sel;
        t.select(cu, cv, ch, nullptr, sel);
        REQUIRE_FALSE(sel.overflow);
        double area = 0.0;
        for (int i = 0; i < sel.count; ++i) area += double(sel.nodes[size_t(i)].size) * sel.nodes[size_t(i)].size;
        CHECK(area == doctest::Approx(4096.0 * 4096.0));
        int badLevel = 0;
        for (int a = 0; a < sel.count; ++a)
            for (int b = 0; b < sel.count; ++b) {
                const CdlodNode& A = sel.nodes[size_t(a)];
                const CdlodNode& B = sel.nodes[size_t(b)];
                const bool touch = A.u0 <= B.u0 + B.size && B.u0 <= A.u0 + A.size && A.v0 <= B.v0 + B.size &&
                                   B.v0 <= A.v0 + A.size;
                const bool edge = touch && ((A.u0 == B.u0 + B.size || B.u0 == A.u0 + A.size) !=
                                            (A.v0 == B.v0 + B.size || B.v0 == A.v0 + A.size));
                if (edge && std::abs(int(A.level) - int(B.level)) > 1) ++badLevel;
            }
        CHECK(badLevel == 0);
        // With the camera frustum (60 deg vfov, looking north) the count must stay within the instance budget.
        Camera cam;
        cam.setLens(float(60 * kDeg), 16.0f / 9.0f, 0.2f, 40000.0f);
        cam.setPoseEuler({c.n, c.e, -ch}, 0.3, -0.15);
        const Frustum fr = cam.frustum();
        CdlodSelection vis;
        t.select(cu, cv, ch, &fr, vis);
        CHECK(vis.count > 0);
        CHECK(vis.count <= 400);
        CHECK(vis.triangles(16) <= 200000);
        MESSAGE("cam n " << c.n << " e " << c.e << " agl " << c.agl << ": all " << sel.count << " nodes, visible "
                         << vis.count << " (" << vis.triangles(16) << " tris)");
    }
}

TEST_CASE("terrain: morphing is crack-free at LOD boundaries (CPU replica of the vertex shader)") {
    const TerrainData& d = data16();
    for (int g : {16, 32}) {
        const CdlodTree t = makeTree(g, 900.0f);
        double worst = 0.0;
        int pairs = 0;
        for (const Cam& c : kCams) {
            double cu, cv, ch;
            camDomain(d, c, &cu, &cv, &ch);
            CdlodSelection sel;
            t.select(cu, cv, ch, nullptr, sel);
            int p = 0;
            worst = std::max(worst, maxCrack(d, t, sel, cu, cv, ch, &p));
            pairs += p;
        }
        MESSAGE("grid " << g << ": " << pairs << " fine/coarse edge pairs, worst vertical gap " << worst << " m");
        CHECK(pairs > 50);
        CHECK(worst < 1e-3);
    }
    // Negative control: ranges that violate the condition must produce detectable cracks.
    const CdlodTree bad = makeTree(16, 150.0f, false);
    double worst = 0.0;
    for (const Cam& c : kCams) {
        double cu, cv, ch;
        camDomain(d, c, &cu, &cv, &ch);
        CdlodSelection sel;
        bad.select(cu, cv, ch, nullptr, sel);
        int p = 0;
        worst = std::max(worst, maxCrack(d, bad, sel, cu, cv, ch, &p));
    }
    MESSAGE("negative control (range0 150 m, condition off): worst gap " << worst << " m");
    CHECK(worst > 0.05);
}

TEST_CASE("terrain: CDLOD selection CPU time (micro-benchmark)") {
    const CdlodTree t = makeTree(16, 900.0f);
    const TerrainData& d = data16();
    Camera cam;
    cam.setLens(float(60 * kDeg), 16.0f / 9.0f, 0.2f, 40000.0f);
    CdlodSelection sel;
    const int iters = 400;
    int nodes = 0;
    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < iters; ++i) {
        const Cam& c = kCams[i % 8];
        double cu, cv, ch;
        camDomain(d, c, &cu, &cv, &ch);
        cam.setPoseEuler({c.n, c.e, -ch}, 0.01 * i, -0.2);
        const Frustum fr = cam.frustum();
        t.select(cu, cv, ch, &fr, sel);
        nodes += sel.count;
    }
    const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count() / iters;
    MESSAGE("select(): " << us << " us per call, " << double(nodes) / iters << " nodes average");
    CHECK(us < 2000.0);
}
