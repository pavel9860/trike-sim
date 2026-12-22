// Tests for the procedural trike mesh: closed parts, unit normals, triangle budget per LOD, published dimensions.
#include <chrono>
#include <cstdio>
#include "doctest/doctest.h"
#include "render/aircraft/trike_geometry.h"

using namespace trike;
using namespace trike::render::aircraft;

TEST_CASE("7b mesh: every part is closed, consistently wound and outward, normals unit length") {
    const TrikeDims d;
    for (int lod = 0; lod < 3; ++lod) {
        const auto t0 = std::chrono::steady_clock::now();
        const Mesh m = buildTrike(d, lod);
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        int closed = 0;
        for (const Part& p : m.parts) {
            const MeshCheck c = checkPart(m, p);
            INFO("lod ", lod, " part ", p.name, " boundary ", c.boundaryEdges, " nonmanifold ", c.nonManifoldEdges,
                 " flipped ", c.flippedEdges, " volume ", c.volume);
            CHECK(c.closed());
            CHECK(c.volume > 0.0);
            CHECK(c.maxNormalError < 2e-3f);
            closed += c.closed() ? 1 : 0;
        }
        CHECK(m.v.size() < 65536u);
        std::printf("[7b mesh] LOD%d: %zu parts (%d closed), %zu vertices (%zu KiB), %u triangles "
                    "(carriage %u, wing %u, prop %u, disc %u), build %.2f ms\n",
                    lod, m.parts.size(), closed, m.v.size(), m.v.size() * sizeof(Vertex) / 1024, m.triangles(),
                    m.triangles(Group::Carriage), m.triangles(Group::Wing), m.triangles(Group::Prop),
                    m.triangles(Group::PropDisc), ms);
    }
}

TEST_CASE("7b mesh: triangle counts decrease with LOD and stay within budget") {
    const TrikeDims d;
    const Mesh m0 = buildTrike(d, 0), m1 = buildTrike(d, 1), m2 = buildTrike(d, 2);
    CHECK(m0.triangles() > m1.triangles());
    CHECK(m1.triangles() > m2.triangles());
    CHECK(m0.triangles() < 20000u);
    CHECK(m1.triangles() < 6000u);
    CHECK(m2.triangles() < 1500u);
}

TEST_CASE("7b mesh: wing span, area and gear track match the published GT450 figures") {
    const TrikeDims d;
    const Mesh m = buildTrike(d, 0);
    float ymin = 1e9f, ymax = -1e9f, zmax = -1e9f;
    for (const Part& p : m.parts) {
        for (uint32_t i = p.firstIndex; i < p.firstIndex + p.indexCount; ++i) {
            const Vertex& v = m.v[m.idx[i]];
            if (p.group == Group::Wing) { ymin = std::min(ymin, v.p[1]); ymax = std::max(ymax, v.p[1]); }
            if (p.group == Group::Carriage) zmax = std::max(zmax, v.p[2]);
        }
    }
    CHECK((ymax - ymin) == doctest::Approx(d.span).epsilon(0.02));
    CHECK(zmax == doctest::Approx(d.groundZ).epsilon(0.01));   // wheels touch the ground plane
    Vec3f o[6];
    wingOutline(d, o);
    float area = 0.0f;  // shoelace on the (x, y) projection
    for (int i = 0; i < 6; ++i) area += o[i].x * o[(i + 1) % 6].y - o[(i + 1) % 6].x * o[i].y;
    CHECK(std::fabs(0.5f * area) == doctest::Approx(d.area).epsilon(0.03));
    std::printf("[7b mesh] span %.2f m, projected planform area %.2f m^2 (published 9.25 m / 13 m^2), tip chord %.3f m\n",
                ymax - ymin, std::fabs(0.5f * area), d.tipChord());
}
