// Tests for the pilot's hands and arms and the trike's close-up geometry: the grip over the whole bar travel,
// mesh validity, triangle budgets, mirror symmetry and how much of the cockpit view the front strut hides. CPU only.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

#include "doctest/doctest.h"
#include "render/aircraft/pilot_arms.h"
#include "sim/fdm/spec.h"

using namespace trike;
using namespace trike::render::aircraft;

namespace {

constexpr float kGripRadius = 0.020f;

Vec3f pos(const Vertex& v) { return {v.p[0], v.p[1], v.p[2]}; }

Vec3f wingRotate(const Vec3f& v, float pitch, float roll) {
    const Vec3 r = Quat::fromEuler(static_cast<double>(roll), static_cast<double>(pitch), 0.0)
                       .rotate({static_cast<double>(v.x), static_cast<double>(v.y), static_cast<double>(v.z)});
    return {static_cast<float>(r.x), static_cast<float>(r.y), static_cast<float>(r.z)};
}

// Distance from p to the surface of the control bar's grips (the bar axis runs through barCentre along y).
float gapToGrip(const TrikeDims& d, const Vec3f& p, float pitch, float roll) {
    const Vec3f a = wingRotate(d.barCentre + Vec3f{0, -d.barHalfWidth, 0}, pitch, roll);
    const Vec3f b = wingRotate(d.barCentre + Vec3f{0, d.barHalfWidth, 0}, pitch, roll);
    const Vec3f ab = b - a;
    const float t = std::min(1.0f, std::max(0.0f, dot(p - a, ab) / dot(ab, ab)));
    return length(p - (a + ab * t)) - kGripRadius;
}

struct Attitude {
    float pitch, roll;
};
const Attitude kAttitudes[] = {{0.0f, 0.0f},
                               {kBarPitchMin, -kBarRollMax}, {kBarPitchMin, kBarRollMax},
                               {kBarPitchMax, -kBarRollMax}, {kBarPitchMax, kBarRollMax},
                               {kBarPitchMin, 0.0f},         {kBarPitchMax, 0.0f}};

void checkValid(const Mesh& m, const char* what) {
    INFO(what);
    REQUIRE(m.idx.size() % 3 == 0);
    for (const Vertex& v : m.v) {
        for (float c : v.p) REQUIRE(std::isfinite(c));
        const float n = std::sqrt(static_cast<float>(v.n[0]) * v.n[0] + static_cast<float>(v.n[1]) * v.n[1] +
                                  static_cast<float>(v.n[2]) * v.n[2]) / 32767.0f;
        REQUIRE(n == doctest::Approx(1.0f).epsilon(0.002));
    }
    for (uint16_t i : m.idx) REQUIRE(i < m.v.size());
    int degenerate = 0;
    for (size_t i = 0; i < m.idx.size(); i += 3) {
        const Vec3f a = pos(m.v[m.idx[i]]), b = pos(m.v[m.idx[i + 1]]), c = pos(m.v[m.idx[i + 2]]);
        degenerate += length(cross(b - a, c - a)) < 1e-9f ? 1 : 0;
    }
    CHECK(degenerate == 0);
    // Closed, consistently wound and outward: safe to draw with back-face culling.
    uint32_t covered = 0;
    for (const Part& p : m.parts) {
        const MeshCheck c = checkPart(m, p);
        INFO("part ", p.name);
        CHECK(c.closed());
        CHECK(c.volume > 0.0);
        covered += p.indexCount;
    }
    CHECK(covered == m.idx.size());
}

}  // namespace

TEST_CASE("aircraft detail: the bar limits match the pilot model of the flight dynamics") {
    const PilotSpec p;
    CHECK(kBarRollMax == doctest::Approx(p.rollTravel / p.barLever));
    CHECK(kBarPitchMax == doctest::Approx(-p.reachFwd));
    CHECK(-kBarPitchMin >= p.pitchTravelAft / p.barLever);
}

TEST_CASE("aircraft detail: both gloved hands stay on the bar at every limit of its travel") {
    const TrikeDims d;
    for (int detail = 0; detail < 2; ++detail) {
        const Mesh m = buildPilotArms(d, detail);
        for (const Attitude& at : kAttitudes) {
            const ArmPose pose = solveArms(d, at.pitch, at.roll);
            INFO("detail ", detail, " pitch ", at.pitch, " roll ", at.roll);
            int parts = 0;
            for (const Part& part : m.parts) {
                const bool finger = std::strcmp(part.name, "finger") == 0, thumb = std::strcmp(part.name, "thumb") == 0;
                if (!finger && !thumb) continue;
                ++parts;
                float nearest = 1e9f;
                for (uint32_t i = part.firstIndex; i < part.firstIndex + part.indexCount; ++i)
                    nearest = std::min(nearest, gapToGrip(d, skinned(pose, m.v[m.idx[i]]), at.pitch, at.roll));
                INFO("part ", part.name, " gap ", nearest);
                CHECK(nearest < 0.01f);    // touching
                CHECK(nearest > -0.008f);  // and not buried in the tube
            }
            CHECK(parts == (detail == 0 ? 10 : 4));
            // Hand vertices are rigid with the wing: exactly where the bar took them.
            for (const Vertex& v : m.v) {
                if (v.uv[0] != 2.0f && v.uv[0] != 5.0f) continue;
                REQUIRE(length(skinned(pose, v) - wingRotate(pos(v), at.pitch, at.roll)) < 1e-4f);
            }
        }
    }
}

TEST_CASE("aircraft detail: the arms reach the bar without the sleeves stretching") {
    const TrikeDims d;
    const ArmPose rest = solveArms(d, 0.0f, 0.0f);
    const Mesh m = buildPilotArms(d, 0);
    for (const Attitude& at : kAttitudes) {
        const ArmPose pose = solveArms(d, at.pitch, at.roll);
        INFO("pitch ", at.pitch, " roll ", at.roll, " lean ", pose.lean);
        for (int a = 0; a < 2; ++a) {
            const ArmJoints &j = pose.arm[a], &r = rest.arm[a];
            CHECK(length(j.elbow - j.shoulder) == doctest::Approx(length(r.elbow - r.shoulder)).epsilon(0.001));
            CHECK(length(j.wrist - j.elbow) == doctest::Approx(length(r.wrist - r.elbow)).epsilon(0.001));
            CHECK(length(j.wrist - wingRotate(r.wrist, at.pitch, at.roll)) < 1e-4f);
            CHECK(j.elbow.z > j.shoulder.z - 0.25f);                   // elbows do not fly up
            // and bend outwards from the straight line between shoulder and hand
            const Vec3f line = normalize(j.wrist - j.shoulder), off = (j.elbow - j.shoulder);
            CHECK((off - line * dot(off, line)).y * (a == 0 ? -1.0f : 1.0f) > 0.0f);
        }
        // No triangle edge of the skinned mesh is pulled out much: only the cloth inside the elbow unfolds as the arm
        // straightens (a 50 degree bend over 14 cm of a 5 cm radius sleeve accounts for about 1.6).
        float worst = 0.0f;
        for (size_t i = 0; i < m.idx.size(); i += 3)
            for (int k = 0; k < 3; ++k) {
                const Vertex &u = m.v[m.idx[i + k]], &v = m.v[m.idx[i + (k + 1) % 3]];
                const float before = length(pos(u) - pos(v));
                if (before > 0.008f) worst = std::max(worst, length(skinned(pose, u) - skinned(pose, v)) / before);
            }
        INFO("worst edge stretch ", worst);
        CHECK(worst < 1.75f);
    }
}

TEST_CASE("aircraft detail: meshes are finite, closed and free of degenerate triangles") {
    const TrikeDims d;
    for (int lod = 0; lod < 3; ++lod) {
        checkValid(buildTrike(d, lod), "trike");
        checkValid(buildPilotArms(d, lod), "arms");
    }
}

TEST_CASE("aircraft detail: triangle budgets of the trike levels and the arm meshes") {
    const TrikeDims d;
    const uint32_t trikeMax[3] = {20000, 6000, 1500}, armsMax[3] = {6000, 1000, 400};
    for (int lod = 0; lod < 3; ++lod) {
        const Mesh t = buildTrike(d, lod), a = buildPilotArms(d, lod);
        CHECK(t.triangles() < trikeMax[lod]);
        CHECK(a.triangles() < armsMax[lod]);
        CHECK(a.v.size() < 65536u);
        std::printf("[aircraft detail] LOD%d: trike %u triangles, arms %u triangles (%zu vertices)\n", lod,
                    t.triangles(), a.triangles(), a.v.size());
    }
}

TEST_CASE("aircraft detail: the left arm is the mirror image of the right") {
    const TrikeDims d;
    for (int detail = 0; detail < 3; ++detail) {
        const Mesh m = buildPilotArms(d, detail);
        REQUIRE(m.v.size() % 2 == 0);
        const size_t half = m.v.size() / 2;
        for (size_t i = 0; i < half; ++i) {
            const Vertex &r = m.v[i], &l = m.v[i + half];  // built right first, then mirrored
            REQUIRE(l.p[0] == r.p[0]);
            REQUIRE(l.p[1] == -r.p[1]);
            REQUIRE(l.p[2] == r.p[2]);
            REQUIRE(r.uv[0] - l.uv[0] == doctest::Approx(static_cast<float>(kBonesPerArm)));
            REQUIRE(std::memcmp(l.col, r.col, 4) == 0);
        }
        // The poses mirror too: rolling one way does to the left arm what the other way does to the right.
        const ArmPose a = solveArms(d, 0.2f, 0.2f), b = solveArms(d, 0.2f, -0.2f);
        CHECK(a.arm[0].elbow.x == doctest::Approx(b.arm[1].elbow.x));
        CHECK(a.arm[0].elbow.y == doctest::Approx(-b.arm[1].elbow.y));
        CHECK(a.arm[0].elbow.z == doctest::Approx(b.arm[1].elbow.z));
    }
}

TEST_CASE("aircraft detail: the front strut hides little of the cockpit view") {
    // The app's cockpit camera: eye point, 17 degrees nose down, 68 degrees vertical field of view, 1600 x 720.
    const TrikeDims d;
    const Mesh m = buildTrike(d, 0);
    const int width = 1600, height = 720;
    const float pitch = -17.0f * 3.14159265f / 180.0f;
    const float focal = 0.5f * height / std::tan(34.0f * 3.14159265f / 180.0f);
    const Vec3f fwd{std::cos(pitch), 0.0f, -std::sin(pitch)}, right{0, 1, 0}, down = cross(fwd, right);
    std::vector<uint8_t> hit(static_cast<size_t>(width * height), 0);
    auto fill = [&](const float* x, const float* y) {
        const float area = (x[1] - x[0]) * (y[2] - y[0]) - (y[1] - y[0]) * (x[2] - x[0]);
        if (std::fabs(area) < 1e-6f) return;
        const float lx = std::min({x[0], x[1], x[2]}), hx = std::max({x[0], x[1], x[2]});
        const float ly = std::min({y[0], y[1], y[2]}), hy = std::max({y[0], y[1], y[2]});
        const int x0 = static_cast<int>(std::max(0.0f, std::floor(lx)));
        const int x1 = static_cast<int>(std::min(width - 1.0f, std::ceil(hx)));
        const int y0 = static_cast<int>(std::max(0.0f, std::floor(ly)));
        const int y1 = static_cast<int>(std::min(height - 1.0f, std::ceil(hy)));
        for (int py = y0; py <= y1; ++py)
            for (int px = x0; px <= x1; ++px) {
                const float cx = px + 0.5f, cy = py + 0.5f;
                bool inside = true;
                for (int k = 0; k < 3; ++k) {
                    const int n = (k + 1) % 3;
                    inside = inside && ((x[n] - x[k]) * (cy - y[k]) - (y[n] - y[k]) * (cx - x[k])) * area >= 0.0f;
                }
                if (inside) hit[static_cast<size_t>(py * width + px)] = 1;
            }
    };
    int found = 0;
    for (const Part& part : m.parts) {
        if (std::strcmp(part.name, "front_strut") != 0) continue;
        ++found;
        for (uint32_t i = part.firstIndex; i + 2 < part.firstIndex + part.indexCount; i += 3) {
            // Camera coordinates (right, down, forward), clipped to the near plane, then drawn as a fan.
            Vec3f in[3], poly[4];
            for (int k = 0; k < 3; ++k) {
                const Vec3f q = pos(m.v[m.idx[i + k]]) - d.pilotEye;
                in[k] = {dot(q, right), dot(q, down), dot(q, fwd)};
            }
            int n = 0;
            for (int k = 0; k < 3; ++k) {
                const Vec3f &u = in[k], &v = in[(k + 1) % 3];
                if (u.z >= 0.05f) poly[n++] = u;
                if ((u.z >= 0.05f) != (v.z >= 0.05f)) poly[n++] = u + (v - u) * ((0.05f - u.z) / (v.z - u.z));
            }
            for (int f = 1; f + 1 < n; ++f) {
                const Vec3f tri[3] = {poly[0], poly[f], poly[f + 1]};
                float x[3], y[3];
                for (int k = 0; k < 3; ++k) {
                    x[k] = 0.5f * width + focal * tri[k].x / tri[k].z;
                    y[k] = 0.5f * height + focal * tri[k].y / tri[k].z;
                }
                fill(x, y);
            }
        }
    }
    REQUIRE(found == 1);
    int total = 0, widest = 0;
    for (int py = 0; py < height; ++py) {
        int row = 0;
        for (int px = 0; px < width; ++px) row += hit[static_cast<size_t>(py * width + px)];
        total += row;
        widest = std::max(widest, row);
    }
    const float share = static_cast<float>(total) / static_cast<float>(width * height);
    std::printf("[aircraft detail] front strut: %.2f %% of the cockpit view, %d px wide at most\n",
                static_cast<double>(share) * 100.0, widest);
    CHECK(total > 0);
    CHECK(share < 0.01f);
    CHECK(widest <= 26);
}
