#include "render/aircraft/prop_meshes.h"

#include "render/aircraft/mesh_builder.h"

namespace trike::render::aircraft {
using namespace detail;
namespace {

const Mat kFuselage{{230, 232, 236}, 0.22f, 0.0f, kMatStd};
const Mat kTrim{{30, 70, 150}, 0.22f, 0.0f, kMatStd};
const Mat kWindow{{26, 34, 46}, 0.07f, 0.3f, kMatVisor};
const Mat kOrange{{238, 96, 20}, 0.75f, 0.0f, kMatMatte};
const Mat kSockWhite{{236, 236, 230}, 0.75f, 0.0f, kMatMatte};

// Flat aerofoil surface between two chord lines (root and tip), given by leading-edge points and chords.
void surface(Builder& b, const char* name, const Vec3f& le0, float c0, const Vec3f& le1, float c1, const Vec3f& thick,
             const Mat& mat, const Mat& tipMat) {
    Raw r;
    std::vector<std::vector<uint32_t>> rings;
    const float xi[6] = {0.0f, 0.12f, 0.45f, 1.0f, 0.45f, 0.12f};
    const float th[6] = {0.0f, 0.8f, 1.0f, 0.0f, -0.5f, -0.6f};
    const float st[3] = {0.0f, 0.88f, 1.0f};
    for (int i = 0; i < 3; ++i) {
        const Vec3f le = le0 + (le1 - le0) * st[i];
        const float c = c0 + (c1 - c0) * st[i];
        std::vector<uint32_t> ring;
        for (int j = 0; j < 6; ++j)
            ring.push_back(r.add(le + Vec3f{-xi[j] * c, 0, 0} + thick * (th[j] * c * 0.06f), i == 2 ? tipMat : mat));
        rings.push_back(ring);
    }
    Builder::loftInto(r, rings, tipMat, true);
    b.emit(name, Group::Carriage, r, 50.0f);
}

}  // namespace

Mesh buildLightAircraft() {
    Builder b;
    b.lod = 1;
    const Group g = Group::Carriage;
    {  // fuselage: x, half width, bottom, top (heights above ground), window band
        struct S {
            float x, hw, bot, top;
            bool glass;
        };
        const S st[] = {{2.75f, 0.22f, 0.95f, 1.40f, false}, {2.30f, 0.40f, 0.80f, 1.52f, false},
                        {1.45f, 0.55f, 0.66f, 1.60f, false}, {0.95f, 0.58f, 0.64f, 2.02f, true},
                        {0.10f, 0.58f, 0.66f, 2.12f, true},  {-0.90f, 0.48f, 0.74f, 2.02f, true},
                        {-1.60f, 0.36f, 0.86f, 1.62f, false}, {-3.20f, 0.17f, 1.08f, 1.50f, false},
                        {-4.30f, 0.05f, 1.26f, 1.44f, false}};
        Raw r;
        std::vector<std::vector<uint32_t>> rings;
        for (const S& s : st) {
            const float h = s.top - s.bot;
            const float y[10] = {0.0f, 0.70f, 0.96f, 1.0f, 0.82f, 0.0f, -0.82f, -1.0f, -0.96f, -0.70f};
            const float z[10] = {1.0f, 0.95f, 0.66f, 0.40f, 0.05f, 0.0f, 0.05f, 0.40f, 0.66f, 0.95f};
            std::vector<uint32_t> ring;
            for (int j = 0; j < 10; ++j) {
                const bool window = s.glass && (j == 1 || j == 2 || j == 8 || j == 9);
                const bool stripe = j == 3 || j == 7;
                ring.push_back(r.add({s.x, y[j] * s.hw, -(s.bot + z[j] * h)}, window ? kWindow : (stripe ? kTrim : kFuselage)));
            }
            rings.push_back(ring);
        }
        Builder::loftInto(r, rings, kFuselage, true);
        b.emit("fuselage", g, r, 50.0f);
    }
    for (int side = -1; side <= 1; side += 2) {
        const float s = static_cast<float>(side);
        surface(b, "wing", {0.55f, s * 0.02f, -2.12f}, 1.45f, {0.40f, s * 5.0f, -2.28f}, 1.10f, {0, 0, -1}, kFuselage, kTrim);
        surface(b, "tailplane", {-3.45f, s * 0.03f, -1.40f}, 0.85f, {-3.70f, s * 1.65f, -1.42f}, 0.55f, {0, 0, -1},
                kFuselage, kTrim);
        b.tube("strut", g, {{{0.15f, s * 0.54f, -0.85f}, 0.050f, 0.022f}, {{0.02f, s * 2.45f, -2.18f}, 0.050f, 0.022f}}, 6,
               kFuselage, {1, 0, 0});
        const Vec3f hub{-0.25f, s * 1.15f, -0.24f};
        b.tube("leg", g, {{{-0.05f, s * 0.40f, -0.80f}, 0.075f, 0.030f}, {hub + Vec3f{0, -s * 0.09f, 0}, 0.05f, 0.022f}},
               6, kFuselage, {1, 0, 0});
        b.torus("tyre", g, hub, {0, 1, 0}, {1, 0, 0}, 0.155f, 0.085f, 12, 6, kTyre);
        b.ellipsoid("spat", g, hub + Vec3f{-0.04f, 0, -0.10f}, {0.40f, 0.105f, 0.18f}, 6, 10, kTrim);
    }
    surface(b, "fin", {-3.25f, 0.0f, -1.40f}, 1.10f, {-4.00f, 0.0f, -2.75f}, 0.62f, {0, 1, 0}, kFuselage, kTrim);
    b.torus("tyre_nose", g, {2.05f, 0, -0.21f}, {0, 1, 0}, {1, 0, 0}, 0.135f, 0.075f, 12, 6, kTyre);
    b.rod("leg_nose", g, {1.90f, 0, -0.80f}, {2.05f, 0, -0.22f}, 0.035f, 6, kAlu);
    b.tube("spinner", g, {{{2.70f, 0, -1.17f}, 0.19f, 0.19f}, {{2.90f, 0, -1.17f}, 0.13f, 0.13f},
                          {{3.05f, 0, -1.17f}, 0.02f, 0.02f}}, 10, kTrim);
    for (int side = -1; side <= 1; side += 2) {
        const float s = static_cast<float>(side);
        b.tube("prop_blade", g, {{{2.80f, 0, -1.17f + s * 0.10f}, 0.050f, 0.012f},
                                 {{2.80f, s * 0.05f, -1.17f + s * 0.55f}, 0.085f, 0.010f},
                                 {{2.80f, s * 0.09f, -1.17f + s * 0.92f}, 0.030f, 0.006f}}, 6, kBlade, {0, 1, 0});
    }
    return b.m;
}

Mesh buildWindsockPole() {
    Builder b;
    const Group g = Group::Carriage;
    const Mat red{{200, 40, 32}, 0.4f, 0.0f, kMatStd}, white{{232, 232, 232}, 0.4f, 0.0f, kMatStd};
    for (int i = 0; i < 6; ++i) {
        const float z0 = -kWindsockHeight * static_cast<float>(i) / 6.0f, z1 = -kWindsockHeight * static_cast<float>(i + 1) / 6.0f;
        b.rod("pole", g, {0, 0, z0}, {0, 0, z1}, 0.055f - 0.003f * static_cast<float>(i), 8, i % 2 ? white : red);
    }
    b.ellipsoid("cap", g, {0, 0, -kWindsockHeight - 0.03f}, {0.08f, 0.08f, 0.06f}, 5, 8, kAlu);
    b.rod("footing", g, {0, 0, 0.0f}, {0, 0, -0.10f}, 0.28f, 10, kEngine);
    return b.m;
}

Mesh buildWindsock() {
    Builder b;
    const Group g = Group::Carriage;
    for (int i = 0; i < 5; ++i) {
        const float t0 = static_cast<float>(i) / 5.0f, t1 = static_cast<float>(i + 1) / 5.0f;
        const float x0 = 0.12f + 2.4f * t0, x1 = 0.12f + 2.4f * t1;
        b.tube("sock", g, {{{x0, 0, 0}, 0.34f - 0.20f * t0, 0.34f - 0.20f * t0}, {{x1, 0, 0}, 0.34f - 0.20f * t1, 0.34f - 0.20f * t1}},
               12, i % 2 ? kSockWhite : kOrange);
    }
    b.torus("mouth", g, {0.12f, 0, 0}, {1, 0, 0}, {0, 1, 0}, 0.34f, 0.018f, 16, 5, kAlu);
    b.rod("bridle", g, {0, 0, 0}, {0.12f, 0, -0.34f}, 0.008f, 4, kWire);
    b.rod("bridle", g, {0, 0, 0}, {0.12f, 0, 0.34f}, 0.008f, 4, kWire);
    return b.m;
}

}  // namespace trike::render::aircraft
