// Airfield furniture as shared low-poly shapes, merged into the static object mesh.
#include <algorithm>
#include <cmath>

#include "render/terrain/mesh_builder.h"
#include "world/world.h"

namespace trike::render::land {
namespace {

constexpr Colour kWood{0.17f, 0.105f, 0.055f}, kWhite{0.72f, 0.72f, 0.70f}, kDark{0.015f, 0.015f, 0.017f},
    kConcrete{0.30f, 0.29f, 0.27f}, kGlassC{0.04f, 0.09f, 0.11f}, kRed{0.40f, 0.035f, 0.025f},
    kRoof{0.34f, 0.105f, 0.045f}, kPlaster{0.66f, 0.56f, 0.36f}, kSteel{0.28f, 0.30f, 0.32f};
constexpr Colour kPaints[6] = {{0.42f, 0.03f, 0.02f}, {0.04f, 0.09f, 0.28f}, {0.70f, 0.70f, 0.69f},
                               {0.03f, 0.03f, 0.035f}, {0.25f, 0.27f, 0.29f}, {0.62f, 0.42f, 0.03f}};

void car(MeshBuilder& m, const Frame3& f, int variant) {
    const Colour paint = kPaints[variant % 6];
    m.box(f, 0.0f, 0.62f, 0.0f, 4.1f, 0.55f, 1.75f, paint);
    // Cabin: sloped windscreen and rear window.
    const Vec3f lo[4] = {f.at(0.95f, 0.89f, -0.85f), f.at(0.95f, 0.89f, 0.85f), f.at(-1.45f, 0.89f, 0.85f), f.at(-1.45f, 0.89f, -0.85f)};
    const Vec3f hi[4] = {f.at(0.25f, 1.46f, -0.74f), f.at(0.25f, 1.46f, 0.74f), f.at(-1.05f, 1.46f, 0.74f), f.at(-1.05f, 1.46f, -0.74f)};
    const Vec3f out[4] = {f.dir(1, 0.5f, 0), f.dir(0, 0.3f, 1), f.dir(-1, 0.5f, 0), f.dir(0, 0.3f, -1)};
    const int e[4][2] = {{0, 1}, {1, 2}, {2, 3}, {3, 0}};
    for (int k = 0; k < 4; ++k) m.quad(lo[e[k][0]], lo[e[k][1]], hi[e[k][1]], hi[e[k][0]], out[k], kGlassC, Mat::Glass);
    m.quad(hi[0], hi[1], hi[2], hi[3], f.dir(0, 1, 0), paint, Mat::Plain);
    for (int k = 0; k < 4; ++k)
        m.cylinder(f, (k & 1) ? 1.35f : -1.3f, 0.34f, (k & 2) ? 0.82f : -0.82f, 0.34f, 0.24f, 8, kDark, Mat::Plain, true);
    m.box(f, 2.06f, 0.68f, 0.55f, 0.02f, 0.14f, 0.32f, kWhite, Mat::Lamp);
    m.box(f, 2.06f, 0.68f, -0.55f, 0.02f, 0.14f, 0.32f, kWhite, Mat::Lamp);
}

// Gabled single-storey house with windows; returns nothing but the shell.
void clubhouse(MeshBuilder& m, const Frame3& f, float length) {
    const float L = std::max(length, 9.0f), W = 7.0f, eave = 3.1f, ridge = 4.8f;
    const float cells = std::max(1.0f, std::round(L / 2.8f));
    for (int s = -1; s <= 1; s += 2) {
        const float z = 0.5f * W * float(s), x = 0.5f * L * float(s);
        m.quad(f.at(-L / 2, -1, z), f.at(L / 2, -1, z), f.at(L / 2, eave, z), f.at(-L / 2, eave, z), f.dir(0, 0, float(s)),
               kPlaster, Mat::Wall, 0, -1.0f / eave, cells, 1);
        m.quad(f.at(x, -1, -W / 2), f.at(x, -1, W / 2), f.at(x, eave, W / 2), f.at(x, eave, -W / 2), f.dir(float(s), 0, 0),
               kPlaster, Mat::Wall, 0, -1.0f / eave, 2, 1);
        const Vec3f g[3] = {f.at(x, eave, -W / 2), f.at(x, eave, W / 2), f.at(x, ridge, 0)};
        m.tri(g, f.dir(float(s), 0, 0), kPlaster, Mat::Plain);
        const float o = 0.45f, drop = o * (ridge - eave) / (0.5f * W);
        m.quad(f.at(-L / 2 - o, eave - drop, z + o * float(s)), f.at(L / 2 + o, eave - drop, z + o * float(s)),
               f.at(L / 2 + o, ridge + 0.05f, 0), f.at(-L / 2 - o, ridge + 0.05f, 0), f.dir(0, 1, float(s) * 0.5f), kRoof,
               Mat::Tiles, 0, 4.0f, L + 2 * o, 0);
    }
    // Veranda facing the field with a red awning.
    for (int i = 0; i <= 4; ++i) m.box(f, -L / 2 + L * float(i) / 4.0f, 1.2f, W / 2 + 2.3f, 0.12f, 2.4f, 0.12f, kWood);
    m.quad(f.at(-L / 2, 2.85f, W / 2), f.at(L / 2, 2.85f, W / 2), f.at(L / 2, 2.4f, W / 2 + 2.5f),
           f.at(-L / 2, 2.4f, W / 2 + 2.5f), f.dir(0, 1, 0.2f), kRed, Mat::Metal, 0, 0, L, 2.5f);
    m.quad(f.at(-L / 2, -0.6f, W / 2 + 2.6f), f.at(L / 2, -0.6f, W / 2 + 2.6f), f.at(L / 2, 0.15f, W / 2 + 2.6f),
           f.at(-L / 2, 0.15f, W / 2 + 2.6f), f.dir(0, 0, 1), kWood, Mat::Planks, 0, 0, L, 1);
    m.quad(f.at(-L / 2, 0.15f, W / 2), f.at(L / 2, 0.15f, W / 2), f.at(L / 2, 0.15f, W / 2 + 2.6f),
           f.at(-L / 2, 0.15f, W / 2 + 2.6f), f.dir(0, 1, 0), kWood, Mat::Planks, 0, 0, L, 2.6f);
    m.box(f, 0.0f, 1.2f, W / 2 + 0.03f, 1.2f, 2.3f, 0.06f, kWood, Mat::Planks);
    m.box(f, -L * 0.3f, ridge + 0.1f, -1.2f, 0.6f, 1.0f, 0.6f, scaled(kRoof, 1.2f), Mat::Stone);
}

void tower(MeshBuilder& m, const Frame3& f) {
    m.box(f, 0, 2.3f, 0, 3.6f, 6.6f, 3.6f, kPlaster, Mat::Plain);
    m.box(f, 1.82f, 1.1f, 0, 0.05f, 2.2f, 1.1f, kWood, Mat::Planks);
    m.box(f, 1.82f, 4.0f, 0, 0.05f, 0.9f, 1.4f, kGlassC, Mat::Glass);
    m.box(f, 0, 5.75f, 0, 5.2f, 0.3f, 5.2f, kConcrete, Mat::Plain, true);
    for (int i = 0; i < 4; ++i) {
        const float x = (i & 1) ? 2.45f : -2.45f, z = (i & 2) ? 2.45f : -2.45f;
        m.box(f, x, 6.45f, z, 0.1f, 1.1f, 0.1f, kSteel);
    }
    for (int s = -1; s <= 1; s += 2) {
        m.box(f, 2.45f * float(s), 6.95f, 0, 0.08f, 0.08f, 4.9f, kWhite);
        m.box(f, 0, 6.95f, 2.45f * float(s), 4.9f, 0.08f, 0.08f, kWhite);
    }
    m.box(f, 0, 7.15f, 0, 3.9f, 2.5f, 3.9f, kGlassC, Mat::Glass);
    for (int i = 0; i < 4; ++i)
        m.box(f, (i & 1) ? 1.96f : -1.96f, 7.15f, (i & 2) ? 1.96f : -1.96f, 0.14f, 2.5f, 0.14f, kWhite);
    m.box(f, 0, 8.55f, 0, 4.9f, 0.35f, 4.9f, kRed, Mat::Metal, true);
    m.box(f, 1.0f, 9.7f, 1.0f, 0.07f, 2.0f, 0.07f, kSteel);
    m.box(f, 1.0f, 10.75f, 1.0f, 0.18f, 0.18f, 0.18f, kRed, Mat::Lamp);
}

void fuelStation(MeshBuilder& m, const Frame3& f) {
    m.box(f, 0, 0.0f, 0, 8.0f, 0.2f, 5.5f, kConcrete, Mat::Stone);
    for (int i = 0; i < 4; ++i)
        m.box(f, (i & 1) ? 2.6f : -2.6f, 1.6f, (i & 2) ? 1.6f : -1.6f, 0.16f, 3.2f, 0.16f, kSteel);
    m.box(f, 0, 3.35f, 0, 6.6f, 0.4f, 4.6f, kWhite, Mat::Plain, true);
    m.box(f, 0, 3.35f, 0, 6.64f, 0.14f, 4.64f, kRed, Mat::Plain);
    for (int s = -1; s <= 1; s += 2) {
        m.box(f, 1.0f * float(s), 0.85f, 0, 0.6f, 1.5f, 0.45f, kRed);
        m.box(f, 1.0f * float(s), 1.3f, 0.23f, 0.4f, 0.35f, 0.02f, kGlassC, Mat::Glass);
    }
    m.cylinder(f, -5.2f, 1.1f, 0, 0.9f, 3.0f, 10, kWhite, Mat::Plain, true);
    m.box(f, -5.2f, 0.2f, 0.9f, 1.4f, 0.5f, 0.3f, kConcrete);
    m.box(f, -5.2f, 0.2f, -0.9f, 1.4f, 0.5f, 0.3f, kConcrete);
}

}  // namespace

// The group of a prop is chosen by the caller through m.begin(); this emits one prop.
void buildProp(const Prop& p, MeshBuilder& m) {
    const Frame3 f = frameAt(double(p.n), double(p.e), double(p.baseH), double(p.heading));
    switch (p.type) {
        case PropType::Fence: {
            const float L = p.length;
            const Colour c = scaled(kWood, p.variant & 1 ? 1.3f : 1.0f);
            for (int i = 0; i <= 1; ++i) m.box(f, -0.5f * L + 0.5f * L * float(i), 0.45f, 0, 0.12f, 1.3f, 0.12f, c);
            m.box(f, 0, 0.95f, 0, L, 0.09f, 0.05f, c);
            m.box(f, 0, 0.55f, 0, L, 0.09f, 0.05f, c);
            break;
        }
        case PropType::RunwayLight:
            m.box(f, 0, 0.15f, 0, 0.08f, 0.35f, 0.08f, kSteel);
            m.box(f, 0, 0.42f, 0, 0.22f, 0.18f, 0.22f, {0.9f, 0.55f, 0.15f}, Mat::Lamp);
            break;
        case PropType::EdgeMarker: {
            const float r = 0.45f, h = 0.55f;
            const Colour c = p.variant ? kRed : kWhite;
            for (int i = 0; i < 4; ++i) {
                const float sa = (i & 1) ? r : -r, sb = (i & 2) ? r : -r;
                const Vec3f t = f.at(0, h, 0);
                const Vec3f t0[3] = {f.at(sa, 0, -r), f.at(sa, 0, r), t};
                const Vec3f t1[3] = {f.at(-r, 0, sb), f.at(r, 0, sb), t};
                if (i < 2) m.tri(t0, f.dir(sa, r, 0), c, Mat::Plain);
                else if (i == 2) m.tri(t1, f.dir(0, r, sb), c, Mat::Plain);
                else m.tri(t1, f.dir(0, r, sb), c, Mat::Plain);
            }
            const Vec3f t2[3] = {f.at(-r, 0, -r), f.at(r, 0, -r), f.at(0, h, 0)};
            m.tri(t2, f.dir(0, r, -r), c, Mat::Plain);
            break;
        }
        case PropType::Car: car(m, f, p.variant); break;
        case PropType::FuelStation: fuelStation(m, f); break;
        case PropType::Tower: tower(m, f); break;
        case PropType::Clubhouse: clubhouse(m, f, p.length); break;
        case PropType::Bench:
            m.box(f, 0, 0.45f, 0, 1.8f, 0.08f, 0.45f, kWood, Mat::Planks);
            m.box(f, 0, 0.8f, -0.22f, 1.8f, 0.3f, 0.06f, kWood, Mat::Planks);
            for (int s = -1; s <= 1; s += 2) m.box(f, 0.75f * float(s), 0.22f, 0, 0.08f, 0.45f, 0.4f, kSteel);
            break;
        case PropType::Windsock:
        case PropType::ParkedTrike:
        case PropType::ParkedAircraft: break;  // aircraft module
    }
}

}  // namespace trike::render::land
