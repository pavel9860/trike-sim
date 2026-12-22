#include "render/terrain/tree_meshes.h"

#include <algorithm>
#include <cmath>

#include "render/camera.h"
#include "render/terrain/noise.h"

namespace trike::render::land {
namespace {

constexpr float kSpray = 0.004f;

struct Builder {
    TreeMeshes m;
    uint32_t seed = 1;

    uint16_t add(const Vec3f& p, const Vec3f& n, float shade, float wood) {
        m.vertices.push_back({p.x, p.y, p.z, n.x, n.y, n.z, shade, wood});
        return uint16_t(m.vertices.size() - 1);
    }
    void tri(uint16_t a, uint16_t b, uint16_t c) { m.indices.insert(m.indices.end(), {a, b, c}); }

    void trunk(float radius, float top, int sides) {
        uint16_t lo[8], hi[8];
        for (int i = 0; i < sides; ++i) {
            const float a = 6.2831853f * float(i) / float(sides);
            const Vec3f d{std::cos(a), 0.0f, std::sin(a)};
            lo[i] = add({d.x * radius * 1.4f, -0.04f, d.z * radius * 1.4f}, d, 0.8f, 1.0f);
            hi[i] = add({d.x * radius * 0.6f, top, d.z * radius * 0.6f}, d, 0.55f, 1.0f);
        }
        for (int i = 0; i < sides; ++i) {
            const int j = (i + 1) % sides;
            tri(lo[i], hi[i], lo[j]);
            tri(lo[j], hi[i], hi[j]);
        }
    }

    // Displaced icosphere. level 0: 20 triangles, level 1: 80. Normals lean towards the crown centre's radial
    // direction, which makes a cluster of clumps shade like one volume.
    void clump(const Vec3f& c, const Vec3f& r, float rough, int level, const Vec3f& crown, float taper = 0.0f) {
        const float t = 1.6180340f;
        std::vector<Vec3f> v = {{-1, t, 0}, {1, t, 0}, {-1, -t, 0}, {1, -t, 0}, {0, -1, t}, {0, 1, t},
                                {0, -1, -t}, {0, 1, -t}, {t, 0, -1}, {t, 0, 1}, {-t, 0, -1}, {-t, 0, 1}};
        for (Vec3f& p : v) p = normalize(p);
        std::vector<int> f = {0, 11, 5, 0, 5, 1, 0, 1, 7, 0, 7, 10, 0, 10, 11, 1, 5, 9, 5, 11, 4, 11, 10, 2, 10, 7, 6,
                              7, 1, 8, 3, 9, 4, 3, 4, 2, 3, 2, 6, 3, 6, 8, 3, 8, 9, 4, 9, 5, 2, 4, 11, 6, 2, 10, 8, 6, 7,
                              9, 8, 1};
        for (int l = 0; l < level; ++l) {
            std::vector<int> nf;
            std::vector<std::pair<int, int>> keys;
            std::vector<int> mids;
            const auto mid = [&](int a, int b) {
                const std::pair<int, int> k = std::minmax(a, b);
                for (size_t i = 0; i < keys.size(); ++i)
                    if (keys[i] == k) return mids[i];
                v.push_back(normalize(v[size_t(a)] + v[size_t(b)]));
                keys.push_back(k);
                mids.push_back(int(v.size()) - 1);
                return mids.back();
            };
            for (size_t i = 0; i < f.size(); i += 3) {
                const int a = f[i], b = f[i + 1], d = f[i + 2], ab = mid(a, b), bd = mid(b, d), da = mid(d, a);
                nf.insert(nf.end(), {a, ab, da, b, bd, ab, d, da, bd, ab, bd, da});
            }
            f.swap(nf);
        }
        const uint16_t base = uint16_t(m.vertices.size());
        for (size_t i = 0; i < v.size(); ++i) {
            const float k = 1.0f + rough * (hashF(uint32_t(i), seed, 5u) - 0.5f) * 2.0f;
            const Vec3f d = v[i];
            const float tp = 1.0f - taper * std::max(d.y, 0.0f);
            const Vec3f p{c.x + d.x * r.x * k * tp, c.y + d.y * r.y * k, c.z + d.z * r.z * k * tp};
            const Vec3f own = normalize({d.x / r.x, d.y / r.y, d.z / r.z});
            const Vec3f out = normalize(p - crown);
            const Vec3f n = normalize(own * 0.55f + out * 0.45f);
            const float shade = std::min(std::max(0.82f + 0.3f * d.y + 0.25f * (length(p - crown) - 0.15f), 0.45f), 1.2f);
            add(p, n, shade, 0.0f);
        }
        for (size_t i = 0; i < f.size(); i += 3)
            tri(uint16_t(base + f[i]), uint16_t(base + f[i + 1]), uint16_t(base + f[i + 2]));
        ++seed;
    }

    // Loose leaf sprays: single triangles scattered over an ellipsoid shell (drawn without culling). They break the
    // round outline of the clumps into a feathery one and leave light gaps in the shadow.
    void sprays(const Vec3f& c, const Vec3f& r, int count, float size, const Vec3f& crown) {
        for (int i = 0; i < count; ++i) {
            // Golden-angle spiral with jitter covers the shell evenly.
            const float y = 1.0f - 2.0f * (float(i) + 0.5f) / float(count);
            const float a = 2.3999632f * float(i) + hashF(uint32_t(i), seed, 21u);
            const float ring = std::sqrt(std::max(1.0f - y * y, 0.0f));
            const Vec3f d{ring * std::cos(a), y, ring * std::sin(a)};
            const float k = 0.82f + 0.36f * hashF(uint32_t(i), seed, 22u);
            const Vec3f p{c.x + d.x * r.x * k, c.y + d.y * r.y * k, c.z + d.z * r.z * k};
            const Vec3f n = normalize(p - crown);
            const Vec3f side = normalize(cross(n, Vec3f{hashF(uint32_t(i), seed, 23u) - 0.5f, 1.0f,
                                                        hashF(uint32_t(i), seed, 24u) - 0.5f}));
            const Vec3f up = cross(side, n);
            const float l = size * (0.7f + 0.6f * hashF(uint32_t(i), seed, 25u));
            const float shade = 0.85f + 0.3f * hashF(uint32_t(i), seed, 26u) + 0.15f * d.y;
            // wood = 0.004 marks a spray: still foliage, but exempt from the rim bites.
            const uint16_t i0 = add(p + up * l, n, shade, kSpray);
            const uint16_t i1 = add(p - up * (0.5f * l) + side * (0.75f * l), n, shade * 0.9f, kSpray);
            const uint16_t i2 = add(p - up * (0.5f * l) - side * (0.75f * l), n, shade * 0.9f, kSpray);
            tri(i0, i1, i2);
        }
        ++seed;
    }

    // Jagged cone tier of a conifer with its underside.
    void tier(float y, float radius, float height, int sides) {
        const float twist = hashF(seed, 3u, 9u) * 6.28f;
        std::vector<uint16_t> rim, under;
        const uint16_t apex = add({0, y + height, 0}, {0, 1, 0}, 1.15f, 0.0f);
        const uint16_t hub = add({0, y + 0.03f, 0}, {0, -1, 0}, 0.4f, 0.0f);
        for (int i = 0; i < sides; ++i) {
            const float a = twist + 6.2831853f * float(i) / float(sides);
            const float k = (i & 1) ? 0.68f : 1.0f + 0.2f * (hashF(seed, uint32_t(i), 2u) - 0.5f);
            const float droop = (i & 1) ? 0.02f : -0.015f;
            const Vec3f p{std::cos(a) * radius * k, y + droop, std::sin(a) * radius * k};
            rim.push_back(add(p, normalize({std::cos(a), 0.55f, std::sin(a)}), (i & 1) ? 0.75f : 1.0f, 0.0f));
            under.push_back(add(p, {0, -1, 0}, 0.45f, 0.0f));
        }
        for (int i = 0; i < sides; ++i) {
            const int j = (i + 1) % sides;
            tri(apex, rim[size_t(j)], rim[size_t(i)]);
            tri(hub, under[size_t(i)], under[size_t(j)]);
        }
        ++seed;
    }
};

}  // namespace

TreeMeshes buildTreeMeshes() {
    Builder b;
    const auto range = [&b](int first) { return TreeRange{first, int(b.m.indices.size()) - first}; };
    for (int lod = 0; lod < 2; ++lod) {
        TreeRange* out = lod == 0 ? b.m.full : b.m.shadow;
        for (int s = 0; s < kTreeSpeciesCount; ++s) {
            const int first = int(b.m.indices.size());
            b.seed = uint32_t(s) * 97u + 11u;
            switch (static_cast<TreeSpecies>(s)) {
                case TreeSpecies::Broadleaf: {
                    b.trunk(0.035f, 0.45f, lod ? 4 : 6);
                    const Vec3f crown{0, 0.64f, 0};
                    if (lod) {  // open caster: separate clumps and sprays let light through
                        b.clump({0, 0.68f, 0}, {0.19f, 0.19f, 0.19f}, 0.3f, 0, crown);
                        for (int i = 0; i < 3; ++i) {
                            const float a = 2.094f * float(i) + 0.4f;
                            b.clump({std::cos(a) * 0.23f, 0.58f + 0.05f * float(i), std::sin(a) * 0.23f},
                                    {0.13f, 0.11f, 0.13f}, 0.35f, 0, crown);
                        }
                        b.sprays({0, 0.66f, 0}, {0.34f, 0.3f, 0.34f}, 18, 0.085f, crown);
                        break;
                    }
                    // A full, fairly even core ...
                    b.clump({0, 0.66f, 0}, {0.24f, 0.23f, 0.24f}, 0.12f, 0, crown);
                    for (int i = 0; i < 5; ++i) {
                        const float a = 1.2566f * float(i) + 0.3f;
                        const float y = 0.56f + 0.2f * hashF(uint32_t(i), 1u, 3u);
                        b.clump({std::cos(a) * 0.19f, y, std::sin(a) * 0.19f}, {0.16f, 0.14f, 0.16f}, 0.3f, 0, crown);
                    }
                    // ... wrapped in loose foliage.
                    b.sprays({0, 0.66f, 0}, {0.32f, 0.285f, 0.32f}, 110, 0.046f, crown);
                    break;
                }
                case TreeSpecies::Conifer:
                    b.trunk(0.03f, 0.3f, lod ? 3 : 5);
                    if (lod) {
                        b.tier(0.14f, 0.27f, 0.5f, 6);
                        b.tier(0.45f, 0.18f, 0.55f, 6);
                        break;
                    }
                    for (int i = 0; i < 6; ++i)
                        b.tier(0.13f + 0.125f * float(i), 0.29f - 0.036f * float(i), 0.25f, 10);
                    break;
                case TreeSpecies::Cypress:
                    b.trunk(0.025f, 0.15f, lod ? 3 : 4);
                    b.clump({0, 0.53f, 0}, {0.13f, 0.48f, 0.13f}, lod ? 0.05f : 0.2f, lod ? 0 : 1, {0, 0.5f, 0}, 0.35f);
                    break;
                case TreeSpecies::Poplar:
                    b.trunk(0.028f, 0.25f, lod ? 3 : 5);
                    b.clump({0, 0.6f, 0}, {0.14f, 0.37f, 0.14f}, lod ? 0.1f : 0.22f, lod ? 0 : 1, {0, 0.58f, 0}, 0.3f);
                    if (!lod) b.sprays({0, 0.6f, 0}, {0.17f, 0.4f, 0.17f}, 60, 0.035f, {0, 0.58f, 0});
                    if (!lod) {
                        b.clump({0.07f, 0.4f, 0.02f}, {0.11f, 0.2f, 0.11f}, 0.25f, 0, {0, 0.58f, 0});
                        b.clump({-0.06f, 0.52f, -0.05f}, {0.11f, 0.2f, 0.11f}, 0.25f, 0, {0, 0.58f, 0});
                    }
                    break;
                case TreeSpecies::Olive: {
                    b.trunk(0.06f, 0.42f, lod ? 4 : 5);
                    const Vec3f crown{0, 0.62f, 0};
                    if (lod) {
                        b.clump({0, 0.68f, 0}, {0.24f, 0.17f, 0.24f}, 0.35f, 0, crown);
                        b.sprays({0, 0.65f, 0}, {0.37f, 0.25f, 0.37f}, 20, 0.08f, crown);
                        break;
                    }
                    b.sprays({0, 0.65f, 0}, {0.35f, 0.24f, 0.35f}, 80, 0.047f, crown);
                    b.clump({0, 0.72f, 0}, {0.25f, 0.2f, 0.25f}, 0.3f, 0, crown);
                    for (int i = 0; i < 4; ++i) {
                        const float a = 1.571f * float(i) + 0.5f;
                        b.clump({std::cos(a) * 0.28f, 0.6f + 0.08f * float(i & 1), std::sin(a) * 0.28f},
                                {0.17f, 0.13f, 0.17f}, 0.35f, 0, crown);
                    }
                    break;
                }
            }
            out[s] = range(first);
        }
    }
    return std::move(b.m);
}

}  // namespace trike::render::land
