// Internal to the aircraft module: closed-shell primitives and materials shared by the trike and prop meshes.
// Every primitive emits one closed part; emit() welds it, orients it outward and computes creased normals.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <vector>

#include "render/aircraft/trike_geometry.h"

namespace trike::render::aircraft::detail {

inline constexpr float kPif = 3.14159265f;

struct Rgb8 {
    uint8_t r, g, b;
};
struct Mat {
    Rgb8 c;
    float rough, metal;
    uint8_t kind;
};

inline const Mat kAlu{{178, 182, 188}, 0.34f, 0.85f, kMatStd};
inline const Mat kWire{{150, 154, 160}, 0.30f, 0.90f, kMatStd};
inline const Mat kGrip{{22, 22, 24}, 0.75f, 0.0f, kMatStd};
inline const Mat kBlack{{20, 21, 23}, 0.55f, 0.0f, kMatStd};
inline const Mat kPolished{{198, 203, 212}, 0.24f, 0.90f, kMatStd};
inline const Mat kTyre{{16, 16, 17}, 0.85f, 0.0f, kMatMatte};
inline const Mat kRim{{196, 198, 202}, 0.28f, 0.9f, kMatStd};
inline const Mat kPaint{{178, 26, 24}, 0.20f, 0.0f, kMatStd};
inline const Mat kWhite{{226, 228, 232}, 0.22f, 0.0f, kMatStd};
inline const Mat kSeat{{34, 36, 44}, 0.80f, 0.0f, kMatMatte};
inline const Mat kSuit{{84, 106, 146}, 0.85f, 0.0f, kMatCloth};
inline const Mat kSuitDark{{26, 28, 34}, 0.85f, 0.0f, kMatMatte};
inline const Mat kHelmet{{232, 232, 236}, 0.16f, 0.0f, kMatStd};
inline const Mat kVisor{{24, 30, 40}, 0.06f, 0.3f, kMatVisor};
inline const Mat kEngine{{84, 86, 90}, 0.45f, 0.7f, kMatStd};
inline const Mat kRadiator{{38, 40, 44}, 0.55f, 0.5f, kMatStd};
inline const Mat kExhaust{{122, 100, 84}, 0.42f, 0.8f, kMatStd};
inline const Mat kBlade{{30, 32, 36}, 0.28f, 0.1f, kMatStd};
inline const Mat kBladeTip{{226, 190, 30}, 0.30f, 0.0f, kMatStd};
inline const Mat kPanel{{27, 28, 31}, 0.62f, 0.0f, kMatMatte};
inline const Mat kBezel{{168, 170, 176}, 0.22f, 0.95f, kMatStd};
inline const Mat kGlass{{120, 150, 170}, 0.04f, 0.0f, kMatGlass};
inline const Mat kSailUp{{232, 233, 236}, 0.55f, 0.0f, kMatSail};
inline const Mat kSailLo{{214, 217, 224}, 0.58f, 0.0f, kMatSail};

// Scratch mesh of one part: positions with per-vertex attributes, triangles, then welded and given normals.
struct Raw {
    struct P {
        Vec3f p;
        float u{0}, v{0}, w{0};
        Mat m;
    };
    std::vector<P> pts;
    std::vector<uint32_t> tri;
    uint32_t add(const Vec3f& p, const Mat& m, float w = 0.0f, float u = 0.0f, float v = 0.0f) {
        pts.push_back({p, u, v, w, m});
        return static_cast<uint32_t>(pts.size() - 1);
    }
    void t(uint32_t a, uint32_t b, uint32_t c) {
        tri.push_back(a);
        tri.push_back(b);
        tri.push_back(c);
    }
};

using Key = std::array<int32_t, 3>;
inline Key keyOf(const Vec3f& p) {
    return {static_cast<int32_t>(std::lround(p.x * 20000.0f)), static_cast<int32_t>(std::lround(p.y * 20000.0f)),
            static_cast<int32_t>(std::lround(p.z * 20000.0f))};
}

struct Builder {
    Mesh m;
    int lod = 0;

    // n0, n1, n2: tessellation per level of detail.
    int seg(int n0, int n1, int n2) const { return lod == 0 ? n0 : (lod == 1 ? n1 : n2); }

    void emit(const char* name, Group g, Raw& r, float creaseDeg = 50.0f) {
        std::map<Key, uint32_t> weld;
        std::vector<uint32_t> w(r.pts.size());
        for (size_t i = 0; i < r.pts.size(); ++i) {
            const auto it = weld.emplace(keyOf(r.pts[i].p), static_cast<uint32_t>(weld.size())).first;
            w[i] = it->second;
        }
        std::vector<uint32_t> tri;
        std::vector<Vec3f> fn;  // area-weighted face normals
        double vol = 0.0;
        const Vec3f o = r.pts.empty() ? Vec3f{} : r.pts[0].p;
        for (size_t i = 0; i + 2 < r.tri.size(); i += 3) {
            const uint32_t a = r.tri[i], b = r.tri[i + 1], c = r.tri[i + 2];
            if (w[a] == w[b] || w[b] == w[c] || w[a] == w[c]) continue;
            const Vec3f pa = r.pts[a].p, pb = r.pts[b].p, pc = r.pts[c].p;
            tri.insert(tri.end(), {a, b, c});
            fn.push_back(cross(pb - pa, pc - pa));
            vol += static_cast<double>(dot(pa - o, cross(pb - o, pc - o)));
        }
        if (tri.empty()) return;
        if (vol < 0.0) {  // outward winding
            for (size_t f = 0; f < fn.size(); ++f) {
                std::swap(tri[3 * f + 1], tri[3 * f + 2]);
                fn[f] = -fn[f];
            }
        }
        std::vector<std::vector<uint32_t>> faces(weld.size());
        for (size_t f = 0; f < fn.size(); ++f)
            for (int k = 0; k < 3; ++k) faces[w[tri[3 * f + static_cast<size_t>(k)]]].push_back(static_cast<uint32_t>(f));

        const float crease = std::cos(creaseDeg * kPif / 180.0f);
        std::map<std::array<int32_t, 4>, uint16_t> out;  // (raw point, quantised normal)
        Part part{name, g, static_cast<uint32_t>(m.idx.size()), 0};
        for (size_t f = 0; f < fn.size(); ++f) {
            const Vec3f nf = normalize(fn[f]);
            for (int k = 0; k < 3; ++k) {
                const uint32_t i = tri[3 * f + static_cast<size_t>(k)];
                Vec3f n{};
                for (uint32_t g2 : faces[w[i]])
                    if (dot(normalize(fn[g2]), nf) >= crease) n = n + fn[g2];
                n = normalize(n);
                if (dot(n, n) < 0.5f) n = nf;
                const std::array<int32_t, 4> key{static_cast<int32_t>(i), static_cast<int32_t>(std::lround(n.x * 511.0f)),
                                                 static_cast<int32_t>(std::lround(n.y * 511.0f)),
                                                 static_cast<int32_t>(std::lround(n.z * 511.0f))};
                auto it = out.find(key);
                if (it == out.end()) {
                    const Raw::P& s = r.pts[i];
                    Vertex v{};
                    v.p[0] = s.p.x;
                    v.p[1] = s.p.y;
                    v.p[2] = s.p.z;
                    v.n[0] = static_cast<int16_t>(std::lround(n.x * 32767.0f));
                    v.n[1] = static_cast<int16_t>(std::lround(n.y * 32767.0f));
                    v.n[2] = static_cast<int16_t>(std::lround(n.z * 32767.0f));
                    v.uv[0] = s.u;
                    v.uv[1] = s.v;
                    v.col[0] = s.m.c.r;
                    v.col[1] = s.m.c.g;
                    v.col[2] = s.m.c.b;
                    v.col[3] = 255;
                    v.mat[0] = static_cast<uint8_t>(std::lround(s.m.rough * 255.0f));
                    v.mat[1] = static_cast<uint8_t>(std::lround(s.m.metal * 255.0f));
                    v.mat[2] = s.m.kind;
                    v.mat[3] = static_cast<uint8_t>(std::lround(s.w * 255.0f));
                    it = out.emplace(key, static_cast<uint16_t>(m.v.size())).first;
                    m.v.push_back(v);
                }
                m.idx.push_back(it->second);
            }
        }
        part.indexCount = static_cast<uint32_t>(m.idx.size()) - part.firstIndex;
        m.parts.push_back(part);
    }

    // Surface through rings of equal size, optionally closed with a fan at both ends.
    static void loftInto(Raw& r, const std::vector<std::vector<uint32_t>>& rings, const Mat& capMat, bool caps) {
        const size_t n = rings.front().size();
        for (size_t i = 0; i + 1 < rings.size(); ++i)
            for (size_t j = 0; j < n; ++j) {
                const uint32_t a = rings[i][j], b = rings[i + 1][j], c = rings[i + 1][(j + 1) % n],
                               d = rings[i][(j + 1) % n];
                r.t(a, b, c);
                r.t(a, c, d);
            }
        if (!caps) return;
        for (int end = 0; end < 2; ++end) {
            const std::vector<uint32_t>& ring = end == 0 ? rings.front() : rings.back();
            Vec3f c{};
            float w = 0.0f;
            for (uint32_t i : ring) {
                c = c + r.pts[i].p;
                w += r.pts[i].w;
            }
            const float k = 1.0f / static_cast<float>(n);
            const uint32_t centre = r.add(c * k, capMat, w * k);
            for (size_t j = 0; j < n; ++j) {
                if (end == 0) r.t(ring[j], ring[(j + 1) % n], centre);
                else r.t(ring[(j + 1) % n], ring[j], centre);
            }
        }
    }

    struct Node {
        Vec3f p;
        float ry, rz;  // half axes in the frame of the path
        float w = 0.0f;
    };
    // Swept tube with elliptic section; `side` fixes the direction of the ry axis.
    void tube(const char* name, Group g, const std::vector<Node>& path, int sides, const Mat& mat,
              Vec3f side = {0, 1, 0}) {
        Raw r;
        std::vector<std::vector<uint32_t>> rings;
        for (size_t i = 0; i < path.size(); ++i) {
            const Vec3f d = normalize(path[std::min(i + 1, path.size() - 1)].p - path[i == 0 ? 0 : i - 1].p);
            Vec3f a = side - d * dot(side, d);
            if (length(a) < 1e-3f) a = Vec3f{1, 0, 0} - d * d.x;
            a = normalize(a);
            const Vec3f b = cross(d, a);
            std::vector<uint32_t> ring;
            for (int j = 0; j < sides; ++j) {
                const float t = 2.0f * kPif * (static_cast<float>(j) + 0.5f) / static_cast<float>(sides);
                ring.push_back(r.add(path[i].p + a * (std::cos(t) * path[i].ry) + b * (std::sin(t) * path[i].rz), mat,
                                     path[i].w));
            }
            rings.push_back(ring);
        }
        loftInto(r, rings, mat, true);
        emit(name, g, r, 62.0f);
    }
    void rod(const char* name, Group g, const Vec3f& a, const Vec3f& b, float rad, int sides, const Mat& mat,
             float wa = 0.0f, float wb = 0.0f) {
        tube(name, g, {{a, rad, rad, wa}, {b, rad, rad, wb}}, sides, mat);
    }

    void ellipsoid(const char* name, Group g, const Vec3f& c, const Vec3f& rad, int nLat, int nLon, const Mat& mat,
                   float w = 0.0f) {
        Raw r;
        std::vector<std::vector<uint32_t>> rings;
        for (int i = 1; i < nLat; ++i) {
            const float a = kPif * static_cast<float>(i) / static_cast<float>(nLat);
            std::vector<uint32_t> ring;
            for (int j = 0; j < nLon; ++j) {
                const float t = 2.0f * kPif * static_cast<float>(j) / static_cast<float>(nLon);
                ring.push_back(r.add(c + Vec3f{rad.x * std::sin(a) * std::cos(t), rad.y * std::sin(a) * std::sin(t),
                                               -rad.z * std::cos(a)},
                                     mat, w));
            }
            rings.push_back(ring);
        }
        for (size_t i = 0; i + 1 < rings.size(); ++i)
            for (int j = 0; j < nLon; ++j) {
                const size_t k = static_cast<size_t>(j), l = static_cast<size_t>((j + 1) % nLon);
                r.t(rings[i][k], rings[i + 1][k], rings[i + 1][l]);
                r.t(rings[i][k], rings[i + 1][l], rings[i][l]);
            }
        const uint32_t top = r.add(c + Vec3f{0, 0, -rad.z}, mat, w), bot = r.add(c + Vec3f{0, 0, rad.z}, mat, w);
        for (int j = 0; j < nLon; ++j) {
            const size_t k = static_cast<size_t>(j), l = static_cast<size_t>((j + 1) % nLon);
            r.t(rings.front()[k], rings.front()[l], top);
            r.t(rings.back()[l], rings.back()[k], bot);
        }
        emit(name, g, r, 80.0f);
    }

    // Rounded box: superellipse sections (exponent e) along axis `ax`, with chamfered ends.
    void roundBox(const char* name, Group g, const Vec3f& c, const Vec3f& ax, const Vec3f& ay, const Vec3f& az,
                  float hx, float hy, float hz, float e, int sides, const Mat& mat, float bevel = 0.25f) {
        Raw r;
        std::vector<std::vector<uint32_t>> rings;
        const float b = bevel * std::min({hx, hy, hz});
        const float xs[4] = {-hx, -hx + b, hx - b, hx};
        const float ks[4] = {1.0f, 0.0f, 0.0f, 1.0f};
        // The coarsest level keeps only the two end sections.
        for (int i = 0; i < 4; i += lod == 2 ? 3 : 1) {
            std::vector<uint32_t> ring;
            for (int j = 0; j < sides; ++j) {
                const float t = 2.0f * kPif * (static_cast<float>(j) + 0.5f) / static_cast<float>(sides);
                const float co = std::cos(t), si = std::sin(t);
                const float y = std::copysign(std::pow(std::fabs(co), 2.0f / e), co) * (hy - ks[i] * b);
                const float z = std::copysign(std::pow(std::fabs(si), 2.0f / e), si) * (hz - ks[i] * b);
                ring.push_back(r.add(c + ax * xs[i] + ay * y + az * z, mat));
            }
            rings.push_back(ring);
        }
        loftInto(r, rings, mat, true);
        emit(name, g, r, 50.0f);
    }

    // Body of revolution about `axis` from a closed (axial, radial) profile: a torus-like shell.
    void revolve(const char* name, Group g, const Vec3f& c, const Vec3f& axis, const Vec3f& r0,
                 const std::vector<std::array<float, 2>>& prof, const std::vector<Mat>& mats, int sides) {
        Raw r;
        const Vec3f a = normalize(axis), u = normalize(r0), v = cross(a, u);
        std::vector<std::vector<uint32_t>> rings;
        for (size_t i = 0; i < prof.size(); ++i) {
            std::vector<uint32_t> ring;
            for (int j = 0; j < sides; ++j) {
                const float t = 2.0f * kPif * static_cast<float>(j) / static_cast<float>(sides);
                ring.push_back(r.add(c + a * prof[i][0] + (u * std::cos(t) + v * std::sin(t)) * prof[i][1],
                                     mats[i % mats.size()]));
            }
            rings.push_back(ring);
        }
        rings.push_back(rings.front());
        loftInto(r, rings, mats[0], false);
        emit(name, g, r, 45.0f);
    }
    void torus(const char* name, Group g, const Vec3f& c, const Vec3f& axis, const Vec3f& r0, float major,
               float minor, int sides, int tubeSides, const Mat& mat) {
        std::vector<std::array<float, 2>> prof;
        for (int i = 0; i < tubeSides; ++i) {
            const float t = 2.0f * kPif * static_cast<float>(i) / static_cast<float>(tubeSides);
            prof.push_back({minor * std::sin(t), major + minor * std::cos(t)});
        }
        revolve(name, g, c, axis, r0, prof, {mat}, sides);
    }
};

}  // namespace trike::render::aircraft::detail
