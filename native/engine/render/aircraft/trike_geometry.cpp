#include "render/aircraft/mesh_builder.h"
#include "render/aircraft/trike_geometry.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>

namespace trike::render::aircraft {
using namespace detail;
namespace {

float smooth01(float e0, float e1, float x) {
    const float t = std::min(1.0f, std::max(0.0f, (x - e0) / (e1 - e0)));
    return t * t * (3.0f - 2.0f * t);
}

}  // namespace

uint32_t Mesh::triangles(Group g) const {
    uint32_t first = 0, count = 0;
    groupRange(g, first, count);
    return count / 3;
}

void Mesh::groupRange(Group g, uint32_t& first, uint32_t& count) const {
    first = 0;
    count = 0;
    for (const Part& p : parts) {
        if (p.group != g) continue;
        if (count == 0) first = p.firstIndex;
        count += p.indexCount;
    }
}

MeshCheck checkPart(const Mesh& m, const Part& p) {
    MeshCheck c;
    std::map<Key, int> weld;
    std::map<std::pair<int, int>, std::pair<int, int>> edges;  // undirected edge -> (forward, backward)
    Vec3f o{};
    bool first = true;
    for (uint32_t i = p.firstIndex; i + 2 < p.firstIndex + p.indexCount; i += 3) {
        int id[3];
        Vec3f q[3];
        for (int k = 0; k < 3; ++k) {
            const Vertex& v = m.v[m.idx[i + static_cast<uint32_t>(k)]];
            q[k] = {v.p[0], v.p[1], v.p[2]};
            id[k] = weld.emplace(keyOf(q[k]), static_cast<int>(weld.size())).first->second;
            const float nx = static_cast<float>(v.n[0]) / 32767.0f, ny = static_cast<float>(v.n[1]) / 32767.0f,
                        nz = static_cast<float>(v.n[2]) / 32767.0f;
            c.maxNormalError = std::max(c.maxNormalError, std::fabs(std::sqrt(nx * nx + ny * ny + nz * nz) - 1.0f));
        }
        if (first) o = q[0];
        first = false;
        c.volume += static_cast<double>(dot(q[0] - o, cross(q[1] - o, q[2] - o))) / 6.0;
        for (int k = 0; k < 3; ++k) {
            const int a = id[k], b = id[(k + 1) % 3];
            auto& e = edges[{std::min(a, b), std::max(a, b)}];
            (a < b ? e.first : e.second) += 1;
        }
    }
    for (const auto& kv : edges) {
        const int n = kv.second.first + kv.second.second;
        if (n == 1) ++c.boundaryEdges;
        else if (n > 2) ++c.nonManifoldEdges;
        else if (kv.second.first != 1) ++c.flippedEdges;
    }
    return c;
}

void wingOutline(const TrikeDims& d, Vec3f o[6]) {
    const float b = d.halfSpan(), tipLe = d.noseX - d.leSweep, tipTe = tipLe - d.tipChord(), z = -0.08f;
    o[0] = {d.noseX, 0.0f, z};
    o[1] = {tipLe, b, z};
    o[2] = {tipTe, b, z};
    o[3] = {d.noseX - d.rootChord, 0.0f, z};
    o[4] = {tipTe, -b, z};
    o[5] = {tipLe, -b, z};
}

Vec3f sailPoint(const TrikeDims& d, float s, float xi, bool upper) {
    const float a = std::min(1.0f, std::fabs(s)), b = d.halfSpan();
    const float y = (s < 0.0f ? -1.0f : 1.0f) * a * b;
    // Planform: straight swept leading edge with a rounded nose and a raked, rounded tip.
    const float tip = smooth01(0.90f, 1.0f, a);
    const float xle = d.noseX - d.leSweep * a - 0.10f * std::exp(-a * 16.0f) - 0.14f * tip * tip;
    float chord = d.rootChord + (d.tipChord() - d.rootChord) * a;
    chord *= 1.0f - 0.28f * tip * tip;
    chord += 0.10f * std::exp(-a * 16.0f);  // the trailing edge stays put under the rounded nose
    const float scallop = a < 0.97f ? 0.022f * std::fabs(std::sin(a * 10.0f * kPif)) : 0.0f;
    const float x = xle - xi * (chord - scallop * xi * xi * xi);
    // Section: mean camber, thickness of the double surface, billow between keel and leading edge, washout, reflex.
    const float camber = (0.075f - 0.030f * a) * 4.0f * xi * (1.0f - xi) * (1.0f - 0.25f * xi) * chord;
    const float tc = 0.105f - 0.040f * a;
    const float th = xi > 0.0f && xi < 1.0f
                         ? tc * chord * std::max(0.10f * (1.0f - xi), 2.2f * std::sqrt(xi) * (1.0f - xi / 0.78f))
                         : 0.0f;
    const float billow = 0.085f * std::sin(kPif * std::min(1.0f, a * 1.04f)) * std::sin(kPif * std::min(1.0f, xi * 0.92f));
    const float washout = 0.155f * a * a * xi * chord;  // about 9 degrees at the tip
    const float reflex = 0.040f * chord * (1.0f - a) * smooth01(0.70f, 1.0f, xi);
    const float batten = 0.010f * xi * xi * (1.0f - xi) * 4.0f * std::fabs(std::sin(a * 10.0f * kPif));
    float z = -0.050f + 0.085f * a * a;  // droop of the leading edge towards the tips
    z += -camber - billow - washout - reflex - batten;
    z += upper ? -0.45f * th : 0.55f * th;
    if (!upper && xi > 0.0f && xi < 1.0f) z += 0.002f;  // keeps the single-surface rear part a closed volume
    return {x, y, z};
}

namespace {

void buildSail(Builder& b, const TrikeDims& d) {
    const int half = b.seg(30, 12, 5), nc = b.seg(16, 7, 4);
    Raw r;
    std::vector<std::vector<uint32_t>> up, lo;
    for (int i = -half; i <= half; ++i) {
        // Denser towards the tips.
        const float t = static_cast<float>(i) / static_cast<float>(half);
        const float s = b.lod == 0 ? t : std::sin(t * kPif * 0.5f) * 0.35f + t * 0.65f;
        std::vector<uint32_t> u, l;
        for (int j = 0; j <= nc; ++j) {
            const float xi = std::pow(static_cast<float>(j) / static_cast<float>(nc), 1.45f);
            u.push_back(r.add(sailPoint(d, s, xi, true), kSailUp, 1.0f, s, xi));
            l.push_back(r.add(sailPoint(d, s, xi, false), kSailLo, 1.0f, s, -std::max(xi, 1e-4f)));
        }
        up.push_back(u);
        lo.push_back(l);
    }
    const size_t n = static_cast<size_t>(nc);
    for (size_t i = 0; i + 1 < up.size(); ++i)
        for (size_t j = 0; j < n; ++j) {
            // upper surface faces up (-z), lower faces down
            r.t(up[i][j], up[i][j + 1], up[i + 1][j + 1]);
            r.t(up[i][j], up[i + 1][j + 1], up[i + 1][j]);
            r.t(lo[i][j], lo[i + 1][j + 1], lo[i][j + 1]);
            r.t(lo[i][j], lo[i + 1][j], lo[i + 1][j + 1]);
        }
    for (int end = 0; end < 2; ++end) {  // tip ribs
        const std::vector<uint32_t>& u = end == 0 ? up.front() : up.back();
        const std::vector<uint32_t>& l = end == 0 ? lo.front() : lo.back();
        for (size_t j = 0; j < n; ++j) {
            if (end == 0) {
                r.t(u[j], l[j], l[j + 1]);
                r.t(u[j], l[j + 1], u[j + 1]);
            } else {
                r.t(u[j], l[j + 1], l[j]);
                r.t(u[j], u[j + 1], l[j + 1]);
            }
        }
    }
    b.emit("sail", Group::Wing, r, 55.0f);
}

void buildWing(Builder& b, const TrikeDims& d) {
    const Group g = Group::Wing;
    buildSail(b, d);
    const int sides = b.seg(10, 6, 4);
    const float bw = d.barHalfWidth;
    const Vec3f bc = d.barCentre;
    const Vec3f nose{d.noseX - 0.08f, 0.0f, -0.035f}, tail{-0.90f, 0.0f, -0.035f};
    // The keel runs just under the lower surface.
    std::vector<Builder::Node> keel;
    for (const float xi : {0.02f, 0.18f, 0.40f, 0.65f, 0.98f}) {
        const Vec3f p = sailPoint(d, 0.0f, xi, false);
        keel.push_back({{p.x, 0.0f, p.z + 0.026f}, 0.027f, 0.027f, 1});
    }
    keel.push_back({{-1.02f, 0, keel.back().p.z + 0.004f}, 0.018f, 0.018f, 1});
    b.tube("keel", g, keel, sides, kAlu);
    // Control frame: base bar between the bar ends, uprights from the bar ends to the keel above the hang point.
    b.rod("base_bar", g, bc + Vec3f{0, -bw, 0}, bc + Vec3f{0, bw, 0}, 0.016f, b.seg(14, 6, 4), kPolished, 1, 1);
    for (int side = -1; side <= 1; side += 2) {
        const float s = static_cast<float>(side);
        const Vec3f end = bc + Vec3f{0, s * bw, 0};
        b.tube(side < 0 ? "upright_l" : "upright_r", g,
               {{end, 0.016f, 0.0105f, 1}, {{0.06f, s * 0.030f, -0.015f}, 0.016f, 0.0105f, 1}}, b.seg(14, 6, 4), kPolished,
               {1, 0, 0});
        if (b.lod < 2) {
            b.rod("grip", g, bc + Vec3f{0, s * 0.22f, 0}, bc + Vec3f{0, s * 0.40f, 0}, 0.020f, sides, kGrip, 1, 1);
            b.ellipsoid("corner", g, end, {0.022f, 0.022f, 0.022f}, b.seg(6, 4, 3), b.seg(10, 6, 4), kBlack, 1.0f);
        }
        const int ws = b.seg(5, 3, 3);
        const float wr = b.lod == 0 ? 0.0036f : 0.0045f;
        const Vec3f wireEnd = bc + Vec3f{0, s * (bw + 0.012f), 0};
        // The side wire meets the lower surface where the cross tube joins the leading edge.
        Vec3f junction = sailPoint(d, s * 0.54f, 0.16f, false);
        junction.z += 0.006f;
        if (b.lod < 2) {
            b.rod("wire_front", g, wireEnd, nose + Vec3f{0, s * 0.012f, 0.012f}, wr, ws, kWire, 1, 1);
            b.rod("wire_rear", g, wireEnd, tail + Vec3f{0, s * 0.012f, 0.012f}, wr, ws, kWire, 1, 1);
        }
        b.rod("wire_side", g, wireEnd, junction, b.lod == 2 ? 0.006f : wr, ws, kWire, 1, 1);
        if (b.lod == 0) {
            b.ellipsoid("wire_tang", g, junction, {0.035f, 0.02f, 0.012f}, 4, 8, kBlack, 1.0f);
            const Vec3f anchors[3] = {nose + Vec3f{0, s * 0.012f, 0.012f}, tail + Vec3f{0, s * 0.012f, 0.012f}, wireEnd};
            const Vec3f far[3] = {wireEnd, wireEnd, junction};
            for (int k = 0; k < 3; ++k) {
                const Vec3f dir = normalize(far[k] - anchors[k]);
                b.tube("wire_tang", g,
                       {{anchors[k], 0.004f, 0.011f, 1}, {anchors[k] + dir * 0.035f, 0.004f, 0.009f, 1},
                        {anchors[k] + dir * 0.075f, 0.0055f, 0.0055f, 1}},
                       6, kPolished);
            }
        }
    }
    if (b.lod < 2) b.ellipsoid("nose_plate", g, nose, {0.09f, 0.045f, 0.022f}, b.seg(6, 4, 3), b.seg(10, 6, 4), kBlack, 1.0f);
}

struct Station {
    float x, hw, zBot, zRim, zTop;
};
constexpr Station kPod[] = {
    {-0.66f, 0.10f, 1.94f, 1.84f, 1.83f}, {-0.55f, 0.24f, 2.05f, 1.72f, 1.80f}, {-0.30f, 0.33f, 2.11f, 1.68f, 1.93f},
    {0.10f, 0.36f, 2.14f, 1.70f, 1.97f},  {0.42f, 0.36f, 2.13f, 1.65f, 1.93f},  {0.62f, 0.355f, 2.11f, 1.56f, 1.60f},
    {0.85f, 0.33f, 2.08f, 1.54f, 1.49f},  {1.08f, 0.28f, 2.03f, 1.56f, 1.50f},  {1.30f, 0.21f, 1.97f, 1.62f, 1.57f},
    {1.45f, 0.15f, 1.92f, 1.67f, 1.64f},  {1.54f, 0.085f, 1.87f, 1.71f, 1.695f}, {1.58f, 0.022f, 1.81f, 1.755f, 1.75f}};
constexpr int kPodStations = static_cast<int>(sizeof kPod / sizeof kPod[0]);

Station podAt(float x) {
    int i = 0;
    while (i + 2 < kPodStations && x > kPod[i + 1].x) ++i;
    const Station &p0 = kPod[std::max(0, i - 1)], &p1 = kPod[i], &p2 = kPod[i + 1],
                  &p3 = kPod[std::min(kPodStations - 1, i + 2)];
    const float t = (x - p1.x) / (p2.x - p1.x), t2 = t * t, t3 = t2 * t;
    auto cr = [&](float a, float b, float c, float e) {
        return 0.5f * (2 * b + (c - a) * t + (2 * a - 5 * b + 4 * c - e) * t2 + (3 * b - a - 3 * c + e) * t3);
    };
    return {x, cr(p0.hw, p1.hw, p2.hw, p3.hw), cr(p0.zBot, p1.zBot, p2.zBot, p3.zBot),
            cr(p0.zRim, p1.zRim, p2.zRim, p3.zRim), cr(p0.zTop, p1.zTop, p2.zTop, p3.zTop)};
}

void buildPod(Builder& b) {
    Raw r;
    const int ns = b.seg(44, 18, 6);
    std::vector<std::vector<uint32_t>> rings;
    const Mat stripe{{232, 234, 238}, 0.22f, 0.0f, kMatStd}, belly{{40, 42, 48}, 0.35f, 0.0f, kMatStd},
        tub{{30, 32, 36}, 0.8f, 0.0f, kMatMatte};
    for (int i = 0; i <= ns; ++i) {
        const float x = kPod[0].x + (kPod[kPodStations - 1].x - kPod[0].x) * static_cast<float>(i) / static_cast<float>(ns);
        const Station s = podAt(x);
        const float h = s.zBot - s.zRim;
        // Right half from the top centre line to the bottom centre line: inside of the tub, rim, flank, belly.
        struct Q {
            float y, z;
            int m;  // 0 tub, 1 paint, 2 stripe, 3 belly
        };
        std::vector<Q> half;
        const float cm = s.zTop > s.zRim + 0.02f ? 1.0f : 0.0f;  // open cockpit: dark interior
        const int tm = cm > 0.0f ? 0 : 1;
        half.push_back({0.0f, s.zTop, tm});
        if (b.lod < 2) half.push_back({0.62f * s.hw, s.zTop - (s.zTop - s.zRim) * 0.10f, tm});
        half.push_back({0.82f * s.hw, s.zRim + 0.004f, tm});
        if (b.lod == 0) half.push_back({0.91f * s.hw, s.zRim - 0.008f, 1});
        half.push_back({0.985f * s.hw, s.zRim + 0.08f * h, 1});
        if (b.lod == 0) half.push_back({1.0f * s.hw, s.zRim + 0.30f * h, 1});
        half.push_back({0.995f * s.hw, s.zRim + 0.46f * h, 2});
        half.push_back({0.96f * s.hw, s.zRim + 0.60f * h, 2});
        if (b.lod < 2) half.push_back({0.82f * s.hw, s.zRim + 0.82f * h, 3});
        if (b.lod == 0) half.push_back({0.56f * s.hw, s.zRim + 0.95f * h, 3});
        half.push_back({0.0f, s.zBot, 3});
        const Mat mats[4] = {tub, kPaint, stripe, belly};
        std::vector<uint32_t> ring;
        for (const Q& q : half) ring.push_back(r.add({x, q.y, q.z}, mats[q.m]));
        for (size_t k = half.size() - 2; k >= 1; --k) ring.push_back(r.add({x, -half[k].y, half[k].z}, mats[half[k].m]));
        rings.push_back(ring);
    }
    Builder::loftInto(r, rings, kPaint, true);
    b.emit("pod", Group::Carriage, r, 48.0f);
}

// Panel joints along the fairing and the moulded binnacle that carries the instruments.
void buildPodDetails(Builder& b) {
    const Group g = Group::Carriage;
    if (b.lod == 0) {
        for (int side = -1; side <= 1; side += 2) {
            const float s = static_cast<float>(side);
            std::vector<Builder::Node> joint, edge;
            for (int i = 0; i <= 14; ++i) {
                const float x = -0.52f + 2.04f * static_cast<float>(i) / 14.0f;
                const Station st = podAt(x);
                const float h = st.zBot - st.zRim;
                joint.push_back({{x, s * 0.998f * st.hw, st.zRim + 0.38f * h}, 0.004f, 0.004f});
                edge.push_back({{x, s * 0.90f * st.hw, st.zRim - 0.004f}, 0.009f, 0.009f});
            }
            b.tube("pod_joint", g, joint, 4, kSeat);
            b.tube("pod_coaming", g, edge, 6, kGrip);
        }
    }
    // Binnacle: from the back of the panel down into the deck of the pod.
    const DashLayout dl;
    Raw r;
    std::vector<std::vector<uint32_t>> rings;
    const int sides = b.seg(20, 9, 5);
    struct S {
        Vec3f c;
        float hw, hh;
    };
    const Vec3f back = dl.centre - dl.normal * 0.05f;
    const S st[3] = {{back, dl.halfW * 0.96f, dl.halfH * 0.96f},
                     {{0.84f, 0, 1.52f}, 0.25f, 0.075f},
                     {{1.00f, 0, 1.585f}, 0.15f, 0.025f}};
    for (const S& k : st) {
        std::vector<uint32_t> ring;
        for (int j = 0; j < sides; ++j) {
            const float t = 2.0f * kPif * (static_cast<float>(j) + 0.5f) / static_cast<float>(sides);
            const float co = std::cos(t), si = std::sin(t);
            ring.push_back(r.add(k.c + dl.right * (std::copysign(std::pow(std::fabs(co), 0.55f), co) * k.hw) +
                                     dl.up * (std::copysign(std::pow(std::fabs(si), 0.55f), si) * k.hh),
                                 kPanel));
        }
        rings.push_back(ring);
    }
    Builder::loftInto(r, rings, kPanel, true);
    b.emit("binnacle", g, r, 55.0f);
}

void buildWindscreen(Builder& b) {
    if (b.lod == 2) return;
    const int ny = b.seg(18, 8, 4), nz = b.seg(5, 3, 2);
    Raw r;
    std::vector<std::vector<uint32_t>> front, back;
    for (int i = 0; i <= ny; ++i) {
        const float t = static_cast<float>(i) / static_cast<float>(ny) * 2.0f - 1.0f;
        const float height = 0.20f * (1.0f - t * t * t * t) + 0.015f;
        std::vector<uint32_t> f, k;
        for (int j = 0; j <= nz; ++j) {
            const float u = static_cast<float>(j) / static_cast<float>(nz);
            const float x = 1.16f - 0.20f * t * t - 0.17f * u, y = t * (0.29f - 0.03f * u), z = 1.515f - height * u + 0.03f * t * t;
            f.push_back(r.add({x, y, z}, kGlass));
            k.push_back(r.add({x - 0.005f, y, z + 0.001f}, kGlass));
        }
        front.push_back(f);
        back.push_back(k);
    }
    const size_t n = static_cast<size_t>(nz), m = static_cast<size_t>(ny);
    std::vector<uint32_t> loop;  // boundary of the front grid
    for (size_t i = 0; i < m; ++i)
        for (size_t j = 0; j < n; ++j) {
            r.t(front[i][j], front[i + 1][j], front[i + 1][j + 1]);
            r.t(front[i][j], front[i + 1][j + 1], front[i][j + 1]);
            r.t(back[i][j], back[i + 1][j + 1], back[i + 1][j]);
            r.t(back[i][j], back[i][j + 1], back[i + 1][j + 1]);
        }
    auto edge = [&](uint32_t a, uint32_t c, uint32_t a2, uint32_t c2) {  // front a->c is a boundary edge
        r.t(c, a, a2);
        r.t(c, a2, c2);
    };
    for (size_t i = 0; i < m; ++i) {
        edge(front[i][0], front[i + 1][0], back[i][0], back[i + 1][0]);
        edge(front[i + 1][n], front[i][n], back[i + 1][n], back[i][n]);
    }
    for (size_t j = 0; j < n; ++j) {
        edge(front[m][j], front[m][j + 1], back[m][j], back[m][j + 1]);
        edge(front[0][j + 1], front[0][j], back[0][j + 1], back[0][j]);
    }
    b.emit("windscreen", Group::Glass, r, 40.0f);
    if (b.lod > 0) return;
    std::vector<Builder::Node> trim;  // edge moulding
    for (int i = 0; i <= 16; ++i) {
        const float t = static_cast<float>(i) / 8.0f - 1.0f;
        const float height = 0.20f * (1.0f - t * t * t * t) + 0.015f;
        trim.push_back({{0.99f - 0.20f * t * t, t * 0.26f, 1.515f - height + 0.03f * t * t}, 0.006f, 0.006f});
    }
    b.tube("screen_trim", Group::Carriage, trim, 6, kGrip, {1, 0, 0});
}

void buildDash(Builder& b) {
    const Group g = Group::Carriage;
    const DashLayout dl;
    const Vec3f n = dl.normal;
    // Panel body: the face plane is at the layout centre, the body extends away from the pilot.
    b.roundBox("dash", g, dl.centre - n * 0.028f, n, dl.right, dl.up, 0.027f, dl.halfW, dl.halfH, 4.5f,
               b.seg(36, 20, 8), kPanel, 0.35f);
    if (b.lod == 2) return;
    b.tube("glareshield", g,
           {{dl.point(-dl.halfW * 0.93f, dl.halfH * 0.88f, -0.004f), 0.008f, 0.008f},
            {dl.point(-dl.halfW * 0.55f, dl.halfH * 1.02f, 0.010f), 0.012f, 0.010f},
            {dl.point(0.0f, dl.halfH * 1.05f, 0.014f), 0.013f, 0.011f},
            {dl.point(dl.halfW * 0.55f, dl.halfH * 1.02f, 0.010f), 0.012f, 0.010f},
            {dl.point(dl.halfW * 0.93f, dl.halfH * 0.88f, -0.004f), 0.008f, 0.008f}},
           b.seg(8, 5, 3), kGrip, {1, 0, 0});
    if (b.lod == 1) return;
    for (int i = 0; i < 9; ++i) {
        const float u = dl.gauge[i][0], v = dl.gauge[i][1], rad = dl.gauge[i][2];
        const bool big = i < 4;
        b.torus("bezel", g, dl.point(u, v, 0.004f), n, dl.right, rad + 0.0035f, big ? 0.0055f : 0.0042f, big ? 22 : 14,
                5, kBezel);
    }
    for (const float* s : {dl.ignA, dl.ignB, dl.start})
        b.torus("switch_collar", g, dl.point(s[0], s[1], 0.003f), n, dl.right, 0.018f, 0.0045f, 16, 6, kBezel);
}

void buildWheel(Builder& b, const char* tyre, const char* rim, Group g, const Vec3f& c, float radius, float width) {
    const int sides = b.seg(24, 12, 8);
    std::vector<std::array<float, 2>> prof;
    std::vector<Mat> mats;
    const float hw = 0.5f * width, ri = radius * 0.56f;
    if (b.lod < 2)
        prof = {{-hw * 0.7f, ri}, {-hw, ri + 0.03f}, {-hw, radius - 0.035f}, {-hw * 0.6f, radius}, {hw * 0.6f, radius},
                {hw, radius - 0.035f}, {hw, ri + 0.03f}, {hw * 0.7f, ri}};
    else
        prof = {{-hw, ri}, {-hw * 0.6f, radius}, {hw * 0.6f, radius}, {hw, ri}};
    b.revolve(tyre, g, c, {0, 1, 0}, {1, 0, 0}, prof, {kTyre}, sides);
    if (b.lod < 2)
        b.tube(rim, g,
               {{c + Vec3f{0, -hw * 0.75f, 0}, ri * 0.55f, ri * 0.55f}, {c + Vec3f{0, -hw * 0.55f, 0}, ri, ri},
                {c + Vec3f{0, hw * 0.55f, 0}, ri, ri}, {c + Vec3f{0, hw * 0.75f, 0}, ri * 0.55f, ri * 0.55f}},
               b.seg(20, 10, 6), kRim, {1, 0, 0});
}

// Teardrop fairing over the upper part of a wheel, with a small upturned winglet on each side of its tail.
void buildSpat(Builder& b, const char* name, Group g, const Vec3f& c, float radius, float width) {
    struct S {
        float x, w, top, bot;  // offsets in wheel radii (w in wheel widths); top above the axle
    };
    const S st[] = {{1.36f, 0.12f, 0.10f, -0.04f}, {1.22f, 0.62f, 0.60f, -0.14f}, {0.90f, 0.92f, 1.04f, -0.22f},
                    {0.35f, 1.05f, 1.28f, -0.25f}, {-0.30f, 1.02f, 1.25f, -0.24f}, {-0.95f, 0.82f, 1.00f, -0.18f},
                    {-1.55f, 0.50f, 0.66f, -0.06f}, {-2.05f, 0.18f, 0.40f, 0.10f}, {-2.30f, 0.05f, 0.29f, 0.20f}};
    const int sides = b.seg(18, 9, 5);
    Raw r;
    std::vector<std::vector<uint32_t>> rings;
    for (int i = 0; i < 9; ++i) {
        if (b.lod == 2 && (i == 1 || i == 4 || i == 7)) continue;
        std::vector<uint32_t> ring;
        const float cy = 0.5f * (st[i].top + st[i].bot), hz = 0.5f * (st[i].top - st[i].bot);
        for (int j = 0; j < sides; ++j) {
            const float t = 2.0f * kPif * (static_cast<float>(j) + 0.5f) / static_cast<float>(sides);
            const float co = std::cos(t), si = std::sin(t);
            const float y = std::copysign(std::pow(std::fabs(co), 0.8f), co) * st[i].w * width * 0.82f;
            const float up = cy + std::copysign(std::pow(std::fabs(si), si > 0.0f ? 0.9f : 0.45f), si) * hz;
            ring.push_back(r.add(c + Vec3f{st[i].x * radius, y, -up * radius}, up < 0.05f ? kWhite : kPaint));
        }
        rings.push_back(ring);
    }
    Builder::loftInto(r, rings, kPaint, true);
    b.emit(name, g, r, 55.0f);
    if (b.lod == 2) return;
    for (int side = -1; side <= 1; side += 2) {  // winglets
        const float s = static_cast<float>(side);
        const Vec3f root = c + Vec3f{-1.75f * radius, s * 0.26f * width, -0.42f * radius};
        const Vec3f tip = root + Vec3f{-0.50f * radius, s * 0.42f * width, -0.55f * radius};
        b.tube("winglet", g,
               {{root, 0.004f, 0.42f * radius}, {(root + tip) * 0.5f + Vec3f{-0.05f * radius, 0, 0}, 0.0035f, 0.30f * radius},
                {tip + Vec3f{-0.08f * radius, 0, 0}, 0.003f, 0.14f * radius}},
               b.seg(8, 6, 4), kWhite, {0, 1, 0});
    }
}

void buildGear(Builder& b, const TrikeDims& d) {
    const Group g = Group::Carriage;
    const int sides = b.seg(10, 6, 4);
    const float mz = d.groundZ - d.mainWheelRadius;
    for (int side = -1; side <= 1; side += 2) {
        const float s = static_cast<float>(side);
        const Vec3f hub{d.mainWheel.x, s * d.mainWheel.y, mz};
        const Vec3f inner = hub + Vec3f{0, -s * 0.085f, 0};
        b.tube(side < 0 ? "gear_leg_l" : "gear_leg_r", g,
               {{{-0.30f, s * 0.22f, 2.02f}, 0.036f, 0.018f}, {inner, 0.030f, 0.015f}}, sides, kWhite, {1, 0, 0});
        if (b.lod < 2) {
            b.rod("gear_brace", g, {-0.55f, s * 0.10f, 1.88f}, inner + Vec3f{0, 0, -0.01f}, 0.014f, sides, kAlu);
            b.rod("axle", g, inner, hub, 0.014f, sides, kAlu);
        }
        if (b.lod == 0) {
            const Vec3f top{-0.33f, s * 0.17f, 1.83f}, foot = inner * 0.62f + Vec3f{-0.30f, s * 0.22f, 2.02f} * 0.38f;
            const Vec3f along = normalize(foot - top);
            b.rod("damper", g, top, foot, 0.011f, 8, kPolished);
            for (int k = 0; k < 6; ++k)
                b.torus("spring", g, top + (foot - top) * (0.22f + 0.11f * static_cast<float>(k)), along, {1, 0, 0}, 0.026f,
                        0.006f, 8, 4, kBlack);
        }
        buildWheel(b, side < 0 ? "wheel_l" : "wheel_r", "hub", g, hub, d.mainWheelRadius, 0.11f);
        buildSpat(b, side < 0 ? "spat_l" : "spat_r", g, hub, d.mainWheelRadius, 0.13f);
    }
    // Steering nose wheel.
    const Group sg = Group::Steer;
    const Vec3f hub{d.noseWheelX, 0.0f, d.groundZ - d.noseWheelRadius};
    for (int side = -1; side <= 1; side += 2) {
        const float s = static_cast<float>(side);
        b.rod(side < 0 ? "fork_l" : "fork_r", sg, {1.24f, s * 0.055f, 1.88f}, hub + Vec3f{0, s * 0.075f, 0}, 0.017f,
              sides, kAlu);
    }
    b.rod("fork_crown", sg, {1.21f, 0, 1.74f}, {1.245f, 0, 1.91f}, 0.03f, sides, kAlu);
    if (b.lod < 2) b.rod("axle_nose", sg, hub + Vec3f{0, -0.078f, 0}, hub + Vec3f{0, 0.078f, 0}, 0.012f, sides, kAlu);
    buildWheel(b, "wheel_nose", "hub_nose", sg, hub, d.noseWheelRadius, 0.09f);
    buildSpat(b, "spat_nose", sg, hub, d.noseWheelRadius, 0.115f);
}

void buildStructure(Builder& b) {
    const Group g = Group::Carriage;
    const int sides = b.seg(12, 8, 4);
    b.tube("mast", g, {{{0.00f, 0, 0.09f}, 0.026f, 0.034f}, {{-0.20f, 0, 0.90f}, 0.026f, 0.052f}, {{-0.42f, 0, 1.90f}, 0.026f, 0.042f}},
           sides, kAlu);
    b.tube("front_strut", g, {{{0.075f, 0, 0.11f}, 0.0095f, 0.022f}, {{1.22f, 0, 1.79f}, 0.0095f, 0.022f}}, b.seg(12, 6, 4),
           kPolished);
    b.rod("base_tube", g, {1.24f, 0, 1.88f}, {-0.70f, 0, 1.92f}, 0.032f, sides, kAlu);
    b.roundBox("hang_bracket", g, {0.0f, 0, 0.040f}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}, 0.055f, 0.026f, 0.065f, 3.0f,
               b.seg(12, 8, 4), kBlack);
    if (b.lod < 2) {
        b.rod("engine_mount_up", g, {-0.27f, 0, 1.25f}, {-0.70f, 0, 1.38f}, 0.022f, sides, kAlu);
        b.rod("engine_mount_lo", g, {-0.42f, 0, 1.90f}, {-0.76f, 0, 1.60f}, 0.022f, sides, kAlu);
    }
}

void buildSeatsAndPilot(Builder& b) {
    const Group g = Group::Carriage;
    const Vec3f x{1, 0, 0}, y{0, 1, 0}, z{0, 0, 1};
    const int rs = b.seg(20, 9, 4);
    b.roundBox("seat_front", g, {0.02f, 0, 1.815f}, x, y, z, 0.17f, 0.17f, 0.045f, 3.5f, rs, kSeat);
    Vec3f up = normalize({-0.26f, 0.0f, -0.97f});
    Vec3f fwd = cross(y, up);
    if (fwd.x < 0.0f) fwd = -fwd;
    b.roundBox("backrest_front", g, {-0.205f, 0, 1.56f}, up, y, fwd, 0.22f, 0.16f, 0.040f, 3.5f, rs, kSeat);
    if (b.lod < 2) b.roundBox("seat_rear", g, {-0.40f, 0, 1.66f}, x, y, z, 0.15f, 0.17f, 0.045f, 3.5f, rs, kSeat);
    b.roundBox("backrest_rear", g, {-0.59f, 0, 1.38f}, up, y, fwd, 0.25f, 0.17f, 0.042f, 3.5f, rs, kSeat);

    const int ts = b.seg(12, 8, 4);
    // Legs (inside the pod below the rim).
    for (int side = -1; side <= 1; side += 2) {
        const float s = static_cast<float>(side);
        if (b.lod < 2) b.tube("leg", Group::Pilot,
               {{{-0.02f, s * 0.10f, 1.73f}, 0.085f, 0.085f}, {{0.42f, s * 0.19f, 1.62f}, 0.060f, 0.060f},
                {{0.56f, s * 0.20f, 1.67f}, 0.055f, 0.055f}, {{0.84f, s * 0.17f, 1.90f}, 0.042f, 0.042f}},
               ts, kSuitDark);
    }
    const Group h = Group::Head;
    b.tube("torso", h,
           {{{0.00f, 0, 1.76f}, 0.14f, 0.10f}, {{-0.055f, 0, 1.55f}, 0.135f, 0.095f}, {{-0.11f, 0, 1.30f}, 0.19f, 0.11f},
            {{-0.135f, 0, 1.16f}, 0.21f, 0.095f}, {{-0.14f, 0, 1.09f}, 0.09f, 0.06f}},
           b.seg(16, 10, 6), kSuit);
    b.rod("neck", h, {-0.135f, 0, 1.11f}, {-0.09f, 0, 0.99f}, 0.052f, ts, kSuitDark);
    const Vec3f hc{-0.065f, 0, 0.875f};
    b.ellipsoid("helmet", h, hc, {0.145f, 0.130f, 0.135f}, b.seg(14, 8, 5), b.seg(22, 14, 8), kHelmet);
    if (b.lod < 2)
        b.tube("visor", h,
               {{hc + Vec3f{0.095f, -0.105f, -0.008f}, 0.010f, 0.030f}, {hc + Vec3f{0.138f, -0.058f, -0.010f}, 0.016f, 0.046f},
                {hc + Vec3f{0.152f, 0.0f, -0.010f}, 0.016f, 0.048f}, {hc + Vec3f{0.138f, 0.058f, -0.010f}, 0.016f, 0.046f},
                {hc + Vec3f{0.095f, 0.105f, -0.008f}, 0.010f, 0.030f}},
               b.seg(10, 6, 4), kVisor, {1, 0, 0});
}

void buildEngine(Builder& b, const TrikeDims& d) {
    const Group g = Group::Carriage;
    const Vec3f x{1, 0, 0}, y{0, 1, 0}, z{0, 0, 1};
    const int rs = b.seg(20, 9, 4);
    const float hz = d.propHub.z;
    b.roundBox("engine_block", g, {-0.76f, 0, hz + 0.05f}, x, y, z, 0.15f, 0.13f, 0.13f, 4.0f, rs, kEngine);
    if (b.lod < 2) b.roundBox("gearbox", g, {-0.94f, 0, hz}, x, y, z, 0.055f, 0.095f, 0.11f, 2.4f, rs, kEngine);
    if (b.lod < 2) b.roundBox("radiator", g, {-0.70f, 0, 1.13f}, x, y, z, 0.035f, 0.21f, 0.13f, 6.0f, rs, kRadiator, 0.3f);
    if (b.lod < 2) b.rod("prop_shaft", g, {-0.96f, 0, hz}, {d.propHub.x + 0.03f, 0, hz}, 0.035f, b.seg(12, 8, 4), kAlu);
    for (int side = -1; side <= 1; side += 2) {
        const float s = static_cast<float>(side);
        b.roundBox(side < 0 ? "cyl_a" : "cyl_b", g, {-0.76f, s * 0.19f, hz + 0.06f}, y, x, z, 0.075f, 0.13f, 0.075f,
                   3.0f, rs, kBlack);
        if (b.lod == 2) continue;
        b.tube("exhaust_pipe", g,
               {{{-0.70f, s * 0.19f, hz + 0.11f}, 0.022f, 0.022f}, {{-0.66f, s * 0.22f, hz + 0.21f}, 0.022f, 0.022f},
                {{-0.71f, s * 0.14f, hz + 0.31f}, 0.022f, 0.022f}},
               b.seg(10, 6, 4), kExhaust, {1, 0, 0});
        b.rod("coolant_hose", g, {-0.71f, s * 0.15f, 1.22f}, {-0.76f, s * 0.12f, hz - 0.04f}, 0.018f, b.seg(8, 5, 3), kGrip);
        if (b.lod == 0) {
            for (int k = 0; k < 5; ++k)
                b.roundBox("cyl_fin", g, {-0.76f, s * (0.135f + 0.027f * static_cast<float>(k)), hz + 0.06f}, y, x, z,
                           0.0045f, 0.150f - 0.004f * static_cast<float>(k), 0.096f - 0.004f * static_cast<float>(k), 3.0f,
                           8, kEngine);
            b.roundBox("rocker_cover", g, {-0.76f, s * 0.278f, hz + 0.06f}, y, x, z, 0.018f, 0.095f, 0.050f, 3.0f, 10,
                       kPolished);
        }
    }
    b.tube("exhaust", g,
           {{{-0.72f, -0.24f, hz + 0.33f}, 0.035f, 0.035f}, {{-0.72f, -0.18f, hz + 0.33f}, 0.065f, 0.065f},
            {{-0.72f, 0.18f, hz + 0.33f}, 0.065f, 0.065f}, {{-0.72f, 0.24f, hz + 0.33f}, 0.035f, 0.035f},
            {{-0.90f, 0.29f, hz + 0.33f}, 0.022f, 0.022f}},
           b.seg(14, 10, 5), kExhaust, {1, 0, 0});
}

void buildProp(Builder& b, const TrikeDims& d) {
    const Vec3f hub = d.propHub;
    const int nr = b.seg(10, 5, 2), sides = b.seg(10, 6, 4);
    for (int k = 0; k < 3; ++k) {
        const float a = 2.0f * kPif * static_cast<float>(k) / 3.0f;
        const Vec3f radial{0.0f, std::sin(a), -std::cos(a)}, tang{0.0f, std::cos(a), std::sin(a)};
        Raw r;
        std::vector<std::vector<uint32_t>> rings;
        for (int i = 0; i <= nr; ++i) {
            const float t = static_cast<float>(i) / static_cast<float>(nr);
            const float rad = 0.085f + (d.propRadius - 0.085f) * t;
            const float chord = (0.070f + 0.085f * std::sin(kPif * std::min(1.0f, t * 0.82f + 0.10f))) * (1.0f - 0.5f * t * t * t * t);
            const float thick = 0.018f * (1.0f - 0.8f * t) + 0.003f;
            const float twist = (34.0f - 23.0f * t) * kPif / 180.0f;  // blade angle from the rotation plane
            const Vec3f cdir = tang * std::cos(twist) + Vec3f{std::sin(twist), 0, 0};
            const Vec3f tdir = normalize(cross(radial, cdir));
            std::vector<uint32_t> ring;
            for (int j = 0; j < sides; ++j) {
                const float q = 2.0f * kPif * static_cast<float>(j) / static_cast<float>(sides);
                ring.push_back(r.add(hub + radial * rad + cdir * (std::cos(q) * 0.5f * chord) +
                                         tdir * (std::sin(q) * 0.5f * thick),
                                     t > 0.90f ? kBladeTip : kBlade));
            }
            rings.push_back(ring);
        }
        Builder::loftInto(r, rings, kBladeTip, true);
        b.emit("blade", Group::Prop, r, 60.0f);
    }
    b.tube("spinner", Group::Prop,
           {{hub + Vec3f{0.075f, 0, 0}, 0.098f, 0.098f}, {hub + Vec3f{-0.03f, 0, 0}, 0.095f, 0.095f},
            {hub + Vec3f{-0.09f, 0, 0}, 0.065f, 0.065f}, {hub + Vec3f{-0.125f, 0, 0}, 0.014f, 0.014f}},
           b.seg(18, 10, 5), kWhite);
    b.tube("prop_disc", Group::PropDisc,
           {{hub + Vec3f{0.002f, 0, 0}, d.propRadius, d.propRadius}, {hub + Vec3f{-0.002f, 0, 0}, d.propRadius, d.propRadius}},
           b.seg(40, 24, 12), kBlade);
}

}  // namespace

Mesh buildTrike(const TrikeDims& d, int lod) {
    Builder b;
    b.lod = lod < 0 ? 0 : (lod > 2 ? 2 : lod);
    b.m.v.reserve(b.lod == 0 ? 24000 : 8000);
    b.m.idx.reserve(b.lod == 0 ? 60000 : 20000);
    // Carriage group.
    buildStructure(b);
    buildPod(b);
    buildPodDetails(b);
    buildSeatsAndPilot(b);
    buildEngine(b, d);
    buildDash(b);
    buildGear(b, d);
    buildWing(b, d);
    buildWindscreen(b);
    buildProp(b, d);
    // Order parts (and their indices) by group so that each group is one draw.
    std::vector<Part> parts = b.m.parts;
    std::stable_sort(parts.begin(), parts.end(), [](const Part& a, const Part& c) { return a.group < c.group; });
    std::vector<uint16_t> idx;
    idx.reserve(b.m.idx.size());
    for (Part& p : parts) {
        const uint32_t first = static_cast<uint32_t>(idx.size());
        idx.insert(idx.end(), b.m.idx.begin() + p.firstIndex, b.m.idx.begin() + p.firstIndex + p.indexCount);
        p.firstIndex = first;
    }
    b.m.idx = std::move(idx);
    b.m.parts = std::move(parts);
    return b.m;
}

}  // namespace trike::render::aircraft
