#include "render/aircraft/pilot_arms.h"

#include <algorithm>
#include <cmath>
#include <utility>

#include "render/aircraft/mesh_builder.h"

namespace trike::render::aircraft {
using namespace detail;
namespace {

constexpr float kUpperLen = 0.34f, kForeLen = 0.32f;
constexpr float kGripY = 0.30f;  // hand centre along the bar from the middle [m]

const Mat kSleeve{{84, 106, 146}, 0.85f, 0.0f, kMatCloth}, kSleeveTrim{{128, 132, 142}, 0.8f, 0.0f, kMatCloth},
    kLeather{{108, 98, 90}, 0.46f, 0.0f, kMatCloth}, kKnuckle{{176, 150, 118}, 0.6f, 0.0f, kMatCloth},
    kStitch{{150, 138, 114}, 0.8f, 0.0f, kMatCloth}, kStrap{{112, 40, 36}, 0.6f, 0.0f, kMatCloth};

Mat shaded(const Mat& m, float k) {
    auto s = [k](uint8_t c) { return static_cast<uint8_t>(std::min(255.0f, static_cast<float>(c) * k + 0.5f)); };
    return {{s(m.c.r), s(m.c.g), s(m.c.b)}, m.rough, m.metal, m.kind};
}

// Right arm rest targets; the left arm mirrors them.
Vec3f shoulderRest() { return {-0.135f, 0.200f, 1.19f}; }
Vec3f wristRest(const TrikeDims& d) { return d.barCentre + Vec3f{-0.088f, kGripY, -0.010f}; }

ArmJoints solve(const Vec3f& shoulder, const Vec3f& wrist, float side, float* lean) {
    ArmJoints j{shoulder, {}, wrist};
    Vec3f d = wrist - shoulder;
    float len = length(d);
    const Vec3f n = d * (1.0f / len);
    const float reach = 0.985f * (kUpperLen + kForeLen);
    *lean = 0.0f;
    if (len > reach) {
        j.shoulder = shoulder + n * (len - reach);
        *lean = len - reach;
        len = reach;
    }
    len = std::max(len, std::fabs(kUpperLen - kForeLen) + 0.02f);
    const float a = (kUpperLen * kUpperLen - kForeLen * kForeLen + len * len) / (2.0f * len);
    const float h = std::sqrt(std::max(0.0f, kUpperLen * kUpperLen - a * a));
    Vec3f pole{-0.15f, side * 0.80f, 0.60f};  // elbows out and down
    pole = normalize(pole - n * dot(pole, n));
    j.elbow = j.shoulder + n * a + pole * h;
    return j;
}

// Orthonormal frame with x along the bone and y near the plane normal of the arm.
Bone frame(const Vec3f& from, const Vec3f& to, const Vec3f& normal) {
    Bone f;
    f.x = normalize(to - from);
    f.y = normalize(normal - f.x * dot(normal, f.x));
    f.z = cross(f.x, f.y);
    f.t = from;
    return f;
}

// The transform that carries frame a onto frame b.
Bone between(const Bone& a, const Bone& b) {
    Bone r;
    auto col = [&](float ax, float ay, float az) { return b.x * ax + b.y * ay + b.z * az; };
    r.x = col(a.x.x, a.y.x, a.z.x);
    r.y = col(a.x.y, a.y.y, a.z.y);
    r.z = col(a.x.z, a.y.z, a.z.z);
    r.t = b.t - r.rotate(a.t);
    return r;
}

struct Ring {
    Vec3f c, ay, az;  // centre and half axis directions
    float ry, rz;
    float bone;       // uv.x
};

// Closed shell through elliptic rings; `shade(i, j, angle)` gives the material and a radius factor of a ring vertex.
template <class Fn>
void loft(Builder& b, const char* name, const std::vector<Ring>& rings, int sides, float crease, Fn shade) {
    Raw r;
    std::vector<std::vector<uint32_t>> ids;
    for (size_t i = 0; i < rings.size(); ++i) {
        const Ring& g = rings[i];
        std::vector<uint32_t> ring;
        for (int j = 0; j < sides; ++j) {
            const float t = 2.0f * kPif * (static_cast<float>(j) + 0.5f) / static_cast<float>(sides);
            const std::pair<Mat, float> s = shade(i, t);
            ring.push_back(r.add(g.c + g.ay * (std::cos(t) * g.ry * s.second) + g.az * (std::sin(t) * g.rz * s.second),
                                 s.first, 0.0f, g.bone));
        }
        ids.push_back(ring);
    }
    // Caps take the bone of their ring.
    const size_t n = static_cast<size_t>(sides);
    for (size_t i = 0; i + 1 < ids.size(); ++i)
        for (size_t j = 0; j < n; ++j) {
            r.t(ids[i][j], ids[i + 1][j], ids[i + 1][(j + 1) % n]);
            r.t(ids[i][j], ids[i + 1][(j + 1) % n], ids[i][(j + 1) % n]);
        }
    for (int end = 0; end < 2; ++end) {
        const size_t i = end == 0 ? 0 : ids.size() - 1;
        const uint32_t centre = r.add(rings[i].c, shade(i, 0.0f).first, 0.0f, rings[i].bone);
        for (size_t j = 0; j < n; ++j) {
            if (end == 0) r.t(ids[i][j], ids[i][(j + 1) % n], centre);
            else r.t(ids[i][(j + 1) % n], ids[i][j], centre);
        }
    }
    b.emit(name, Group::Pilot, r, crease);
}

// Rings along a path with a consistent section orientation (`side` is the ry direction).
struct Node {
    Vec3f p;
    float ry, rz, bone;
};
std::vector<Ring> sweep(const std::vector<Node>& path, const Vec3f& side) {
    std::vector<Ring> rings;
    for (size_t i = 0; i < path.size(); ++i) {
        const Vec3f d = normalize(path[std::min(i + 1, path.size() - 1)].p - path[i == 0 ? 0 : i - 1].p);
        const Vec3f a = normalize(side - d * dot(side, d));
        rings.push_back({path[i].p, a, cross(d, a), path[i].ry, path[i].rz, path[i].bone});
    }
    return rings;
}

float ramp(float e0, float e1, float x) {
    const float t = std::min(1.0f, std::max(0.0f, (x - e0) / (e1 - e0)));
    return t * t * (3.0f - 2.0f * t);
}

// Jacket sleeve: shoulder to just inside the glove cuff, with a rounded elbow, forearm bulge and cloth folds.
void buildSleeve(Builder& b, const ArmJoints& j) {
    const int detail = b.lod;
    const int sides = b.seg(18, 8, 6), n = b.seg(34, 9, 4);
    const Vec3f u1 = normalize(j.elbow - j.shoulder), u2 = normalize(j.wrist - j.elbow);
    const float l1 = length(j.elbow - j.shoulder), l2 = length(j.wrist - j.elbow), round = 0.075f;
    const float total = l1 + l2 - 0.035f;
    auto at = [&](float s) {
        if (s < l1 - round) return j.shoulder + u1 * s;
        if (s > l1 + round) return j.elbow + u2 * (s - l1);
        const float t = (s - (l1 - round)) / (2.0f * round);
        const Vec3f p0 = j.elbow - u1 * round, p2 = j.elbow + u2 * round;
        return p0 * ((1 - t) * (1 - t)) + j.elbow * (2 * t * (1 - t)) + p2 * (t * t);
    };
    struct K {
        float s, r;
    };
    const K key[] = {{0.0f, 0.066f},           {0.10f, 0.058f},        {l1 - 0.09f, 0.047f},  {l1, 0.049f},
                     {l1 + 0.08f, 0.050f},     {l1 + 0.19f, 0.040f},   {total - 0.06f, 0.033f},
                     {total - 0.03f, 0.031f},  {total, 0.024f}};
    auto radius = [&](float s) {
        int i = 0;
        while (i < 7 && s > key[i + 1].s) ++i;
        const float t = (s - key[i].s) / (key[i + 1].s - key[i].s);
        return key[i].r + (key[i + 1].r - key[i].r) * std::min(1.0f, std::max(0.0f, t));
    };
    std::vector<Node> path;
    std::vector<float> along;
    path.push_back({j.shoulder - u1 * 0.028f, 0.038f, 0.038f, 0.0f});  // domed shoulder end
    along.push_back(-0.028f);
    for (int i = 0; i <= n; ++i) {
        const float s = total * static_cast<float>(i) / static_cast<float>(n);
        const float r = radius(s);
        path.push_back({at(s), r, r, ramp(l1 - 0.07f, l1 + 0.07f, s)});
        along.push_back(s);
    }
    loft(b, "sleeve", sweep(path, {0, 1, 0}), sides, 70.0f, [&](size_t i, float a) {
        const float s = along[i];
        float fold = 0.0f;
        if (detail == 0) {
            // Creases gather inside the elbow and above the cuff; a slow wave elsewhere.
            const float elbow = std::exp(-((s - l1) * (s - l1)) / (0.065f * 0.065f));
            const float cuff = std::exp(-((s - total + 0.045f) * (s - total + 0.045f)) / (0.045f * 0.045f));
            fold = 0.135f * elbow * std::sin(s * 175.0f + 1.7f * std::sin(a + 0.6f) + 0.8f * std::sin(2.0f * a)) +
                   0.130f * cuff * std::sin(s * 235.0f + 1.4f * std::sin(a * 2.0f)) +
                   0.050f * std::sin(s * 55.0f + 2.0f * a) * ramp(0.0f, 0.06f, s);
        }
        const bool band = detail < 2 && s > l1 + 0.15f && s < l1 + 0.185f;
        const Mat m = shaded(band ? kSleeveTrim : kSleeve, 1.0f + 2.2f * std::max(-0.12f, std::min(fold, 0.1f)));
        return std::pair<Mat, float>(m, 1.0f + fold);
    });
}

// A point of the hand cross-section plane: polar around the bar axis, angle 0 forward, 90 degrees up.
Vec3f aroundBar(const Vec3f& hand, float deg, float r, float y) {
    const float a = deg * kPif / 180.0f;
    return hand + Vec3f{std::cos(a) * r, y, -std::sin(a) * r};
}

void buildHand(Builder& b, const TrikeDims& d, const Vec3f& elbow) {
    const Vec3f hand = d.barCentre + Vec3f{0, kGripY, 0};
    const Vec3f wrist = wristRest(d), fore = normalize(wrist - elbow), y{0, 1, 0};

    // Palm and back of the hand: from the wrist over the top of the tube to the knuckles.
    struct P {
        float deg, r, hw, ht, bone;  // polar around the tube
    };
    const P palm[] = {{175.0f, 0.090f, 0.029f, 0.022f, 1.5f},  {166.0f, 0.074f, 0.034f, 0.022f, 1.85f},
                      {154.0f, 0.058f, 0.040f, 0.018f, 2.0f},  {143.0f, 0.047f, 0.043f, 0.0155f, 2.0f},
                      {134.0f, 0.0410f, 0.043f, 0.0125f, 2.0f}, {129.0f, 0.0385f, 0.040f, 0.0095f, 2.0f},
                      {124.0f, 0.0350f, 0.032f, 0.0050f, 2.0f}};
    std::vector<Node> path;
    for (int i = 0; i < 7; ++i) {
        if (b.lod > 0 && (i == 1 || i == 3 || i == 5)) continue;
        path.push_back({aroundBar(hand, palm[i].deg, palm[i].r, 0.0f), palm[i].hw, palm[i].ht, palm[i].bone});
    }
    const std::vector<Ring> rings = sweep(path, y);
    loft(b, "glove", rings, b.seg(16, 8, 6), 75.0f, [&](size_t i, float a) {
        // Outer face: the ring vertex points away from the bar axis.
        const Vec3f out = rings[i].az * std::sin(a), from = rings[i].c - hand;
        const bool back = out.x * from.x + out.z * from.z > 0.6f * std::sqrt(from.x * from.x + from.z * from.z);
        const bool panel = b.lod == 0 && i >= 4 && i <= 5 && back;
        return std::pair<Mat, float>(panel ? kKnuckle : shaded(kLeather, back ? 1.12f : 0.9f), 1.0f);
    });
    auto plain = [](const Mat& m) {
        return [m](size_t, float) { return std::pair<Mat, float>(m, 1.0f); };
    };

    // Cuff: gauntlet over the sleeve end with a wrist strap.
    {
        std::vector<Node> cuff = {{wrist - fore * 0.070f, 0.037f, 0.036f, 1.0f}, {wrist - fore * 0.064f, 0.041f, 0.040f, 1.0f},
                                  {wrist - fore * 0.028f, 0.0325f, 0.029f, 1.0f}, {wrist + fore * 0.004f, 0.029f, 0.022f, 1.5f}};
        if (b.lod == 2) cuff.erase(cuff.begin() + 1);
        loft(b, "cuff", sweep(cuff, y), b.seg(16, 8, 5), 55.0f, plain(kLeather));
        if (b.lod == 0) {
            const std::vector<Node> strap = {{wrist - fore * 0.038f, 0.0340f, 0.0305f, 1.0f},
                                             {wrist - fore * 0.035f, 0.0362f, 0.0327f, 1.0f},
                                             {wrist - fore * 0.022f, 0.0340f, 0.0305f, 1.1f},
                                             {wrist - fore * 0.019f, 0.0310f, 0.0275f, 1.1f}};
            loft(b, "cuff", sweep(strap, y), 16, 50.0f, plain(kStrap));
        }
    }
    if (b.lod == 2) return;

    // Stitched points: three raised seams along the back of the hand towards the gaps between the fingers.
    if (b.lod == 0) {
        for (int k = -1; k <= 1; ++k) {
            const float lane = static_cast<float>(k);
            std::vector<Node> seam;
            for (int i = 1; i < 6; ++i) {
                const Ring& g = rings[static_cast<size_t>(i)];
                // The section is elliptic: keep the seam just proud of it at this distance across.
                const float across = lane * (0.012f + 0.0014f * static_cast<float>(i));
                const float h = std::sqrt(1.0f - (across / g.ry) * (across / g.ry));
                const float out = dot(g.az, g.c - hand) > 0.0f ? 1.0f : -1.0f;  // the face away from the tube
                const Vec3f at = g.c + Vec3f{0, across, 0} + g.az * (out * (g.rz * h + 0.0006f));
                seam.push_back({at, 0.0017f, 0.0017f, g.bone});
            }
            loft(b, "glove", sweep(seam, y), 4, 60.0f, plain(kStitch));
        }
    }

    // Fingers wrapped over and under the tube, index on the inboard side.
    struct F {
        float y, r, end;
    };
    const F fingers[4] = {{-0.0330f, 0.0097f, -48.0f}, {-0.0110f, 0.0100f, -70.0f},
                          {0.0112f, 0.0096f, -60.0f}, {0.0328f, 0.0086f, -32.0f}};
    if (b.lod == 1) {  // mitten
        std::vector<Node> m;
        for (const float a : {124.0f, 62.0f, 0.0f, -55.0f})
            m.push_back({aroundBar(hand, a, 0.033f, 0.0f), 0.040f, a < -50.0f ? 0.007f : 0.0105f, 2.0f});
        loft(b, "finger", sweep(m, y), 8, 70.0f, plain(kLeather));
    } else {
        for (const F& f : fingers) {
            const float start = 130.0f, span = start - f.end;
            // fraction of the curl, distance from the bar axis, radius factor
            const float seg[10][3] = {{0.00f, 0.0350f, 1.12f}, {0.07f, 0.0378f, 1.22f}, {0.22f, 0.0322f, 0.93f},
                                      {0.36f, 0.0338f, 1.06f}, {0.42f, 0.0336f, 1.04f}, {0.56f, 0.0314f, 0.91f},
                                      {0.69f, 0.0322f, 0.98f}, {0.80f, 0.0308f, 0.86f}, {0.93f, 0.0302f, 0.82f},
                                      {1.00f, 0.0298f, 0.48f}};
            std::vector<Node> path2;
            for (const auto& s : seg)
                path2.push_back({aroundBar(hand, start - span * s[0], s[1], f.y), f.r * s[2], f.r * s[2], 2.0f});
            const std::vector<Ring> fr = sweep(path2, y);
            loft(b, "finger", fr, 8, 75.0f, [&](size_t i, float a) {
                // Darker towards the neighbouring finger (contact shade) and in the joint creases.
                const float c = std::fabs(std::cos(a));
                const bool joint = i == 2 || i == 5;
                const float k = (1.05f - 0.30f * c * c) * (joint ? 0.82f : 1.0f) * (i == 1 ? 1.15f : 1.0f);
                return std::pair<Mat, float>(shaded(kLeather, k), 1.0f);
            });
        }
    }

    // Thumb: from the heel of the hand under the tube.
    std::vector<Node> t = {{hand + Vec3f{-0.064f, -0.022f, -0.012f}, 0.0175f, 0.0165f, 1.9f},
                           {hand + Vec3f{-0.042f, -0.042f, 0.002f}, 0.0140f, 0.0140f, 2.0f},
                           {hand + Vec3f{-0.020f, -0.048f, 0.024f}, 0.0122f, 0.0122f, 2.0f},
                           {hand + Vec3f{-0.002f, -0.047f, 0.031f}, 0.0108f, 0.0108f, 2.0f},
                           {hand + Vec3f{0.015f, -0.045f, 0.028f}, 0.0095f, 0.0095f, 2.0f},
                           {hand + Vec3f{0.023f, -0.044f, 0.023f}, 0.0050f, 0.0050f, 2.0f}};
    if (b.lod == 1) t = {t[0], t[2], t[4]};
    loft(b, "thumb", sweep(t, y), b.seg(10, 6, 4), 75.0f, plain(kLeather));
}

}  // namespace

ArmPose solveArms(const TrikeDims& d, float wingPitch, float wingRoll) {
    const Quat q = Quat::fromEuler(static_cast<double>(wingRoll), static_cast<double>(wingPitch), 0.0);
    auto rot = [&](const Vec3f& v) {
        const Vec3 r = q.rotate({static_cast<double>(v.x), static_cast<double>(v.y), static_cast<double>(v.z)});
        return Vec3f{static_cast<float>(r.x), static_cast<float>(r.y), static_cast<float>(r.z)};
    };
    ArmPose p;
    for (int a = 0; a < 2; ++a) {
        const float side = a == 0 ? -1.0f : 1.0f;
        auto mirror = [side](Vec3f v) {
            v.y *= side;
            return v;
        };
        const Vec3f s0 = mirror(shoulderRest()), w0 = mirror(wristRest(d));
        float restLean = 0.0f, lean = 0.0f;
        const ArmJoints rest = solve(s0, w0, side, &restLean);
        const ArmJoints now = solve(s0, rot(w0), side, &lean);
        const Vec3f n0 = cross(rest.elbow - rest.shoulder, rest.wrist - rest.elbow);
        const Vec3f n1 = cross(now.elbow - now.shoulder, now.wrist - now.elbow);
        Bone* b = &p.bone[a * kBonesPerArm];
        b[0] = between(frame(rest.shoulder, rest.elbow, n0), frame(now.shoulder, now.elbow, n1));
        b[1] = between(frame(rest.elbow, rest.wrist, n0), frame(now.elbow, now.wrist, n1));
        b[2].x = rot({1, 0, 0});
        b[2].y = rot({0, 1, 0});
        b[2].z = rot({0, 0, 1});
        p.arm[a] = now;
        p.lean = std::max(p.lean, lean);
    }
    return p;
}

Vec3f skinned(const ArmPose& pose, const Vertex& v) {
    const int a = std::min(kArmBones - 1, static_cast<int>(v.uv[0]));
    const float t = v.uv[0] - static_cast<float>(a);
    const Vec3f p{v.p[0], v.p[1], v.p[2]};
    const Vec3f pa = pose.bone[a].apply(p), pb = pose.bone[std::min(kArmBones - 1, a + 1)].apply(p);
    return pa + (pb - pa) * t;
}

Mesh buildPilotArms(const TrikeDims& d, int detail) {
    Builder b;
    b.lod = std::min(2, std::max(0, detail));
    float lean = 0.0f;
    const ArmJoints rest = solve(shoulderRest(), wristRest(d), 1.0f, &lean);
    buildSleeve(b, rest);
    buildHand(b, d, rest.elbow);
    // The left arm is the exact mirror image of the right one; bones 0..2 are the left arm's.
    Mesh& m = b.m;
    const size_t nv = m.v.size(), ni = m.idx.size(), np = m.parts.size();
    for (size_t i = 0; i < nv; ++i) {
        Vertex v = m.v[i];
        v.p[1] = -v.p[1];
        v.n[1] = static_cast<int16_t>(-v.n[1]);
        m.v.push_back(v);
        m.v[i].uv[0] += static_cast<float>(kBonesPerArm);
    }
    for (size_t i = 0; i < ni; i += 3) {
        const uint16_t o = static_cast<uint16_t>(nv);
        const uint16_t a = m.idx[i], bb = m.idx[i + 1], c = m.idx[i + 2];
        m.idx.push_back(static_cast<uint16_t>(a + o));
        m.idx.push_back(static_cast<uint16_t>(c + o));
        m.idx.push_back(static_cast<uint16_t>(bb + o));
    }
    for (size_t i = 0; i < np; ++i) {
        Part p = m.parts[i];
        p.firstIndex += static_cast<uint32_t>(ni);
        m.parts.push_back(p);
    }
    return b.m;
}

}  // namespace trike::render::aircraft
