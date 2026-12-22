#include "render/terrain/structures.h"

#include <algorithm>
#include <cmath>

#include "render/terrain/mesh_builder.h"
#include "render/terrain/noise.h"

namespace trike::render {
namespace {

using land::Colour;
using land::Frame3;
using land::Mat;
using land::MeshBuilder;
using land::scaled;

const char* const kVS = R"GLSL(
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec4 aNormal;
layout(location = 2) in vec4 aColour;  // rgb = sqrt(albedo), a = material / 255
layout(location = 3) in vec2 aUv;
uniform vec3 uOrigin;  // camera-relative position of the map origin
#ifdef SHADOW_PASS
uniform mat4 uLightVP;
#endif
out vec3 vPos;
out vec3 vN;
out vec3 vAlb;
out vec2 vUv;
flat out int vMat;
out float vVis;
void main() {
    vPos = aPos + uOrigin;
    vN = aNormal.xyz;
    vAlb = aColour.rgb * aColour.rgb;
    vUv = aUv;
    vMat = int(aColour.a * 255.0 + 0.5);
    vVis = sunVisibility(relToDomain(vPos));
#ifdef SHADOW_PASS
    gl_Position = uLightVP * vec4(vPos, 1.0);
#else
    gl_Position = finalizeClip(uViewProj * vec4(vPos, 1.0));
#endif
}
)GLSL";

const char* const kFS = R"GLSL(
#ifdef SHADOW_PASS
void main() {}
#else
in vec3 vPos;
in vec3 vN;
in vec3 vAlb;
in vec2 vUv;
flat in int vMat;
in float vVis;
layout(location = 0) out vec4 oColor;
float box(float x, float lo, float hi, float w) { return smoothstep(lo - w, lo + w, x) - smoothstep(hi - w, hi + w, x); }
void main() {
    vec3 n = normalize(vN);
    vec3 alb = vAlb;
    vec3 v = -normalize(vPos);
    vec3 emit = vec3(0.0), gloss = vec3(0.0);
    float ndl = dot(n, uSunDir.xyz);
    float sh = min(vVis, shadowFactor(vPos, n, max(ndl, 0.0))) * sceneShadow(vPos);
    float occl = 1.0;
    vec2 fw = fwidth(vUv);
    float grain = textureLod(uNoise, vUv * 0.11, 0.0).r;
    if (vMat == 1) {
        // Plaster with windows, frames and painted shutters; one window per cell and floor.
        vec2 c = floor(vUv), f = vUv - c;
        float hue = fract(vAlb.r * 37.0 + vAlb.g * 91.0);
        vec3 shutter = hue < 0.4 ? vec3(0.04, 0.11, 0.06) : (hue < 0.7 ? vec3(0.16, 0.075, 0.035) : vec3(0.05, 0.10, 0.16));
        float fade = clamp(max(fw.x, fw.y) * 2.2 - 0.3, 0.0, 1.0);
        float w = max(fw.x, 0.004), h = max(fw.y, 0.004);
        float on = step(0.0, vUv.y);
        float pane = box(f.x, 0.37, 0.63, w) * box(f.y, 0.3, 0.76, h) * on;
        float frame = box(f.x, 0.34, 0.66, w) * box(f.y, 0.26, 0.80, h) * on;
        float shut = (box(f.x, 0.23, 0.345, w) + box(f.x, 0.655, 0.77, w)) * box(f.y, 0.28, 0.78, h) * on;
        float mull = box(f.x, 0.49, 0.51, w) + box(f.y, 0.55, 0.57, h);
        alb *= 0.9 + 0.2 * grain;
        alb *= mix(0.72, 1.0, clamp(vUv.y * 3.0 + 0.3, 0.0, 1.0));  // damp base
        vec3 far = mix(alb, vec3(0.05), 0.16 * on);
        alb = mix(alb, vec3(0.62, 0.6, 0.55), frame);
        alb = mix(alb, shutter * (0.85 + 0.25 * step(0.5, fract(f.y * 14.0))), shut);
        vec3 r = reflect(-v, n);
        r.y = abs(r.y);
        float fres = 0.05 + 0.8 * pow(1.0 - max(dot(n, v), 0.0), 4.0);
        alb = mix(alb, vec3(0.012, 0.016, 0.022) + 0.3 * alb * mull, pane);
        gloss = skyRadiance(r) * uSunDir.w * fres * pane * (1.0 - mull) * (1.0 - fade);
        alb = mix(alb, far, fade);
    } else if (vMat == 2) {
        // Terracotta pan tiles in rows down the slope.
        float fade = clamp(max(fw.x * 3.3, fw.y * 2.6) - 0.35, 0.0, 1.0);
        vec2 t = vec2(vUv.x / 0.3, vUv.y / 0.38);
        float row = floor(t.y);
        t.x += 0.5 * mod(row, 2.0);
        float h = fract(sin(dot(floor(t), vec2(12.99, 78.23))) * 4375.85);
        float ridge = 0.72 + 0.4 * sin(fract(t.x) * PI);
        float lip = 0.65 + 0.45 * smoothstep(0.0, 0.3, fract(t.y));
        alb *= mix((0.75 + 0.5 * h) * ridge * lip, 0.98, fade);
        alb *= 0.75 + 0.5 * textureLod(uNoise, vUv * 0.047, 0.0).g;
    } else if (vMat == 3) {
        float fade = clamp(fw.x * 4.0 - 0.3, 0.0, 1.0);
        alb *= mix(0.82 + 0.3 * sin(vUv.x * 2.0 * PI / 0.45), 0.92, fade) * (0.85 + 0.3 * grain);
        vec3 h = normalize(v + uSunDir.xyz);
        gloss = sunIlluminance() * sh * pow(max(dot(n, h), 0.0), 40.0) * 0.06;
    } else if (vMat == 4) {
        emit = alb * (0.15 + 2.5 * (1.0 - clamp(uSunDir.y * 6.0, 0.0, 1.0)));
    } else if (vMat == 5) {
        vec3 r = reflect(-v, n);
        r.y = abs(r.y);
        float fres = 0.08 + 0.85 * pow(1.0 - max(dot(n, v), 0.0), 4.0);
        gloss = skyRadiance(r) * uSunDir.w * fres
              + sunIlluminance() * sh * pow(max(dot(n, normalize(v + uSunDir.xyz)), 0.0), 300.0) * 2.0;
    } else if (vMat == 6) {
        alb *= (0.75 + 0.4 * fract(sin(floor(vUv.x * 5.0) * 91.7) * 43.3)) * (1.0 - 0.3 * step(0.92, fract(vUv.x * 5.0)));
    } else if (vMat == 7) {
        alb *= 0.7 + 0.6 * textureLod(uNoise, vUv * 0.21, 0.0).b;
    }
    vec3 lit = alb / PI * (sunIlluminance() * max(ndl, 0.0) * sh + skyIrradiance(n) * occl) + gloss + emit;
    oColor = finalizeColor(applyAerialPerspective(lit, vPos), 1.0);
#ifdef FRAG_DEPTH
    gl_FragDepth = logDepthFragment(dot(vPos, uCamFwd.xyz));
#endif
}
#endif
)GLSL";

constexpr Colour kPlasters[7] = {{0.60f, 0.40f, 0.17f}, {0.68f, 0.58f, 0.38f}, {0.52f, 0.26f, 0.16f},
                                 {0.72f, 0.69f, 0.60f}, {0.66f, 0.47f, 0.18f}, {0.45f, 0.19f, 0.10f},
                                 {0.56f, 0.45f, 0.30f}};
constexpr Colour kRoofs[4] = {{0.38f, 0.11f, 0.042f}, {0.30f, 0.095f, 0.045f}, {0.44f, 0.17f, 0.065f},
                              {0.24f, 0.10f, 0.06f}};
constexpr Colour kWoodC{0.14f, 0.075f, 0.035f}, kStoneC{0.30f, 0.27f, 0.21f}, kChimney{0.42f, 0.22f, 0.13f},
    kMetalC{0.34f, 0.36f, 0.37f}, kDarkC{0.02f, 0.018f, 0.016f};

// Walls with window cells plus gable roof with overhang; `length` along the frame's long axis.
void gabled(MeshBuilder& m, const Frame3& f, int group, float L, float W, float eave, float ridge, const Colour& wall,
            Mat wallMat, const Colour& roof, float cellSize) {
    m.begin(group, false);
    const float floors = std::max(1.0f, std::round(eave / 2.9f)), v0 = -1.2f * floors / eave;
    for (int s = -1; s <= 1; s += 2) {
        const float z = 0.5f * W * float(s), x = 0.5f * L * float(s);
        m.quad(f.at(-L / 2, -1.2f, z), f.at(L / 2, -1.2f, z), f.at(L / 2, eave, z), f.at(-L / 2, eave, z),
               f.dir(0, 0, float(s)), wall, wallMat, 0, v0, std::max(1.0f, std::round(L / cellSize)), floors);
        m.quad(f.at(x, -1.2f, -W / 2), f.at(x, -1.2f, W / 2), f.at(x, eave, W / 2), f.at(x, eave, -W / 2),
               f.dir(float(s), 0, 0), wall, wallMat, 0, v0, std::max(1.0f, std::round(W / cellSize)), floors);
        const Vec3f g[3] = {f.at(x, eave, -W / 2), f.at(x, eave, W / 2), f.at(x, ridge, 0)};
        m.tri(g, f.dir(float(s), 0, 0), wall, wallMat == Mat::Wall ? Mat::Plain : wallMat);
        const float o = 0.45f, rise = ridge - eave, drop = o * rise / (0.5f * W);
        const float slant = std::sqrt((0.5f * W + o) * (0.5f * W + o) + (rise + drop) * (rise + drop));
        m.quad(f.at(-L / 2 - 0.3f, eave - drop, z + o * float(s)), f.at(L / 2 + 0.3f, eave - drop, z + o * float(s)),
               f.at(L / 2 + 0.3f, ridge + 0.06f, 0), f.at(-L / 2 - 0.3f, ridge + 0.06f, 0), f.dir(0, 1, float(s) * 0.5f),
               roof, Mat::Tiles, 0, slant, L + 0.6f, 0);
    }
}

void door(MeshBuilder& m, const Frame3& f, int group, float along, float side, float sign, float w, float h,
          const Colour& c) {
    m.begin(group, true);
    const float z = side + 0.05f * sign;
    m.quad(f.at(along - w / 2, -0.1f, z), f.at(along + w / 2, -0.1f, z), f.at(along + w / 2, h, z),
           f.at(along - w / 2, h, z), f.dir(0, 0, sign), c, Mat::Planks, 0, 0, w, h);
}

void building(MeshBuilder& m, const Building& b, int group, uint32_t id) {
    const Frame3 f = land::frameAt(double(b.n), double(b.e), double(b.baseH), double(b.heading));
    const uint32_t h = land::hashU(id, 5u, 77u);
    const float L = b.length, W = b.width, H = b.height;
    const float roofH = std::min(0.35f * H, 0.3f * W), eave = H - roofH;
    const Colour roof = land::scaled(kRoofs[(h >> 3) % 4], 0.85f + 0.3f * land::hashF(id, 1u, 3u));
    const float sign = (h & 1u) ? 1.0f : -1.0f;
    switch (b.type) {
        case BuildingType::House: {
            const Colour wall = kPlasters[(h >> 8) % 7];
            gabled(m, f, group, L, W, eave, H, wall, Mat::Wall, roof, 3.0f);
            door(m, f, group, L * 0.18f * ((h & 2u) ? 1.0f : -1.0f), sign * W / 2, sign, 1.2f, 2.2f, kWoodC);
            m.begin(group, true);
            m.box(f, L * 0.28f, H - roofH * 0.35f, -W * 0.18f, 0.55f, roofH * 0.9f, 0.55f, kChimney, Mat::Stone);
            m.box(f, L * 0.28f, H + roofH * 0.14f, -W * 0.18f, 0.75f, 0.12f, 0.75f, roof, Mat::Plain);
            if (h & 4u)  // lean-to extension
                m.box(f, -L * 0.2f, 1.1f, -sign * (W / 2 + 1.1f), L * 0.4f, 2.6f, 2.2f, land::scaled(wall, 0.9f));
            break;
        }
        case BuildingType::Barn: {
            const Colour wall = (h & 8u) ? Colour{0.33f, 0.13f, 0.07f} : kStoneC;
            gabled(m, f, group, L, W, eave, H, wall, (h & 8u) ? Mat::Planks : Mat::Stone, land::scaled(roof, 0.75f), 3.0f);
            door(m, f, group, 0.0f, sign * W / 2, sign, std::min(3.2f, L * 0.4f), std::min(3.0f, eave), kWoodC);
            break;
        }
        case BuildingType::Church: {
            const Colour wall = {0.62f, 0.54f, 0.38f};
            const float tw = std::max(W * 0.45f, 3.2f), th = H * 1.75f;
            gabled(m, f, group, L, W, eave, H, wall, Mat::Wall, roof, 4.0f);
            door(m, f, group, -L * 0.25f, W / 2, 1.0f, 1.8f, 3.2f, kWoodC);
            const Frame3 t{f.at(L / 2 + tw * 0.3f, 0, 0), f.a, f.b};
            m.begin(group, false);
            m.box(t, 0, th / 2 - 0.6f, 0, tw, th + 1.2f, tw, wall, Mat::Plain);
            const Vec3f top = t.at(0, th + tw * 1.4f, 0);
            for (int i = 0; i < 4; ++i) {
                const float a = (i < 2) ? (i ? 1.0f : -1.0f) : 0.0f, s = (i >= 2) ? (i == 3 ? 1.0f : -1.0f) : 0.0f;
                const float r = tw * 0.6f;
                const Vec3f p[3] = {t.at(a * r - s * r, th, s * r + a * r), t.at(a * r + s * r, th, s * r - a * r), top};
                m.tri(p, t.dir(a, 0.4f, s), roof, Mat::Plain);
                m.begin(group, true);  // belfry openings
                const float o = tw / 2 + 0.03f;
                m.box(t, a * o, th - 1.3f, s * o, a != 0.0f ? 0.04f : 0.9f, 1.6f, s != 0.0f ? 0.04f : 0.9f, kDarkC);
                m.begin(group, false);
            }
            m.begin(group, true);
            m.box(t, 0, th + tw * 1.4f + 0.6f, 0, 0.1f, 1.3f, 0.1f, kDarkC);
            m.box(t, 0, th + tw * 1.4f + 0.85f, 0, 0.1f, 0.1f, 0.6f, kDarkC);
            break;
        }
        case BuildingType::Hangar: {
            m.begin(group, false);
            constexpr int kSeg = 8;
            const float wallH = H * 0.6f, rise = H - wallH;
            const Colour roofC = (h & 2u) ? kMetalC : Colour{0.22f, 0.30f, 0.33f};
            for (int s = -1; s <= 1; s += 2)
                m.quad(f.at(-L / 2, -1.0f, W / 2 * float(s)), f.at(L / 2, -1.0f, W / 2 * float(s)),
                       f.at(L / 2, wallH, W / 2 * float(s)), f.at(-L / 2, wallH, W / 2 * float(s)), f.dir(0, 0, float(s)),
                       kMetalC, Mat::Metal, 0, 0, L, wallH);
            const auto arc = [&](int i, float along) {
                const float a = 3.14159265f * float(i) / float(kSeg);
                return f.at(along, wallH + rise * std::sin(a), -W / 2 * std::cos(a));
            };
            for (int i = 0; i < kSeg; ++i) {
                const float a = 3.14159265f * (float(i) + 0.5f) / float(kSeg);
                m.quad(arc(i, -L / 2 - 0.3f), arc(i, L / 2 + 0.3f), arc(i + 1, L / 2 + 0.3f), arc(i + 1, -L / 2 - 0.3f),
                       f.dir(0, std::sin(a), -std::cos(a)), roofC, Mat::Metal, 0, float(i), L, float(i + 1));
                for (int s = -1; s <= 1; s += 2) {
                    const Vec3f p[3] = {f.at(L / 2 * float(s), wallH, 0), arc(i, L / 2 * float(s)), arc(i + 1, L / 2 * float(s))};
                    m.tri(p, f.dir(float(s), 0, 0), land::scaled(kMetalC, 0.9f), Mat::Metal);
                }
            }
            for (int s = -1; s <= 1; s += 2) {
                const float x = L / 2 * float(s);
                m.quad(f.at(x, -1.0f, -W / 2), f.at(x, -1.0f, W / 2), f.at(x, wallH, W / 2), f.at(x, wallH, -W / 2),
                       f.dir(float(s), 0, 0), land::scaled(kMetalC, 0.9f), Mat::Metal, 0, 0, W, wallH);
            }
            // Open doorway on one end with the door leaves slid aside.
            const float x = L / 2 + 0.06f, dw = W * 0.72f;
            m.quad(f.at(x, -0.05f, -dw / 2), f.at(x, -0.05f, dw / 2), f.at(x, wallH, dw / 2), f.at(x, wallH, -dw / 2),
                   f.dir(1, 0, 0), kDarkC, Mat::Plain);
            for (int s = -1; s <= 1; s += 2)
                m.box(f, x + 0.12f, wallH / 2, (dw / 2 + W * 0.06f) * float(s), 0.1f, wallH, W * 0.14f,
                      land::scaled(roofC, 0.8f), Mat::Metal);
            break;
        }
    }
}

void bridge(MeshBuilder& m, const Bridge& b, int group, const TerrainData& d) {
    const Frame3 f = land::frameAt(double(b.n), double(b.e), double(b.deckH), double(b.heading));
    const float L = b.length + 4.0f, W = b.width;
    m.begin(group, false);
    m.box(f, 0, -0.36f, 0, L, 0.6f, W + 0.6f, kStoneC, Mat::Stone, true);
    for (int s = -1; s <= 1; s += 2) m.box(f, 0, 0.4f, (W / 2 + 0.15f) * float(s), L, 0.95f, 0.3f, kStoneC, Mat::Stone);
    const int spans = std::max(1, int(L / 12.0f));
    for (int i = 0; i <= spans; ++i) {
        const float x = -L / 2 + 1.0f + (L - 2.0f) * float(i) / float(spans);
        const Vec3f p = f.at(x, 0, 0);
        const TerrainDomain& dom = d.domain();
        const float ground = d.height(float(dom.uOf(double(p.x))), float(dom.vOf(double(-p.z))));
        const float depth = std::max(b.deckH - ground + 2.0f, 1.0f);
        m.box(f, x, -0.6f - depth / 2, 0, 1.3f, depth, W * 0.8f, land::scaled(kStoneC, 0.85f), Mat::Stone);
    }
}

}  // namespace

bool StructuresFeature::build(const World& w, const TerrainData& data, const land::Shared* shared,
                              std::string* log) {
    shared_ = shared;
    const std::string defsShadow = "#define SHADOW_PASS 1\n";
    if (!shared->build(program_, "building", kVS, kFS, "", log)) return false;
    if (!shared->build(shadow_, "building_shadow", kVS, kFS, defsShadow.c_str(), log)) return false;

    // Groups: one per village, then the airfield.
    const int villages = int(w.villages().size());
    const auto groupOf = [&](double n, double e) {
        int best = villages;
        double bd = 900.0 * 900.0;
        for (int i = 0; i < villages; ++i) {
            const Village& v = w.villages()[size_t(i)];
            const double d = (v.n - n) * (v.n - n) + (v.e - e) * (v.e - e);
            if (d < bd) {
                bd = d;
                best = i;
            }
        }
        return best;
    };
    std::vector<land::ObjVertex> verts;
    std::vector<uint32_t> idx;
    buildings_.clear();
    props_.clear();
    {
        MeshBuilder m(villages + 2);
        for (size_t i = 0; i < w.buildings().size(); ++i) {
            const Building& b = w.buildings()[i];
            building(m, b, b.village == kNoVillage ? villages : int(b.village), uint32_t(i));
        }
        for (const Bridge& b : w.bridges()) bridge(m, b, villages + 1, data);
        m.finish(verts, idx, buildings_);
    }
    {
        MeshBuilder m(villages + 1);
        for (const Prop& p : w.props()) {
            m.begin(groupOf(double(p.n), double(p.e)), false);
            land::buildProp(p, m);
        }
        m.finish(verts, idx, props_);
    }
    if (idx.empty()) return true;
    vbo_.create(GL_ARRAY_BUFFER, verts.size() * sizeof(land::ObjVertex), verts.data());
    ibo_.create(GL_ELEMENT_ARRAY_BUFFER, idx.size() * 4, idx.data());
    const GLsizei s = sizeof(land::ObjVertex);
    vao_.create();
    vao_.attrib(0, vbo_, 3, GL_FLOAT, false, s, 0);
    vao_.attrib(1, vbo_, 4, GL_BYTE, true, s, 12);
    vao_.attrib(2, vbo_, 4, GL_UNSIGNED_BYTE, true, s, 16);
    vao_.attrib(3, vbo_, 2, GL_FLOAT, false, s, 20);
    vao_.indices(ibo_);
    glBindVertexArray(0);
    return gl::check("structures build");
}

void StructuresFeature::drawRange(Renderer& r, int first, int count) {
    glDrawElements(GL_TRIANGLES, count, GL_UNSIGNED_INT, reinterpret_cast<const void*>(size_t(first) * 4));
    r.countDraw(count / 3);
    ++draws_;
}

void StructuresFeature::draw(const FrameContext& ctx) {
    if (!vao_.id()) return;
    gl::StateCache& s = ctx.state;
    s.depth(true, true, ctx.renderer.sceneDepthFunc());
    s.blend(gl::Blend::Off);
    s.cull(gl::Cull::Back);
    shared_->use(s, program_);
    const Vec3f o = ctx.camera.relative({0, 0, 0});
    glUniform3f(program_.loc("uOrigin"), o.x, o.y, o.z);
    s.bindVertexArray(vao_.id());
    const auto draw = [&](int first, int count) { drawRange(ctx.renderer, first, count); };
    land::drawRanges(buildings_, ctx.camera, 12000.0f, 900.0f, draw);
    land::drawRanges(props_, ctx.camera, 1500.0f, 1500.0f, draw);
}

void StructuresFeature::drawShadow(const ShadowContext& ctx) {
    if (!vao_.id()) return;
    const Camera& cam = ctx.renderer.camera();
    gl::StateCache& s = ctx.state;
    s.cull(gl::Cull::Off);
    shared_->use(s, shadow_);
    s.bindTexture(land::kUnitShadow, GL_TEXTURE_2D, 0);
    const Vec3f o = cam.relative({0, 0, 0});
    glUniform3f(shadow_.loc("uOrigin"), o.x, o.y, o.z);
    glUniformMatrix4fv(shadow_.loc("uLightVP"), 1, GL_FALSE, ctx.lightViewProj.m);
    s.bindVertexArray(vao_.id());
    const Vec3 abs = land::absoluteRender(cam);
    const Vec3 centre{abs.x + double(ctx.centre.x), abs.y + double(ctx.centre.y), abs.z + double(ctx.centre.z)};
    for (const std::vector<land::Range>* list : {&buildings_, &props_})
        for (const land::Range& r : *list)
            if (!r.empty() && r.count && land::distanceTo(r, centre) < ctx.radius) drawRange(ctx.renderer, r.first, r.count);
}

}  // namespace trike::render
