#include "render/terrain/terrain_feature.h"
#include "render/terrain/parallel_for.h"

#include <algorithm>
#include <chrono>
#include <cmath>

#include "render/terrain/noise.h"
#include "render/terrain/textures.h"

namespace trike::render {
namespace {

using land::hashF;

// Lighting that only varies over tens of metres (sun and sky colour, aerial perspective, baked sun visibility) is
// evaluated per vertex: the grid is as fine as those signals, and the fragment shader keeps its texture budget.
const char* const kVS = R"GLSL(
layout(location = 0) in vec2 aGrid;   // grid vertex index (integers)
layout(location = 1) in vec4 aNode;   // u0, v0, step [texels], LOD level
uniform vec4 uMorph[12];              // x = morph start [m], y = 1 / (end - start)
out vec3 vPos;
out vec2 vUv;
out mediump vec4 vAp;                 // aerial in-scatter (exposed), a = transmittance
out mediump vec3 vSun;
out mediump vec3 vSkyUp;
out mediump vec3 vSkySide;
out mediump float vVis;
void main() {
    vec2 p = aNode.xy + aGrid * aNode.z;
    float hf = heightAt(p);
    vec3 rf = domainToRel(p, hf);
    vec4 mp = uMorph[int(aNode.w + 0.5)];
    float m = clamp((length(rf) - mp.x) * mp.y, 0.0, 1.0);
    vec2 q = p - mod(aGrid, 2.0) * aNode.z;
    float hc = heightAt(q);
    vec2 pm = p * (1.0 - m) + q * m;
    float h = hf * (1.0 - m) + hc * m;
    vec3 r = domainToRel(pm, h);
    vPos = r;
    vUv = pm;
    vec4 ap = aerialPerspective(r);
    vAp = vec4(ap.rgb * uSunDir.w, ap.a);
    vSun = sunIlluminance();
    vSkyUp = skyIrradiance(vec3(0.0, 1.0, 0.0));
    // Steep faces that matter are the ones turned away from the sun.
    vec2 away = -uSunDir.xz / max(length(uSunDir.xz), 1e-4);
    vSkySide = skyIrradiance(vec3(away.x, 0.0, away.y));
    vVis = sunVisibility(pm);
    gl_Position = finalizeClip(uViewProj * vec4(r, 1.0));
}
)GLSL";

// Texture budget on Low/Medium, at most 9 per pixel: 2 noise, macro albedo, normal, landcover class, detail (near),
// canopy noise or cliff detail, shadow map, cloud shadow (hook). DETAIL2 (High) adds one more detail tap.
const char* const kFS = R"GLSL(
uniform highp usampler2D uLandcover;  // bits 0-3 class, 4-6 furrow direction, 7 next to a road
uniform mediump sampler2D uNormalTex;
uniform mediump sampler2D uOuterNormalTex;
uniform mediump sampler2D uMacroTex;
uniform mediump sampler2D uOuterAlbedoTex;
uniform mediump sampler2DArray uDetail;
uniform vec4 uDetailParams;  // x = 1 / tile [1/m], y = fade start [m], z = 1 / fade length
const int kLayer[10] = int[10](2, 4, 0, 1, 2, 7, 5, 3, 7, 6);
in vec3 vPos;
in vec2 vUv;
in mediump vec4 vAp;
in mediump vec3 vSun;
in mediump vec3 vSkyUp;
in mediump vec3 vSkySide;
in mediump float vVis;
layout(location = 0) out mediump vec4 oColor;
mediump vec3 decodeNormal(mediump vec2 ne) { return vec3(ne.y, sqrt(max(1.0 - dot(ne, ne), 0.0)), -ne.x); }
void main() {
    bool inside = insidePlay(vUv);
    vec2 m = vUv * uHScale.z;  // world metres
    // Two noise taps serve the border warp (same as coverWarp()), the mottling and the scrub.
    mediump vec4 n1 = textureLod(uNoise, m / 610.0, 0.0);
    mediump vec4 n2 = texture(uNoise, m / 173.0);
    vec2 cu = vUv + (n1.rg - 0.5) * 0.9 + (n2.ba - 0.5) * 0.3;
    float dist = length(vPos);
    float dw = inside ? 1.0 - clamp((dist - uDetailParams.y) * uDetailParams.z, 0.0, 1.0) : 0.0;
    vec2 q = cu - uDomain.x;
    vec2 tuv = playUv(vUv);
    vec2 ouv = (vUv / uDomain.z + 0.5) / (uDomain.w + 1.0);
    // Gradients of the unwarped coordinates: valid inside the branches below.
    float inv = 1.0 / (uDomain.y + 1.0);
    vec2 ux = dFdx(vUv), uy = dFdy(vUv);
    // While a texel covers several pixels the filtered lookup is steepened: field borders stay crisp yet anti-aliased.
    float crisp = 1.0 - clamp((max(length(ux), length(uy)) - 0.12) * 4.0, 0.0, 1.0);
    vec2 sharp = floor(q) + smoothstep(vec2(0.36), vec2(0.64), fract(q));
    vec2 cuv = (mix(q, sharp, crisp) + 0.5) / (uDomain.y + 1.0);
    vec2 wuv = m * uDetailParams.x;
    vec2 wdx = ux * (uHScale.z * uDetailParams.x), wdy = uy * (uHScale.z * uDetailParams.x);
    mediump vec3 n, albedo;
    mediump float canopy;
    float vis = 1.0;
    mediump vec4 mac;
    if (inside) {
        n = decodeNormal(textureGrad(uNormalTex, tuv, ux * inv, uy * inv).rg);
        mac = textureGrad(uMacroTex, cuv, ux * inv, uy * inv);
        vis = vVis;
    } else {
        float oi = 1.0 / (uDomain.z * (uDomain.w + 1.0));
        n = decodeNormal(textureGrad(uOuterNormalTex, ouv, ux * oi, uy * oi).rg);
        mac = textureGrad(uOuterAlbedoTex, ouv, ux * oi, uy * oi);
    }
    albedo = mac.rgb;
    canopy = smoothstep(0.75, 0.95, mac.a);
    n = normalize(n);
    // Field-scale mottling that stays visible from altitude.
    mediump float mott = 0.81 + 0.26 * n1.b + 0.12 * n2.g;
    albedo *= mott;
    if (dw > 0.0) {
        ivec2 cell = clamp(ivec2(floor(q + 0.5 + (n2.rg - 0.5) * 0.3)), ivec2(0), ivec2(int(uDomain.y)));
        uint cover = texelFetch(uLandcover, cell, 0).r;
        int layer = kLayer[min(int(cover & 15u), 9)];
        vec2 duv = wuv, ddx = wdx, ddy = wdy;
        if (layer == 1) {  // crop furrows run in the parcel's own direction
            float a = float((cover >> 4) & 7u) * (PI / 8.0);
            mat2 rot = mat2(cos(a), sin(a), -sin(a), cos(a));
            duv = rot * wuv;
            ddx = rot * wdx;
            ddy = rot * wdy;
        }
        mediump vec3 det = textureGrad(uDetail, vec3(duv, float(layer)), ddx, ddy).rgb;
        mediump vec3 near = albedo * 2.0 * det;
#ifdef DETAIL2
        // Second, larger scale of the same detail hides the tiling.
        near *= mix(1.0, 2.0 * textureGrad(uDetail, vec3(wuv * 0.127 + 0.31, float(layer)), wdx * 0.127, wdy * 0.127).g, 0.45);
#endif
        albedo = mix(albedo, near, dw);
    }
    float hm = vPos.y + uCamH;
    if (canopy > 0.0) {
        // Forest canopy seen from a distance: lumpy crowns that catch the light.
        float cw = canopy * clamp(dist / 250.0, 0.0, 1.0);
        mediump vec4 cn = textureGrad(uNoise, m / 71.0, ux * (uHScale.z / 71.0), uy * (uHScale.z / 71.0));
        float crown = cn.r * 0.6 + cn.g * 0.4;
        albedo *= mix(1.0, 0.25 + 1.5 * crown, cw);
        n = normalize(n + vec3(cn.b - 0.5, 0.0, cn.a - 0.5) * (1.4 * cw));
    } else {
        // Steep faces: rock projected from the side they face.
        mediump float rk = smoothstep(0.83, 0.66, n.y);
        if (rk > 0.0) {
            bool eastFace = abs(n.x) > abs(n.z);
            vec2 ruv = vec2(eastFace ? m.y : m.x, hm) * (uDetailParams.x * 0.25);
            float rs = uHScale.z * uDetailParams.x * 0.25;
            mediump float r1 = textureGrad(uDetail, vec3(ruv, 3.0), ux * rs, uy * rs).g;
            mediump float strata = 0.5 + 0.22 * sin(hm * 0.11 + n1.a * 9.0) + (n2.r - 0.5) * 0.5;
            albedo = mix(albedo, vec3(0.155, 0.142, 0.118) * (0.55 + 0.9 * strata) * 2.0 * r1, rk);
        }
    }
    // Scrub and stunted woods cling to the mountain sides.
    float high = smoothstep(350.0, 650.0, hm) * (1.0 - smoothstep(1250.0, 1550.0, hm));
    if (high > 0.0) {
        float scrub = smoothstep(0.47, 0.57, n2.a * 0.6 + n1.g * 0.4 + (n.y - 0.75) * 0.5) * high * (1.0 - canopy);
        albedo = mix(albedo, vec3(0.045, 0.065, 0.028) * (0.5 + n2.r), scrub * 0.85);
    }
    albedo *= mix(0.55, 1.0, clamp(hm * 0.8, 0.0, 1.0));  // wet shore
    mediump float ndl = max(dot(n, uSunDir.xyz), 0.0);
    float sh = min(vis, shadowFactor(vPos, n, ndl)) * sceneShadow(vPos);
    mediump vec3 lit = albedo * (1.0 / PI) * (vSun * (ndl * sh) + mix(vSkySide, vSkyUp, clamp(n.y, 0.0, 1.0)));
    oColor = finalizeColor(lit * vAp.a + vAp.rgb, 1.0);
#ifdef FRAG_DEPTH
    gl_FragDepth = logDepthFragment(dot(vPos, uCamFwd.xyz));
#endif
}
)GLSL";

struct Rgb {
    float r, g, b;
};
Rgb operator*(const Rgb& c, float s) { return {c.r * s, c.g * s, c.b * s}; }
Rgb mixRgb(const Rgb& a, const Rgb& b, float t) {
    return {a.r + (b.r - a.r) * t, a.g + (b.g - a.g) * t, a.b + (b.b - a.b) * t};
}

uint8_t srgb(float v) {
    v = std::min(std::max(v, 0.0f), 1.0f);
    const float s = v <= 0.0031308f ? 12.92f * v : 1.055f * std::pow(v, 1.0f / 2.4f) - 0.055f;
    return uint8_t(s * 255.0f + 0.5f);
}

// Linear albedo palette of a Mediterranean countryside.
constexpr Rgb kGrass{0.098f, 0.125f, 0.038f}, kGrassDry{0.21f, 0.18f, 0.070f}, kForestC{0.028f, 0.052f, 0.018f},
    kRockC{0.165f, 0.150f, 0.120f}, kSandC{0.44f, 0.36f, 0.23f}, kUrbanC{0.22f, 0.19f, 0.15f}, kSnowC{0.75f, 0.77f, 0.80f},
    kBed{0.11f, 0.095f, 0.060f}, kAsphaltC{0.06f, 0.06f, 0.063f};
constexpr Rgb kCrops[6] = {{0.085f, 0.155f, 0.028f}, {0.36f, 0.255f, 0.075f}, {0.29f, 0.19f, 0.060f},
                           {0.14f, 0.17f, 0.045f},   {0.42f, 0.33f, 0.13f},   {0.075f, 0.11f, 0.035f}};
constexpr Rgb kSoils[4] = {{0.175f, 0.098f, 0.052f}, {0.23f, 0.15f, 0.085f}, {0.12f, 0.072f, 0.042f}, {0.27f, 0.17f, 0.10f}};

Rgb fieldColour(Surface s, uint8_t tint) {
    const uint32_t k = land::hashU(tint, 3u, 11u);
    const float v = 0.86f + 0.28f * float((k >> 8) & 255u) / 255.0f;
    if (s == Surface::Crop) return kCrops[k % 6] * v;
    if (s == Surface::Dirt) return kSoils[k % 4] * v;
    return mixRgb(kGrass, kGrassDry, float(k & 255u) / 255.0f * 0.75f) * v;
}

}  // namespace

bool TerrainFeature::buildGrid(int dim) {
    for (int k = 0; k < 2; ++k) {
        const int g = k == 0 ? dim : dim / 2;
        std::vector<float> v;
        std::vector<uint16_t> idx;
        for (int j = 0; j <= g; ++j)
            for (int i = 0; i <= g; ++i) {
                v.push_back(float(i));
                v.push_back(float(j));
            }
        for (int j = 0; j < g; ++j)
            for (int i = 0; i < g; ++i) {
                const uint16_t a = uint16_t(j * (g + 1) + i), b = uint16_t(a + 1), c = uint16_t(a + g + 1),
                               d = uint16_t(c + 1);
                // v grows north (-z): a b c is counter-clockwise seen from above.
                const uint16_t t[6] = {a, b, d, a, d, c};
                idx.insert(idx.end(), t, t + 6);
            }
        grid_[k].create(GL_ARRAY_BUFFER, v.size() * sizeof(float), v.data());
        index_[k].create(GL_ELEMENT_ARRAY_BUFFER, idx.size() * sizeof(uint16_t), idx.data());
        indexCount_[k] = int(idx.size());
        vao_[k].create();
        vao_[k].attrib(0, grid_[k], 2, GL_FLOAT, false, 8, 0);
        vao_[k].indices(index_[k]);
    }
    instanceVbo_.create(GL_ARRAY_BUFFER, CdlodSelection::kMax * 16, nullptr, GL_STREAM_DRAW);
    for (auto& vao : vao_) vao.attrib(1, instanceVbo_, 4, GL_FLOAT, false, 16, 0, 1);
    glBindVertexArray(0);
    instances_.assign(size_t(CdlodSelection::kMax) * 4, 0.0f);
    return true;
}

bool TerrainFeature::buildTextures(const World& w, const SceneQuality& q, std::string* log) {
    const RenderExport& x = data_.exportData();
    const TerrainDomain& dom = data_.domain();
    const int n = x.size, on = dom.outerSize;
    const uint32_t seed = uint32_t(data_.seed()) * 131u + 17u;
    const auto fail = [log](const char* what) {
        if (log) *log += std::string("terrain: texture allocation failed: ") + what + "\n";
        return false;
    };

    if (!height_.create2D(GL_R16UI, n, n)) return fail("height");
    height_.upload2D(0, 0, 0, n, n, GL_RED_INTEGER, GL_UNSIGNED_SHORT, x.height16.data());
    if (!outerHeight_.create2D(GL_R32F, on, on)) return fail("outer height");
    outerHeight_.upload2D(0, 0, 0, on, on, GL_RED, GL_FLOAT, x.outerHeights.data());
    if (!landcover_.create2D(GL_R8UI, n, n)) return fail("landcover");
    {
        // Bits 4-6: furrow direction of the parcel; bit 7: next to a road, where no 3D grass grows.
        std::vector<uint8_t> cover = *x.landcover;
        const std::vector<uint8_t>& parcel = *x.tint;
        for (size_t i = 0; i < cover.size(); ++i)
            cover[i] = uint8_t((cover[i] & 15u) | ((land::hashU(parcel[i], 7u, 13u) & 7u) << 4));
        for (const Road& road : w.roads())
            for (size_t i = 0; i + 1 < road.v.size(); ++i)
                for (int k = 0; k <= 2; ++k) {
                    const double t = 0.5 * k;
                    const double pn = double(road.v[i].n) + double(road.v[i + 1].n - road.v[i].n) * t;
                    const double pe = double(road.v[i].e) + double(road.v[i + 1].e - road.v[i].e) * t;
                    const int r = int(std::lround((pn - x.n0) / x.dx)), c = int(std::lround((pe - x.e0) / x.dx));
                    if (r >= 0 && c >= 0 && r < n && c < n) cover[size_t(r) * size_t(n) + size_t(c)] |= 128u;
                }
        landcover_.upload2D(0, 0, 0, n, n, GL_RED_INTEGER, GL_UNSIGNED_BYTE, cover.data());
    }

    if (!normal_.create2D(GL_RG8_SNORM, n, n, 0)) return fail("normal");
    normal_.upload2D(0, 0, 0, n, n, GL_RG, GL_BYTE, x.normalNE.data());
    normal_.generateMips();

    std::vector<int8_t> on8(size_t(on) * size_t(on) * 2);
    {
        const float step = 2.0f * dom.outerStride() * float(dom.dx);
        const auto h = [&](int c, int r) {
            return x.outerHeights[size_t(std::clamp(r, 0, on - 1)) * size_t(on) + size_t(std::clamp(c, 0, on - 1))];
        };
        for (int r = 0; r < on; ++r)
            for (int c = 0; c < on; ++c) {
                const float dn = (h(c, r + 1) - h(c, r - 1)) / step, de = (h(c + 1, r) - h(c - 1, r)) / step;
                const float k = 127.0f / std::sqrt(dn * dn + de * de + 1.0f);
                on8[size_t(r * on + c) * 2] = int8_t(std::lround(-dn * k));
                on8[size_t(r * on + c) * 2 + 1] = int8_t(std::lround(-de * k));
            }
    }
    if (!outerNormal_.create2D(GL_RG8_SNORM, on, on, 0)) return fail("outer normal");
    outerNormal_.upload2D(0, 0, 0, on, on, GL_RG, GL_BYTE, on8.data());
    outerNormal_.generateMips();

    // Macro albedo: one texel per play sample. Alpha = parcel tint (furrow direction) or 255 for forest canopy.
    std::vector<uint8_t> px(size_t(n) * size_t(n) * 4);
    const std::vector<uint8_t>&lc = *x.landcover, &tint = *x.tint;
    land::parallelFor(n, [&](int r) {
        for (int c = 0; c < n; ++c) {
            const size_t i = size_t(r) * size_t(n) + size_t(c);
            const Surface s = Surface(lc[i]);
            const float u = float(c) / 1024.0f, v = float(r) / 1024.0f;
            const float patch = land::tileFbm(u, v, 48, 3, seed);
            const float speck = hashF(uint32_t(c), uint32_t(r), seed);
            const float h = x.hMin + float(x.height16[i]) * x.hScale;
            Rgb col = kGrass;
            uint8_t a = 128;
            switch (s) {
                case Surface::Water: col = h < 0.0f ? mixRgb(kSandC * 0.5f, kBed, std::min(-h / 4.0f, 1.0f)) : kBed; break;
                case Surface::Sand: col = kSandC * (0.9f + 0.2f * speck); break;
                case Surface::Grass:
                    if (tint[i] != 128) col = fieldColour(s, tint[i]);
                    else col = mixRgb(kGrass, kGrassDry, std::min(std::max(patch * 2.4f - 0.8f, 0.0f), 1.0f));
                    // High pasture is paler and browner.
                    col = mixRgb(col, {0.16f, 0.145f, 0.075f}, std::min(std::max((h - 900.0f) / 500.0f, 0.0f), 1.0f));
                    a = tint[i];
                    break;
                case Surface::Crop: col = fieldColour(s, tint[i]); a = tint[i]; break;
                case Surface::Dirt:
                    // Untinted dirt cells are road corridors: the roads themselves are ribbons, so paint verges.
                    if (tint[i] == 128) col = mixRgb(kGrass, kGrassDry, 0.5f);
                    else col = fieldColour(s, tint[i]);
                    a = tint[i];
                    break;
                case Surface::Asphalt: col = kAsphaltC; break;
                case Surface::Forest:
                    col = mixRgb(kForestC, {0.060f, 0.078f, 0.022f}, std::min(std::max(patch * 2.5f - 0.75f, 0.0f), 1.0f)) *
                          (0.85f + 0.3f * speck);
                    a = 255;
                    break;
                case Surface::Rock: col = kRockC * (0.7f + 0.6f * patch); break;
                case Surface::Urban: col = mixRgb(kUrbanC, kGrass, speck * 0.6f); break;
                case Surface::Snow: col = kSnowC; break;
            }
            px[4 * i] = srgb(col.r);
            px[4 * i + 1] = srgb(col.g);
            px[4 * i + 2] = srgb(col.b);
            px[4 * i + 3] = a;
        }
    });
    if (!macro_.create2D(GL_SRGB8_ALPHA8, n, n, 0)) return fail("macro albedo");
    macro_.upload2D(0, 0, 0, n, n, GL_RGBA, GL_UNSIGNED_BYTE, px.data());
    macro_.generateMips();
    macro_.setFilter(GL_LINEAR_MIPMAP_LINEAR, GL_LINEAR);
    if (q.anisotropy > 1.0f) macro_.setAnisotropy(q.anisotropy);

    // Distant ring (80 m texels): the same palette driven by height, slope and noise-made woods and fields.
    constexpr int kOuterPx = 1025;
    std::vector<uint8_t> op(size_t(kOuterPx) * kOuterPx * 4);
    const float perPx = float(dom.domainCells) / float(kOuterPx - 1);
    land::parallelFor(kOuterPx, [&](int r) {
        for (int c = 0; c < kOuterPx; ++c) {
            const float u = float(c) * perPx, v = float(r) * perPx;
            const float h = data_.height(u, v);
            const float e = data_.height(u + 4.0f, v), nn = data_.height(u, v + 4.0f);
            const float slope = std::sqrt((e - h) * (e - h) + (nn - h) * (nn - h)) / (4.0f * float(dom.dx));
            const float fu = float(c) / 1024.0f, fv = float(r) / 1024.0f;
            const float wood = land::tileFbm(fu, fv, 40, 4, seed + 5u);
            const float patch = land::tileFbm(fu, fv, 160, 2, seed + 9u);
            Rgb col;
            uint8_t a = 128;
            if (h < 0.0f) {
                col = kBed;
            } else if (h < 2.5f) {
                col = kSandC;
            } else if (h > 1600.0f + 200.0f * (patch - 0.5f) && slope < 0.8f) {
                col = kSnowC;
            } else if (slope > 0.62f || h > 1420.0f) {
                col = kRockC * (0.7f + 0.6f * patch);
            } else if (wood + 0.45f * slope + 0.2f * std::min(h / 700.0f, 1.0f) > 0.66f) {
                col = kForestC * (0.8f + 0.7f * patch);
                a = 255;
            } else if (slope < 0.18f && h < 520.0f) {
                const float wu = float(c) + 2.5f * patch, wv = float(r) + 2.5f * wood;
                const uint32_t cell = land::hashU(uint32_t(wu / 3.0f), uint32_t(wv / 2.0f), seed);
                col = fieldColour(cell % 4 == 0 ? Surface::Grass : (cell % 4 == 1 ? Surface::Dirt : Surface::Crop),
                                  uint8_t(92 + cell % 73));
            } else {
                col = mixRgb(kGrass, kGrassDry, std::min(std::max(patch * 2.4f - 0.7f, 0.0f), 1.0f));
            }
            uint8_t* p = &op[size_t(r * kOuterPx + c) * 4];
            p[0] = srgb(col.r);
            p[1] = srgb(col.g);
            p[2] = srgb(col.b);
            p[3] = a;
        }
    });
    if (!outerAlbedo_.create2D(GL_SRGB8_ALPHA8, kOuterPx, kOuterPx, 0)) return fail("outer albedo");
    outerAlbedo_.upload2D(0, 0, 0, kOuterPx, kOuterPx, GL_RGBA, GL_UNSIGNED_BYTE, op.data());
    outerAlbedo_.generateMips();

    if (!land::buildDetailArray(detail_, q.detailSize, data_.seed() + 1, q.anisotropy)) return fail("detail array");
    if (!land::buildNoiseTexture(noise_, data_.seed() + 2)) return fail("noise");

    for (gl::Texture& t : sunVis_) {
        if (!t.create2D(GL_R8, n, n)) return fail("sun visibility");
        t.setFilter(GL_LINEAR, GL_LINEAR);
    }
    return true;
}

bool TerrainFeature::build(Renderer& r, const World& w, const SceneQuality& q, uint64_t seed, land::Shared* shared,
                           std::string* log) {
    shared_ = shared;
    data_.build(w, 16, seed);
    if (data_.exportData().minMax.empty()) {
        if (log) *log += "terrain: render export has no CDLOD pyramid (leafCells must divide size - 1)\n";
        return false;
    }
    CdlodSettings s;
    s.gridDim = q.gridDim;
    s.lodRange0 = q.lodRange0;
    tree_.build(data_, s);
    if (!buildTextures(w, q, log)) return false;
    buildGrid(q.gridDim);

    const TerrainDomain& dom = data_.domain();
    const RenderExport& x = data_.exportData();
    const float d[4] = {float(dom.pad), float(dom.playCells), dom.outerStride(), float(dom.outerSize - 1)};
    const float h[4] = {x.hMin, x.hScale, float(dom.dx), float(1.0 / dom.dx)};
    std::copy(d, d + 4, shared->domain);
    std::copy(h, h + 4, shared->hScale);
    shared->height = height_.id();
    shared->outerHeight = outerHeight_.id();
    shared->noise = noise_.id();
    front_ = 0;
    shared->sunVis = sunVis_[0].id();

    if (!shared->build(program_, "terrain", kVS, kFS, q.tier == Quality::High ? "#define DETAIL2 1\n" : "", log))
        return false;
    program_.sampler("uLandcover", land::kUnitLandcover);
    program_.sampler("uNormalTex", land::kUnitNormal);
    program_.sampler("uOuterNormalTex", land::kUnitOuterNormal);
    program_.sampler("uMacroTex", land::kUnitMacro);
    program_.sampler("uOuterAlbedoTex", land::kUnitOuterAlbedo);
    program_.sampler("uDetail", land::kUnitDetail);
    detailFade_ = q.tier == Quality::Low ? 350.0f : (q.tier == Quality::High ? 900.0f : 650.0f);

    // Sun sweep buffers; the first bake happens in the first prepare().
    const int n = x.size;
    sunH_.resize(size_t(n) * size_t(n));
    for (size_t i = 0; i < sunH_.size(); ++i) sunH_[i] = x.hMin + float(x.height16[i]) * x.hScale;
    sunOut_.assign(sunH_.size(), 255);
    horizon_.assign(size_t(n), -1e9f);
    horizonPrev_.assign(size_t(n), -1e9f);
    sunBaked_ = {0, 0, 0};
    sweepLine_ = uploadRow_ = -1;
    (void)r;
    return gl::check("terrain build");
}

void TerrainFeature::startSunVis(const Vec3f& sunDir) {
    sunTarget_ = sunDir;
    sweepLine_ = 0;
    uploadRow_ = -1;
}

// Horizon sweep away from the sun, one grid line at a time along the dominant horizontal sun axis.
void TerrainFeature::stepSunVis(int lines) {
    const int n = data_.exportData().size;
    const float east = sunTarget_.x, north = -sunTarget_.z, up = sunTarget_.y;
    const bool alongE = std::fabs(east) >= std::fabs(north);
    const float major = alongE ? east : north, minor = alongE ? north : east;
    const float am = std::max(std::fabs(major), 1e-4f);
    const float slope = minor / am;  // lateral offset towards the sun per line
    const float horiz = std::sqrt(east * east + north * north);
    const float drop = up / std::max(horiz, 1e-4f) * float(data_.domain().dx) * std::sqrt(1.0f + slope * slope);
    const int lineStride = alongE ? 1 : n, cellStride = alongE ? n : 1;
    for (int k = 0; k < lines && sweepLine_ >= 0 && sweepLine_ < n; ++k, ++sweepLine_) {
        const int line = major > 0.0f ? n - 1 - sweepLine_ : sweepLine_;  // start on the sun side
        horizonPrev_.swap(horizon_);
        for (int c = 0; c < n; ++c) {
            float hs = -1e9f;
            if (sweepLine_ > 0) {
                const float src = std::min(std::max(float(c) + slope, 0.0f), float(n - 1));
                const int i0 = int(src), i1 = std::min(i0 + 1, n - 1);
                const float f = src - float(i0);
                hs = horizonPrev_[size_t(i0)] * (1.0f - f) + horizonPrev_[size_t(i1)] * f - drop;
            }
            const size_t idx = size_t(line) * size_t(lineStride) + size_t(c) * size_t(cellStride);
            const float h = sunH_[idx];
            const float v = std::min(std::max((h - hs) * 0.25f + 1.0f, 0.0f), 1.0f);
            sunOut_[idx] = uint8_t(v * 255.0f + 0.5f);
            horizon_[size_t(c)] = std::max(h, hs);
        }
    }
    if (sweepLine_ >= n) {
        sweepLine_ = -1;
        uploadRow_ = 0;
    }
}

void TerrainFeature::prepare(const Camera& cam, const Vec3f& sunDir) {
    draws_ = 0;
    const auto t0 = std::chrono::steady_clock::now();
    const Vec3f sun = normalize(sunDir);
    const int n = data_.exportData().size;
    const bool first = dot(sunBaked_, sunBaked_) == 0.0f;
    if (sun.y > 0.0f) {
        // Full bake at start-up and after a jump of the sun; otherwise amortised.
        const bool jump = first || dot(sun, sunBaked_) < 0.9998f;
        if (jump && (sweepLine_ < 0 || dot(sun, sunTarget_) < 0.9998f)) startSunVis(sun);
        if (first || (jump && dot(sun, sunBaked_) < 0.995f)) {
            if (sweepLine_ >= 0) stepSunVis(n);
            sunVis_[1 - front_].upload2D(0, 0, 0, n, n, GL_RED, GL_UNSIGNED_BYTE, sunOut_.data());
            front_ = 1 - front_;
            uploadRow_ = -1;
            sunBaked_ = sunTarget_;
        } else if (sweepLine_ < 0 && uploadRow_ < 0 && dot(sun, sunBaked_) < 0.99996f) {
            startSunVis(sun);
        }
        if (sweepLine_ >= 0) stepSunVis(48);
        if (uploadRow_ >= 0) {
            const int rows = std::min(128, n - uploadRow_);
            sunVis_[1 - front_].upload2D(0, 0, uploadRow_, n, rows, GL_RED, GL_UNSIGNED_BYTE,
                                         sunOut_.data() + size_t(uploadRow_) * size_t(n));
            uploadRow_ += rows;
            if (uploadRow_ >= n) {
                uploadRow_ = -1;
                front_ = 1 - front_;
                sunBaked_ = sunTarget_;
            }
        }
    }
    shared_->sunVis = sunVis_[front_].id();
    const auto t1 = std::chrono::steady_clock::now();
    if (first) stats_.sunVisMs = std::chrono::duration<double, std::milli>(t1 - t0).count();

    const Frustum fr = cam.frustum();
    tree_.select(shared_->camU, shared_->camV, double(shared_->camH), &fr, *sel_);
    // Full nodes first, then the half-grid quadrants.
    int count = 0;
    for (int half = 0; half < 2; ++half) {
        const int start = count;
        for (int i = 0; i < sel_->count; ++i) {
            const CdlodNode& nd = sel_->nodes[size_t(i)];
            if (nd.half != (half == 1)) continue;
            float* p = &instances_[size_t(count++) * 4];
            p[0] = nd.u0;
            p[1] = nd.v0;
            p[2] = nd.step;
            p[3] = float(nd.level);
        }
        instanceCount_[half] = count - start;
    }
    if (count > 0) instanceVbo_.update(0, size_t(count) * 16, instances_.data(), true);
    stats_.nodes = sel_->count;
    stats_.triangles = sel_->triangles(tree_.settings().gridDim);
    stats_.selectMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t1).count();
}

void TerrainFeature::draw(const FrameContext& ctx) {
    const auto t0 = std::chrono::steady_clock::now();
    gl::StateCache& s = ctx.state;
    s.depth(true, true, ctx.renderer.sceneDepthFunc());
    s.blend(gl::Blend::Off);
    s.cull(gl::Cull::Back);
    shared_->use(s, program_);
    float morph[12][4] = {};
    for (int k = 0; k < std::min(tree_.levels(), 12); ++k) {
        morph[k][0] = tree_.morphStart(k);
        morph[k][1] = 1.0f / (tree_.morphEnd(k) - tree_.morphStart(k));
    }
    glUniform4fv(program_.loc("uMorph"), 12, &morph[0][0]);
    glUniform4f(program_.loc("uDetailParams"), 1.0f / 7.0f, detailFade_ * 0.5f, 2.0f / detailFade_, 0.0f);
    s.bindTexture(land::kUnitLandcover, GL_TEXTURE_2D, landcover_.id());
    s.bindTexture(land::kUnitNormal, GL_TEXTURE_2D, normal_.id());
    s.bindTexture(land::kUnitOuterNormal, GL_TEXTURE_2D, outerNormal_.id());
    s.bindTexture(land::kUnitMacro, GL_TEXTURE_2D, macro_.id());
    s.bindTexture(land::kUnitOuterAlbedo, GL_TEXTURE_2D, outerAlbedo_.id());
    s.bindTexture(land::kUnitDetail, GL_TEXTURE_2D_ARRAY, detail_.id());
    int first = 0;
    for (int half = 0; half < 2; ++half) {
        if (instanceCount_[half] == 0) continue;
        s.bindVertexArray(vao_[half].id());
        glBindBuffer(GL_ARRAY_BUFFER, instanceVbo_.id());
        glVertexAttribPointer(1, 4, GL_FLOAT, GL_FALSE, 16, reinterpret_cast<const void*>(size_t(first) * 16));
        glDrawElementsInstanced(GL_TRIANGLES, indexCount_[half], GL_UNSIGNED_SHORT, nullptr, instanceCount_[half]);
        ctx.renderer.countDraw(static_cast<long long>(indexCount_[half] / 3) * instanceCount_[half]);
        ++draws_;
        first += instanceCount_[half];
    }
    stats_.submitMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

}  // namespace trike::render
