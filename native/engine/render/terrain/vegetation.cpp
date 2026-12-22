#include "render/terrain/vegetation.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>

#include "render/terrain/cdlod.h"
#include "render/terrain/noise.h"
#include "render/terrain/parallel_for.h"

namespace trike::render {
namespace {

constexpr int kTileQuanta = 640;  // 320 m in 0.5 m units
constexpr int kTilesSide = 65;
constexpr float kMinKeep = 0.22f;

// Must match treeHash() in the shaders.
inline uint32_t treeHash(uint16_t n, uint16_t e) {
    uint32_t h = (uint32_t(n) * 73856093u) ^ (uint32_t(e) * 19349663u);
    h = (h ^ (h >> 13)) * 0x5bd1e995u;
    return h ^ (h >> 15);
}

const char* const kTreeCommon = R"GLSL(
uniform vec3 uCrownColor[5];
uniform vec4 uTreeGrid;  // x = texels per 0.5 m quantum, y = pad, z = sink [m], w = impostor frames per side
uniform vec4 uTreeLod;   // x = far distance, y = thinning start [m], z = minimum kept fraction, w = 1/atlas px
uint treeHash(uvec3 t) {
    uint h = (t.x * 73856093u) ^ (t.y * 19349663u);
    h = (h ^ (h >> 13)) * 0x5bd1e995u;
    return h ^ (h >> 15);
}
vec2 treeDomain(uvec3 t) { return vec2(uTreeGrid.y) + vec2(float(t.y), float(t.x)) * uTreeGrid.x; }
float treeGround(uvec3 t) { return uHScale.x + float(t.z) * uHScale.y - uTreeGrid.z; }
vec3 rotY(vec3 v, float c, float s) { return vec3(c * v.x - s * v.z, v.y, s * v.x + c * v.z); }
vec2 hemiOctEncode(vec3 d) {
    d /= abs(d.x) + abs(d.y) + abs(d.z);
    return vec2(d.x + d.z, d.x - d.z);
}
vec3 hemiOctDecode(vec2 e) {
    vec3 d = vec3(0.5 * (e.x + e.y), 0.0, 0.5 * (e.x - e.y));
    d.y = max(1.0 - abs(d.x) - abs(d.z), 0.0);
    return normalize(d);
}
void frameBasis(vec3 d, out vec3 r, out vec3 u) {
    r = abs(d.y) > 0.999 ? vec3(1.0, 0.0, 0.0) : normalize(cross(vec3(0.0, 1.0, 0.0), d));
    u = cross(d, r);
}
// Per-tree colour variation: brightness and a shift between yellowish and bluish green.
vec3 treeTint(uint h) {
    float a = float((h >> 3) & 255u) / 255.0, b = float((h >> 17) & 255u) / 255.0;
    return mix(vec3(1.25, 1.08, 0.7), vec3(0.85, 0.97, 1.08), a) * (0.75 + 0.5 * b);
}
float hash31(vec3 p) {
    p = fract(p * 0.1031);
    p += dot(p, p.zyx + 31.32);
    return fract((p.x + p.y) * p.z);
}
float noise3(vec3 p) {
    vec3 i = floor(p), f = p - i;
    f = f * f * (3.0 - 2.0 * f);
    float a = mix(hash31(i), hash31(i + vec3(1, 0, 0)), f.x), b = mix(hash31(i + vec3(0, 1, 0)), hash31(i + vec3(1, 1, 0)), f.x);
    float c = mix(hash31(i + vec3(0, 0, 1)), hash31(i + vec3(1, 0, 1)), f.x), d = mix(hash31(i + vec3(0, 1, 1)), hash31(i + vec3(1, 1, 1)), f.x);
    return mix(mix(a, b, f.y), mix(c, d, f.y), f.z);
}
)GLSL";

const char* const kMeshVS = R"GLSL(
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in vec2 aShade;  // occlusion, wood
layout(location = 3) in uvec3 aTree;
layout(location = 4) in uvec2 aSpec;
#ifdef SHADOW_PASS
uniform mat4 uLightVP;
#endif
out vec3 vPos;
out vec3 vN;
out vec3 vObj;
out vec3 vAlb;
out float vVis;
out float vAo;
out float vWood;
void main() {
    uint h = treeHash(aTree);
    float H = float(aSpec.y) * 0.25;
    vec2 d = treeDomain(aTree);
    float yaw = float(h & 1023u) * (6.2831853 / 1024.0);
    float c = cos(yaw), s = sin(yaw);
    vec3 base = domainToRel(d, treeGround(aTree));
    vPos = base + rotY(aPos, c, s) * H;
    vN = rotY(aNormal, c, s);
    vObj = aPos * H + vec3(float(h & 63u));
    vAlb = aShade.y > 0.5 ? vec3(0.085, 0.062, 0.042) : uCrownColor[min(int(aSpec.x), 4)] * treeTint(h);
    vAo = aShade.x;
    vWood = aShade.y;
    vVis = sunVisibility(d);
#ifdef SHADOW_PASS
    gl_Position = uLightVP * vec4(vPos, 1.0);
#else
    gl_Position = finalizeClip(uViewProj * vec4(vPos, 1.0));
#endif
}
)GLSL";

const char* const kMeshFS = R"GLSL(
#ifdef SHADOW_PASS
void main() {}
#else
in vec3 vPos;
in vec3 vN;
in vec3 vObj;
in vec3 vAlb;
in float vVis;
in float vAo;
in float vWood;
layout(location = 0) out vec4 oColor;
void main() {
    float dist = length(vPos);
    // Leaf clusters about 25 cm, fading to their mean with distance.
    float fade = clamp(1.6 - dist / 90.0, 0.0, 1.0);
    float a = noise3(vObj * 3.6);
    float b = noise3(vObj * 11.0);
    float leaf = mix(1.0, 0.15 + 1.1 * a + 0.6 * b, fade * (1.0 - vWood));
    vec3 n = normalize(vN + (vec3(a, b, noise3(vObj * 7.0 + 3.1)) - 0.5) * (1.1 * fade * (1.0 - vWood)));
    // Ragged, leafy silhouettes: bite holes into the grazing rim of every clump.
    float facing = abs(dot(normalize(vN), normalize(vPos)));
    if (vWood < 0.002 && facing < 0.6 && noise3(vObj * 5.5) * fade > 0.12 + facing * 1.3) discard;
    float ndl = dot(n, uSunDir.xyz);
    // Looked up a crown radius towards the sun: the coarse caster must not swallow its own tree.
    float sh = min(vVis, shadowFactor(vPos + uSunDir.xyz * 4.0, n, max(ndl, 0.0))) * sceneShadow(vPos);
    // Self shadowing of the crown: the side facing away from the sun is darker.
    sh *= clamp(0.35 + 0.65 * vAo, 0.0, 1.0);
    oColor = shadeFoliage(vAlb * leaf * vAo, vPos, n, sh, clamp(vAo, 0.0, 1.0));
}
#endif
)GLSL";

const char* const kBakeVS = R"GLSL(
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in vec2 aShade;
uniform vec4 uBakeDir;  // xyz frame direction (towards the viewer), w = species
out vec3 vN;
out vec3 vObj;
out vec3 vAlb;
out float vWood;
void main() {
    int sp = int(uBakeDir.w + 0.5);
    vec3 r, u;
    frameBasis(uBakeDir.xyz, r, u);
    vec3 q = aPos - vec3(0.0, 0.5, 0.0);
    vN = aNormal;
    vObj = aPos * 12.0;  // a typical 12 m tree
    vAlb = (aShade.y > 0.5 ? vec3(0.085, 0.062, 0.042) : uCrownColor[sp]) * aShade.x;
    vWood = aShade.y;
    gl_Position = vec4(dot(q, r) / 0.7, dot(q, u) / 0.7, -dot(q, uBakeDir.xyz) / 0.8, 1.0);
}
)GLSL";

const char* const kBakeFS = R"GLSL(
in vec3 vN;
in vec3 vObj;
in vec3 vAlb;
in float vWood;
layout(location = 0) out vec4 oColor;
layout(location = 1) out vec4 oNormal;
void main() {
    float a = noise3(vObj * 1.7), b = noise3(vObj * 4.3);
    if (vWood < 0.5 && a * 0.6 + b * 0.4 < 0.33) discard;  // ragged, leafy silhouette
    float leaf = mix(0.25 + 0.95 * a + 0.55 * b, 1.0, vWood);
    vec3 n = normalize(vN + (vec3(a, b, noise3(vObj * 2.9 + 3.1)) - 0.5) * 0.9 * (1.0 - vWood));
    oColor = vec4(vAlb * leaf, 1.0);
    oNormal = vec4(n * 0.5 + 0.5, 1.0);
}
)GLSL";

const char* const kImpostorVS = R"GLSL(
layout(location = 0) in vec2 aCorner;
layout(location = 1) in uvec3 aTree;
layout(location = 2) in uvec2 aSpec;
out vec3 vPos;
out vec3 vUvL;
out vec2 vRot;
out float vVis;
out vec3 vTint;
void main() {
    uint h = treeHash(aTree);
    float H = float(aSpec.y) * 0.25;
    vec2 d = treeDomain(aTree);
    float yaw = float(h & 1023u) * (6.2831853 / 1024.0);
    float c = cos(yaw), s = sin(yaw);
    vec3 base = domainToRel(d, treeGround(aTree));
    float dist = max(length(base), 1.0);
    // Distant density LOD: a random subset survives, each a little wider and taller.
    float keep = clamp(uTreeLod.y / dist, uTreeLod.z, 1.0);
    float rank = float((h >> 8) & 65535u) / 65536.0;
    float scale = clamp((keep * 1.1 - rank) / 0.1, 0.0, 1.0) * (1.0 - smoothstep(0.86, 1.0, dist / uTreeLod.x));
    float wide = inversesqrt(keep);
    float tall = 1.0 + (wide - 1.0) * 0.2;
    vec3 center = base + vec3(0.0, 0.5 * H * tall, 0.0);
    vec3 toV = -normalize(center);
    vec3 dl = rotY(toV, c, -s);
    dl.y = max(dl.y, 0.0);
    float N = uTreeGrid.w;
    vec2 f = clamp(floor((hemiOctEncode(dl) * 0.5 + 0.5) * N), vec2(0.0), vec2(N - 1.0));
    vec3 df = hemiOctDecode((f + 0.5) / N * 2.0 - 1.0);
    vec3 rf, uf;
    frameBasis(df, rf, uf);
    vec3 right = rotY(rf, c, s), up = rotY(uf, c, s);
    vPos = center + (right * (aCorner.x * wide) + up * (aCorner.y * tall)) * (0.7 * H * scale);
    vUvL = vec3((aCorner * 0.5 + 0.5 + f) / N, float(aSpec.x));
    vRot = vec2(c, s);
    vVis = sunVisibility(d);
    vTint = treeTint(h);
    gl_Position = scale > 0.0 ? finalizeClip(uViewProj * vec4(vPos, 1.0)) : vec4(0.0, 0.0, 0.0, 1.0);
}
)GLSL";

const char* const kImpostorFS = R"GLSL(
uniform mediump sampler2DArray uImpostor;
uniform mediump sampler2DArray uImpostorNormal;
in vec3 vPos;
in vec3 vUvL;
in vec2 vRot;
in float vVis;
in vec3 vTint;
layout(location = 0) out vec4 oColor;
void main() {
    vec4 a = texture(uImpostor, vUvL, -0.4);
    vec2 g = max(abs(dFdx(vUvL.xy)), abs(dFdy(vUvL.xy))) / uTreeLod.w;
    float lod = max(log2(max(g.x, g.y)), 0.0);
    float alpha = a.a * (1.0 + 0.3 * lod);  // keep coverage under minification (Golus 2017)
#ifdef USE_A2C
    alpha = clamp((alpha - 0.5) / max(fwidth(alpha), 1e-4) + 0.5, 0.0, 1.0);
    if (alpha < 0.02) discard;
#else
    if (alpha < 0.45) discard;
    alpha = 1.0;
#endif
    vec3 n = texture(uImpostorNormal, vUvL).xyz * 2.0 - 1.0;
    n = normalize(vec3(vRot.x * n.x - vRot.y * n.z, n.y, vRot.y * n.x + vRot.x * n.z));
    float ndl = dot(n, uSunDir.xyz);
    float sh = min(vVis, shadowFactor(vPos + uSunDir.xyz * 4.0, n, max(ndl, 0.0))) * sceneShadow(vPos) * 0.85;
    vec4 col = shadeFoliage(a.rgb * vTint, vPos, n, sh, 0.85);
    oColor = vec4(col.rgb, alpha);
}
)GLSL";

const char* const kGrassVS = R"GLSL(
layout(location = 0) in vec4 aBlade;  // x, y (0..1 of height), z, tip weight
uniform highp usampler2D uLandcover;
uniform sampler2D uMacroTex;
uniform vec4 uGrass;     // xy = first cell, z = spacing [m], w = instances per side
uniform vec4 uGrassCam;  // xy = camera position in domain metres, z = radius [m], w = time [s]
uniform vec4 uRunway;    // xy = centre in domain texels relative to (0,0), zw = axis (east, north)
uniform vec4 uRunwaySize;  // x = half length [m], y = half width [m], zw = wind (east, north) [m/s]
out vec3 vPos;
out vec3 vAlb;
out float vVis;
out float vTip;
void main() {
    int side = int(uGrass.w);
    vec2 cell = uGrass.xy + vec2(float(gl_InstanceID % side), float(gl_InstanceID / side));
    uvec2 uc = uvec2(ivec2(cell));
    uint h = (uc.x * 73856093u) ^ (uc.y * 19349663u);
    h = (h ^ (h >> 13)) * 0x5bd1e995u;
    h ^= h >> 15;
    vec2 jit = vec2(float(h & 255u), float((h >> 8) & 255u)) / 255.0;
    vec2 wm = (cell + jit) * uGrass.z;
    vec2 p = wm * uHScale.w;
    float dist = length(wm - uGrassCam.xy);
    float fade = 1.0 - smoothstep(0.65, 1.0, dist / uGrassCam.z);
    vec2 cu = p + coverWarp(p);
    ivec2 t = ivec2(floor(cu - uDomain.x + 0.5));
    int cls = -1;
    if (all(greaterThanEqual(t, ivec2(0))) && all(lessThanEqual(t, ivec2(int(uDomain.y))))) {
        uint cover = texelFetch(uLandcover, t, 0).r;
        if ((cover & 128u) == 0u) cls = int(cover & 15u);  // no grass next to roads
    }
    float r = float((h >> 16) & 255u) / 255.0;
    float height = 0.0;
    vec3 col = vec3(0.0);
    if (cls == 2 || cls == 3 || cls == 4 && r < 0.12) {
        vec4 mac = textureLod(uMacroTex, playUv(cu), 0.0);
        float mott = textureLod(uNoise, wm / 530.0, 0.0).r, mott2 = textureLod(uNoise, wm / 97.0, 0.0).g;
        col = mac.rgb * (0.81 + 0.26 * mott + 0.12 * mott2);
        float tuft = textureLod(uNoise, wm / 41.0, 0.0).b;
        height = cls == 3 ? 0.28 + 0.2 * r : (0.05 + 0.3 * r * r) * (0.4 + 1.2 * tuft);
        vec2 rel = (p - uRunway.xy) * uHScale.z;
        float al = dot(rel, uRunway.zw), ac = dot(rel, vec2(uRunway.w, -uRunway.z));
        if (abs(al) < uRunwaySize.x + 8.0 && abs(ac) < uRunwaySize.y * 0.5 + 2.0) height = 0.0;  // runway itself
        else if (abs(al) < 390.0 && abs(ac) < 55.0) height *= 0.4;                               // mown field
    }
    height *= fade;
    float yaw = float(h >> 24) * (6.2831853 / 256.0);
    float c = cos(yaw), s = sin(yaw);
    vec3 local = vec3(c * aBlade.x - s * aBlade.z, aBlade.y, s * aBlade.x + c * aBlade.z);
    local.xz *= uGrass.z * (0.6 + 0.6 * fade);
    local.y *= height;
    float sway = sin(uGrassCam.w * 2.3 + wm.x * 0.7 + wm.y * 0.45) * 0.5 + 0.8;
    local.xz += vec2(uRunwaySize.z, -uRunwaySize.w) * (0.025 * sway * aBlade.w * height);
    vPos = domainToRel(p, heightAt(p)) + local;
    vAlb = col * mix(0.75, 1.2, aBlade.w) * mix(vec3(1.0), vec3(1.18, 1.08, 0.75), aBlade.w * r);
    vVis = sunVisibility(p);
    vTip = aBlade.w;
    gl_Position = height > 0.004 ? finalizeClip(uViewProj * vec4(vPos, 1.0)) : vec4(0.0, 0.0, 0.0, 1.0);
}
)GLSL";

const char* const kGrassFS = R"GLSL(
in vec3 vPos;
in vec3 vAlb;
in float vVis;
in float vTip;
layout(location = 0) out vec4 oColor;
void main() {
    vec3 n = vec3(0.0, 1.0, 0.0);
    float sh = min(vVis, shadowFactor(vPos, n, max(uSunDir.y, 0.0))) * sceneShadow(vPos);
    float ndl = max(uSunDir.y, 0.0) * 0.8 + 0.2;
    float back = pow(max(dot(normalize(vPos), uSunDir.xyz), 0.0), 3.0) * vTip * 0.6;
    oColor = shadeSurface(vAlb, vPos, n, ndl + back, sh, 0.6 + 0.4 * vTip);
}
)GLSL";

constexpr float kCrown[kTreeSpeciesCount][3] = {{0.058f, 0.092f, 0.022f},
                                                {0.024f, 0.052f, 0.027f},
                                                {0.020f, 0.042f, 0.020f},
                                                {0.085f, 0.125f, 0.028f},
                                                {0.100f, 0.135f, 0.060f}};

}  // namespace

void VegetationFeature::collectTrees(const World& w, float extraPerSample) {
    const GridSpec& g = w.terrain().grid();
    trees_ = w.trees();
    const std::vector<uint8_t>& lc = w.terrain().landcover();
    const uint32_t seed = uint32_t(w.config().seed) ^ 0x7ee5u;
    // One list per grid row, joined in row order afterwards.
    std::vector<std::vector<TreeInstance>> rows(static_cast<size_t>(g.size));
    land::parallelFor(g.size - 2, [&](int row) {
        const int r = row + 1;
        for (int c = 1; c < g.size - 1; ++c) {
            if (lc[w.terrain().index(r, c)] != uint8_t(Surface::Forest)) continue;
            // Fewer at the margins so that the forest edge stays ragged.
            int inside = 0;
            for (int k = 0; k < 4; ++k) {
                const int dr = k == 0 ? 1 : (k == 1 ? -1 : 0), dc = k == 2 ? 1 : (k == 3 ? -1 : 0);
                inside += lc[w.terrain().index(r + dr, c + dc)] == uint8_t(Surface::Forest);
            }
            const float want = extraPerSample * (0.4f + 0.15f * float(inside));
            const int count = int(want + land::hashF(uint32_t(r), uint32_t(c), seed));
            for (int k = 0; k < count; ++k) {
                const uint32_t key = uint32_t(c) * 8u + uint32_t(k);
                const double n = g.n0 + (r + double(land::hashF(uint32_t(r), key, seed + 1u)) - 0.5) * g.dx;
                const double e = g.e0 + (c + double(land::hashF(uint32_t(r), key, seed + 2u)) - 0.5) * g.dx;
                const float u = land::hashF(uint32_t(r), key, seed + 3u);
                const float z = w.terrain().at(r, c);
                const TreeSpecies sp = z > 950.0f || (z > 520.0f && u < 0.5f) || u > 0.9f ? TreeSpecies::Conifer
                                                                                          : TreeSpecies::Broadleaf;
                const float hu = land::hashF(uint32_t(r), key, seed + 4u);
                const float height = sp == TreeSpecies::Conifer ? 9.0f + 9.0f * hu : 7.5f + 7.0f * hu;
                TreeInstance t;
                t.n = uint16_t((n - g.n0) * 2.0 + 0.5);
                t.e = uint16_t((e - g.e0) * 2.0 + 0.5);
                const double q = (w.terrain().height(w.treeN(t), w.treeE(t)) - double(w.hMin())) / double(w.hScale());
                t.z = uint16_t(std::min(std::max(q + 0.5, 0.0), 65535.0));
                t.species = uint8_t(sp);
                t.height = uint8_t(height * 4.0f);
                rows[static_cast<size_t>(r)].push_back(t);
            }
        }
    });
    size_t total = trees_.size();
    for (const auto& row : rows) total += row.size();
    trees_.reserve(total);
    for (auto& row : rows) {
        trees_.insert(trees_.end(), row.begin(), row.end());
        std::vector<TreeInstance>().swap(row);
    }
    // Sort into 320 m tiles, each ordered by the hash rank so that any prefix is a uniform random subset: a counting
    // sort by tile, then every tile on its own (the source index breaks ties, so the order is fully determined).
    const auto tileOf = [](const TreeInstance& t) {
        return size_t(t.n / kTileQuanta) * kTilesSide + size_t(t.e / kTileQuanta);
    };
    tiles_.assign(size_t(kTilesSide) * kTilesSide, Tile{});
    for (const TreeInstance& t : trees_) ++tiles_[tileOf(t)].count;
    std::vector<uint32_t> cursor(tiles_.size());
    uint32_t at = 0;
    for (size_t i = 0; i < tiles_.size(); ++i) {
        tiles_[i].first = cursor[i] = at;
        at += tiles_[i].count;
    }
    std::vector<uint32_t> order(trees_.size());
    for (size_t i = 0; i < trees_.size(); ++i) order[cursor[tileOf(trees_[i])]++] = uint32_t(i);
    std::vector<TreeInstance> sorted(trees_.size());
    land::parallelFor(int(tiles_.size()), [&](int ti) {
        Tile& tile = tiles_[size_t(ti)];
        std::vector<uint64_t> keys(tile.count);
        for (uint32_t k = 0; k < tile.count; ++k) {
            const uint32_t src = order[tile.first + k];
            const TreeInstance& t = trees_[src];
            keys[k] = uint64_t((treeHash(t.n, t.e) >> 8) & 65535u) << 32 | src;
        }
        std::sort(keys.begin(), keys.end());
        for (uint32_t k = 0; k < tile.count; ++k) {
            const TreeInstance t = trees_[uint32_t(keys[k])];
            sorted[tile.first + k] = t;
            const float h = hMin_ + float(t.z) * hScale_;
            tile.lo = std::min(tile.lo, h);
            tile.hi = std::max(tile.hi, h + float(t.height) * 0.3f);
        }
    });
    trees_.swap(sorted);
}

bool VegetationFeature::build(Renderer& r, const World& w, const SceneQuality& q, const land::Shared* shared,
                              GLuint landcover, GLuint macro, std::string* log) {
    q_ = q;
    shared_ = shared;
    landcover_ = landcover;
    macro_ = macro;
    hMin_ = w.hMin();
    hScale_ = w.hScale();
    originN_ = w.terrain().grid().n0;
    originE_ = w.terrain().grid().e0;
    a2c_ = r.sampleCount() > 1;
    collectTrees(w, q.extraTrees);
    visible_.reserve(size_t(kTilesSide) * kTilesSide);
    meshList_.assign(size_t(kMeshCap) * kTreeSpeciesCount, TreeInstance{});
    shadowList_.assign(size_t(kShadowCap) * kTreeSpeciesCount, TreeInstance{});
    impostorCap_ = q.maxImpostors;
    impostorList_.assign(size_t(impostorCap_), TreeInstance{});

    const std::string treeDefs = a2c_ ? "#define USE_A2C 1\n" : "";
    const std::string meshVs = std::string(kTreeCommon) + kMeshVS, meshFs = std::string(kTreeCommon) + kMeshFS;
    if (!shared->build(mesh_, "tree_mesh", meshVs.c_str(), meshFs.c_str(), "", log)) return false;
    if (!shared->build(meshShadow_, "tree_mesh_shadow", meshVs.c_str(), meshFs.c_str(), "#define SHADOW_PASS 1\n", log))
        return false;
    const std::string impVs = std::string(kTreeCommon) + kImpostorVS, impFs = std::string(kTreeCommon) + kImpostorFS;
    if (!shared->build(impostor_, "tree_impostor", impVs.c_str(), impFs.c_str(), treeDefs.c_str(), log)) return false;
    impostor_.sampler("uImpostor", land::kUnitMacro);
    impostor_.sampler("uImpostorNormal", land::kUnitDetail);

    meshes_ = land::buildTreeMeshes();
    meshVbo_.create(GL_ARRAY_BUFFER, meshes_.vertices.size() * sizeof(land::TreeVertex), meshes_.vertices.data());
    meshIbo_.create(GL_ELEMENT_ARRAY_BUFFER, meshes_.indices.size() * 2, meshes_.indices.data());
    meshInst_.create(GL_ARRAY_BUFFER, meshList_.size() * sizeof(TreeInstance), nullptr, GL_STREAM_DRAW);
    shadowInst_.create(GL_ARRAY_BUFFER, shadowList_.size() * sizeof(TreeInstance), nullptr, GL_STREAM_DRAW);
    impInst_.create(GL_ARRAY_BUFFER, impostorList_.size() * sizeof(TreeInstance), nullptr, GL_STREAM_DRAW);
    const auto meshVao = [this](gl::VertexArray& vao, const gl::Buffer& inst) {
        const GLsizei s = sizeof(land::TreeVertex);
        vao.create();
        vao.attrib(0, meshVbo_, 3, GL_FLOAT, false, s, offsetof(land::TreeVertex, x));
        vao.attrib(1, meshVbo_, 3, GL_FLOAT, false, s, offsetof(land::TreeVertex, nx));
        vao.attrib(2, meshVbo_, 2, GL_FLOAT, false, s, offsetof(land::TreeVertex, shade));
        vao.attribI(3, inst, 3, GL_UNSIGNED_SHORT, 8, 0, 1);
        vao.attribI(4, inst, 2, GL_UNSIGNED_BYTE, 8, 6, 1);
        vao.indices(meshIbo_);
    };
    meshVao(meshVao_, meshInst_);
    meshVao(shadowVao_, shadowInst_);
    const float quad[8] = {-1, -1, 1, -1, -1, 1, 1, 1};
    quad_.create(GL_ARRAY_BUFFER, sizeof quad, quad);
    impVao_.create();
    impVao_.attrib(0, quad_, 2, GL_FLOAT, false, 8, 0);
    impVao_.attribI(1, impInst_, 3, GL_UNSIGNED_SHORT, 8, 0, 1);
    impVao_.attribI(2, impInst_, 2, GL_UNSIGNED_BYTE, 8, 6, 1);

    grassOn_ = q.grass;
    if (grassOn_) {
        if (!shared->build(grass_, "grass", kGrassVS, kGrassFS, "", log)) return false;
        grass_.sampler("uLandcover", land::kUnitLandcover);
        grass_.sampler("uMacroTex", land::kUnitMacro);
        // One tuft: blades as single tapered triangles around the cell centre.
        std::vector<float> v;
        const int blades = q.tier == Quality::High ? 9 : 7;
        for (int i = 0; i < blades; ++i) {
            const float a = 6.2831853f * float(i) / float(blades) + 0.7f * land::hashF(uint32_t(i), 1u, 2u);
            const float rad = 0.15f + 0.5f * land::hashF(uint32_t(i), 2u, 2u);
            const float cx = std::cos(a) * rad, cz = std::sin(a) * rad;
            const float sx = -std::sin(a) * 0.055f, sz = std::cos(a) * 0.055f;
            const float lean = 0.15f + 0.4f * land::hashF(uint32_t(i), 3u, 2u);
            const float tall = 0.6f + 0.4f * land::hashF(uint32_t(i), 4u, 2u);
            const float tri[12] = {cx - sx, -0.05f, cz - sz, 0.0f, cx + sx, -0.05f, cz + sz, 0.0f,
                                   cx + std::cos(a) * lean, tall, cz + std::sin(a) * lean, 1.0f};
            v.insert(v.end(), tri, tri + 12);
        }
        tuftVertices_ = blades * 3;
        tuftVbo_.create(GL_ARRAY_BUFFER, v.size() * 4, v.data());
        tuftVao_.create();
        tuftVao_.attrib(0, tuftVbo_, 4, GL_FLOAT, false, 16, 0);
        grassSpacing_ = q.tier == Quality::High ? 0.5f : 0.6f;
        grassSide_ = q.tier == Quality::High ? 72 : 52;
        const Airfield& af = w.airfield();
        const TerrainDomain dom{};  // default domain padding
        runwayCentre_[0] = float(dom.pad + (af.e - originE_) / w.terrain().grid().dx);
        runwayCentre_[1] = float(dom.pad + (af.n - originN_) / w.terrain().grid().dx);
        runway_[0] = float(af.axisE);
        runway_[1] = float(af.axisN);
        runway_[2] = float(0.5 * af.length);
        runway_[3] = float(0.5 * af.width);
    }
    glBindVertexArray(0);
    return bake(log);
}

bool VegetationFeature::bake(std::string* log) {
    const auto t0 = std::chrono::steady_clock::now();
    const int frames = q_.impostorFrames, px = q_.impostorPx, size = frames * px;
    int levels = 1;
    for (int m = px; m > 4; m >>= 1) ++levels;  // stop before neighbouring frames melt together
    if (!atlas_.create2DArray(GL_SRGB8_ALPHA8, size, size, kTreeSpeciesCount, levels) ||
        !atlasNormal_.create2DArray(GL_RGBA8, size, size, kTreeSpeciesCount, levels)) {
        if (log) *log += "vegetation: impostor atlas allocation failed\n";
        return false;
    }
    gl::Program bakeProgram;
    const std::string vs = std::string(kTreeCommon) + kBakeVS, fs = std::string(kTreeCommon) + kBakeFS;
    if (!shared_->build(bakeProgram, "tree_bake", vs.c_str(), fs.c_str(), "", log)) return false;
    gl::Renderbuffer depth;
    gl::Framebuffer fbo;
    if (!depth.create(GL_DEPTH_COMPONENT24, size, size)) return false;
    fbo.create();
    fbo.attachDepth(depth);
    glUseProgram(bakeProgram.id());
    glUniform3fv(bakeProgram.loc("uCrownColor"), kTreeSpeciesCount, &kCrown[0][0]);
    glEnable(GL_DEPTH_TEST);
    glDepthMask(GL_TRUE);
    glDepthFunc(GL_LESS);
    glDisable(GL_BLEND);
    glDisable(GL_CULL_FACE);
    glDisable(GL_SCISSOR_TEST);
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
    glBindVertexArray(meshVao_.id());
    for (int s = 0; s < kTreeSpeciesCount; ++s) {
        fbo.attachColor(atlas_, 0, 0, s);
        fbo.attachColor(atlasNormal_, 1, 0, s);
        fbo.drawBuffers(2);
        if (!fbo.complete()) {
            if (log) *log += "vegetation: impostor FBO incomplete: " + std::to_string(size) + "\n";
            glBindFramebuffer(GL_FRAMEBUFFER, 0);
            return false;
        }
        glViewport(0, 0, size, size);
        const float clear[4] = {kCrown[s][0], kCrown[s][1], kCrown[s][2], 0.0f};
        const float up[4] = {0.5f, 1.0f, 0.5f, 0.0f};
        const float one = 1.0f;
        glClearBufferfv(GL_COLOR, 0, clear);
        glClearBufferfv(GL_COLOR, 1, up);
        glClearBufferfv(GL_DEPTH, 0, &one);
        for (int j = 0; j < frames; ++j)
            for (int i = 0; i < frames; ++i) {
                // Same hemi-octahedral decode as the shader.
                const float ex = (float(i) + 0.5f) / float(frames) * 2.0f - 1.0f;
                const float ey = (float(j) + 0.5f) / float(frames) * 2.0f - 1.0f;
                Vec3f d{0.5f * (ex + ey), 0.0f, 0.5f * (ex - ey)};
                d.y = std::max(1.0f - std::fabs(d.x) - std::fabs(d.z), 0.0f);
                d = normalize(d);
                glViewport(i * px, j * px, px, px);
                glUniform4f(bakeProgram.loc("uBakeDir"), d.x, d.y, d.z, float(s));
                glDrawElements(GL_TRIANGLES, meshes_.full[s].indexCount, GL_UNSIGNED_SHORT,
                               reinterpret_cast<const void*>(size_t(meshes_.full[s].firstIndex) * 2));
            }
    }
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glBindVertexArray(0);
    glUseProgram(0);
    for (gl::Texture* t : {&atlas_, &atlasNormal_}) {
        t->generateMips();
        t->setFilter(GL_LINEAR_MIPMAP_LINEAR, GL_LINEAR);
    }
    glFinish();
    stats_.bakeMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    return gl::check("impostor bake");
}

void VegetationFeature::prepare(const Camera& cam, float timeSec, const Vec3f& shadowFocus, float windEast,
                                float windSouth, float agl) {
    groundAgl_ = agl;
    const auto t0 = std::chrono::steady_clock::now();
    time_ = timeSec;
    wind_[0] = windEast;
    wind_[1] = -windSouth;
    draws_ = 0;
    const Frustum fr = cam.frustum();
    // Camera in tree grid metres (east, north).
    const float ce = float(cam.positionNed().y - originE_), cn = float(cam.positionNed().x - originN_);
    const float camH = float(-cam.positionNed().z);
    const float far = q_.treeFarDist, thin = q_.treeThinDist, meshD = q_.treeMeshDist;
    constexpr float kTile = 0.5f * kTileQuanta;

    visible_.clear();
    const int i0 = std::max(int((ce - far) / kTile), 0), i1 = std::min(int((ce + far) / kTile), kTilesSide - 1);
    const int j0 = std::max(int((cn - far) / kTile), 0), j1 = std::min(int((cn + far) / kTile), kTilesSide - 1);
    for (int j = j0; j <= j1; ++j)
        for (int i = i0; i <= i1; ++i) {
            const Tile& t = tiles_[size_t(j * kTilesSide + i)];
            if (t.count == 0) continue;
            const float x0 = float(i) * kTile - ce, z1 = -(float(j) * kTile - cn);
            const float x1 = x0 + kTile, z0 = z1 - kTile;
            const float ex = std::max({x0, -x1, 0.0f}), ez = std::max({z0, -z1, 0.0f});
            const float ey = std::max({t.lo - camH, camH - t.hi, 0.0f});
            const float d = std::sqrt(ex * ex + ez * ez + ey * ey);
            if (d > far) continue;
            if (!fr.aabbVisible({x0 - 8.0f, t.lo - camH, z0 - 8.0f}, {x1 + 8.0f, t.hi - camH + 6.0f, z1 + 8.0f})) continue;
            visible_.push_back({d, uint32_t(j * kTilesSide + i)});
        }
    std::sort(visible_.begin(), visible_.end(), [](const Visible& a, const Visible& b) { return a.dist < b.dist; });

    std::fill(meshCount_, meshCount_ + kTreeSpeciesCount, 0);
    impostorCount_ = 0;
    for (const Visible& v : visible_) {
        const Tile& t = tiles_[v.tile];
        const float keep = std::min(std::max(thin / std::max(v.dist, 1.0f), kMinKeep), 1.0f);
        uint32_t count = t.count;
        if (keep < 0.91f) {
            const uint16_t limit = uint16_t(keep * 1.1f * 65535.0f);
            const TreeInstance* begin = trees_.data() + t.first;  // sorted by rank within the tile
            count = uint32_t(std::upper_bound(begin, begin + t.count, limit,
                                              [](uint32_t lim, const TreeInstance& tr) {
                                                  return lim < ((treeHash(tr.n, tr.e) >> 8) & 65535u);
                                              }) -
                             begin);
        }
        const TreeInstance* src = trees_.data() + t.first;
        if (v.dist > meshD * 1.2f) {
            const int n = std::min(int(count), impostorCap_ - impostorCount_);
            std::copy(src, src + n, impostorList_.data() + impostorCount_);
            impostorCount_ += n;
            continue;
        }
        for (uint32_t k = 0; k < count; ++k) {
            const TreeInstance& tr = src[k];
            const float dx = 0.5f * float(tr.e) - ce, dz = 0.5f * float(tr.n) - cn;
            const float dy = hMin_ + float(tr.z) * hScale_ - camH;
            const float d2 = dx * dx + dz * dz + dy * dy;
            // Each tree switches at its own distance, so there is no visible front.
            const float sw = meshD * (0.8f + 0.4f * float(treeHash(tr.n, tr.e) >> 24) / 255.0f);
            const int sp = std::min<int>(tr.species, kTreeSpeciesCount - 1);
            if (d2 < sw * sw && meshCount_[sp] < kMeshCap) {
                // Trees wholly behind the camera are skipped.
                const Vec3f f = cam.forward();
                if (dx * f.x + dy * f.y - dz * f.z > -18.0f)
                    meshList_[size_t(sp * kMeshCap + meshCount_[sp]++)] = tr;
            } else if (impostorCount_ < impostorCap_) {
                impostorList_[size_t(impostorCount_++)] = tr;
            }
        }
    }

    // Shadow casters: everything within the shadow radius of the focus, visible or not.
    std::fill(shadowCount_, shadowCount_ + kTreeSpeciesCount, 0);
    {
        const float fe = ce + shadowFocus.x, fn = cn - shadowFocus.z, rad = q_.shadowRadius * 1.1f;
        const int a0 = std::max(int((fe - rad) / kTile), 0), a1 = std::min(int((fe + rad) / kTile), kTilesSide - 1);
        const int b0 = std::max(int((fn - rad) / kTile), 0), b1 = std::min(int((fn + rad) / kTile), kTilesSide - 1);
        for (int j = b0; j <= b1; ++j)
            for (int i = a0; i <= a1; ++i) {
                const Tile& t = tiles_[size_t(j * kTilesSide + i)];
                for (uint32_t k = t.first; k < t.first + t.count; ++k) {
                    const TreeInstance& tr = trees_[k];
                    const float dx = 0.5f * float(tr.e) - fe, dz = 0.5f * float(tr.n) - fn;
                    if (dx * dx + dz * dz > rad * rad) continue;
                    const int sp = std::min<int>(tr.species, kTreeSpeciesCount - 1);
                    if (shadowCount_[sp] < kShadowCap) shadowList_[size_t(sp * kShadowCap + shadowCount_[sp]++)] = tr;
                }
            }
    }

    stats_.visibleCells = int(visible_.size());
    stats_.impostors = impostorCount_;
    stats_.meshTrees = stats_.shadowTrees = 0;
    for (int s = 0; s < kTreeSpeciesCount; ++s) {
        stats_.meshTrees += meshCount_[s];
        stats_.shadowTrees += shadowCount_[s];
    }

    // Orphan once, then fill the used ranges.
    meshInst_.update(0, 8, meshList_.data(), true);
    shadowInst_.update(0, 8, shadowList_.data(), true);
    for (int s = 0; s < kTreeSpeciesCount; ++s) {
        if (meshCount_[s])
            meshInst_.update(size_t(s) * kMeshCap * 8, size_t(meshCount_[s]) * 8, meshList_.data() + s * kMeshCap);
        if (shadowCount_[s])
            shadowInst_.update(size_t(s) * kShadowCap * 8, size_t(shadowCount_[s]) * 8, shadowList_.data() + s * kShadowCap);
    }
    if (impostorCount_) impInst_.update(0, size_t(impostorCount_) * 8, impostorList_.data(), true);

    stats_.gatherMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

void VegetationFeature::setTreeUniforms(const gl::Program& p) const {
    const float dx = shared_->hScale[2];
    glUniform3fv(p.loc("uCrownColor"), kTreeSpeciesCount, &kCrown[0][0]);
    glUniform4f(p.loc("uTreeGrid"), 0.5f / dx, shared_->domain[0], 0.25f, float(q_.impostorFrames));
    glUniform4f(p.loc("uTreeLod"), q_.treeFarDist, q_.treeThinDist, kMinKeep,
                1.0f / float(q_.impostorFrames * q_.impostorPx));
}

void VegetationFeature::drawMeshList(Renderer& r, const gl::Buffer& vbo, const gl::VertexArray& vao, const int* count,
                                     int cap, const land::TreeRange* ranges) {
    r.state().bindVertexArray(vao.id());
    glBindBuffer(GL_ARRAY_BUFFER, vbo.id());
    for (int s = 0; s < kTreeSpeciesCount; ++s) {
        if (count[s] == 0) continue;
        const size_t base = size_t(s) * size_t(cap) * 8;
        glVertexAttribIPointer(3, 3, GL_UNSIGNED_SHORT, 8, reinterpret_cast<const void*>(base));
        glVertexAttribIPointer(4, 2, GL_UNSIGNED_BYTE, 8, reinterpret_cast<const void*>(base + 6));
        glDrawElementsInstanced(GL_TRIANGLES, ranges[s].indexCount, GL_UNSIGNED_SHORT,
                                reinterpret_cast<const void*>(size_t(ranges[s].firstIndex) * 2), count[s]);
        r.countDraw(static_cast<long long>(ranges[s].indexCount / 3) * count[s]);
    }
}

void VegetationFeature::draw(const FrameContext& ctx) {
    const auto t0 = std::chrono::steady_clock::now();
    gl::StateCache& s = ctx.state;
    s.depth(true, true, ctx.renderer.sceneDepthFunc());
    s.blend(gl::Blend::Off);
    s.cull(gl::Cull::Off);
    shared_->use(s, mesh_);
    setTreeUniforms(mesh_);
    const int before = ctx.renderer.stats().drawCalls;
    drawMeshList(ctx.renderer, meshInst_, meshVao_, meshCount_, kMeshCap, meshes_.full);
    draws_ += ctx.renderer.stats().drawCalls - before;
    stats_.submitMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

void VegetationFeature::drawShadow(const ShadowContext& ctx) {
    ctx.state.cull(gl::Cull::Off);
    shared_->use(ctx.state, meshShadow_);
    ctx.state.bindTexture(land::kUnitShadow, GL_TEXTURE_2D, 0);
    setTreeUniforms(meshShadow_);
    glUniformMatrix4fv(meshShadow_.loc("uLightVP"), 1, GL_FALSE, ctx.lightViewProj.m);
    drawMeshList(ctx.renderer, shadowInst_, shadowVao_, shadowCount_, kShadowCap, meshes_.shadow);
}

void VegetationFeature::drawLate(const FrameContext& ctx) {
    const auto t0 = std::chrono::steady_clock::now();
    gl::StateCache& s = ctx.state;
    s.depth(true, true, ctx.renderer.sceneDepthFunc());
    s.blend(gl::Blend::Off);
    s.cull(gl::Cull::Off);
    const Camera& cam = ctx.camera;
    // Grass only when the camera is within a few dozen metres of the ground.
    if (grassOn_ && groundAgl_ < 35.0f) {
        const double e = cam.positionNed().y - originE_ + double(shared_->domain[0]) * double(shared_->hScale[2]);
        const double n = cam.positionNed().x - originN_ + double(shared_->domain[0]) * double(shared_->hScale[2]);
        const float radius = 0.5f * grassSpacing_ * float(grassSide_);
        const Vec3f f = cam.forward();
        const float fl = std::sqrt(f.x * f.x + f.z * f.z) + 1e-5f;
        const float shift = 0.75f * radius;  // most of the patch lies ahead of the camera
        const double ge = e + double(f.x / fl * shift), gn = n - double(f.z / fl * shift);
        shared_->use(s, grass_);
        s.bindTexture(land::kUnitLandcover, GL_TEXTURE_2D, landcover_);
        s.bindTexture(land::kUnitMacro, GL_TEXTURE_2D, macro_);
        glUniform4f(grass_.loc("uGrass"), float(std::floor(ge / double(grassSpacing_)) - grassSide_ / 2),
                    float(std::floor(gn / double(grassSpacing_)) - grassSide_ / 2), grassSpacing_, float(grassSide_));
        glUniform4f(grass_.loc("uGrassCam"), float(ge), float(gn), radius, time_);
        glUniform4f(grass_.loc("uRunway"), runwayCentre_[0], runwayCentre_[1], runway_[0], runway_[1]);
        glUniform4f(grass_.loc("uRunwaySize"), runway_[2], runway_[3], wind_[0], wind_[1]);
        s.bindVertexArray(tuftVao_.id());
        const int count = grassSide_ * grassSide_;
        glDrawArraysInstanced(GL_TRIANGLES, 0, tuftVertices_, count);
        ctx.renderer.countDraw(static_cast<long long>(tuftVertices_ / 3) * count);
        ++draws_;
    }
    if (impostorCount_ > 0) {
        shared_->use(s, impostor_);
        setTreeUniforms(impostor_);
        s.bindTexture(land::kUnitMacro, GL_TEXTURE_2D_ARRAY, atlas_.id());
        s.bindTexture(land::kUnitDetail, GL_TEXTURE_2D_ARRAY, atlasNormal_.id());
        s.bindVertexArray(impVao_.id());
        if (a2c_) glEnable(GL_SAMPLE_ALPHA_TO_COVERAGE);
        glDrawArraysInstanced(GL_TRIANGLE_STRIP, 0, 4, impostorCount_);
        if (a2c_) glDisable(GL_SAMPLE_ALPHA_TO_COVERAGE);
        ctx.renderer.countDraw(2LL * impostorCount_);
        ++draws_;
    }
    stats_.submitMs += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

}  // namespace trike::render
