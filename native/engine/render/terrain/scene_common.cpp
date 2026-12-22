#include "render/terrain/scene_common.h"

namespace trike::render {

SceneQuality SceneQuality::preset(Quality q) {
    SceneQuality s;
    s.tier = q;
    s.shadowTaps = 1;     // one hardware-filtered tap (2x2 PCF); High uses four
    s.impostorFrames = 7;
    if (q == Quality::Low) {
        s.shadowSize = 1024;
        s.shadowRadius = 70.0f;
        s.treeMeshDist = 55.0f;
        s.treeThinDist = 750.0f;
        s.treeFarDist = 2800.0f;
        s.extraTrees = 1.5f;
        s.maxImpostors = 24000;
        s.impostorFrames = 6;
        s.detailSize = 256;
        s.anisotropy = 1.0f;
        s.grass = false;
    } else if (q == Quality::High) {
        s.shadowSize = 2048;
        s.shadowRadius = 160.0f;
        s.shadowTaps = 4;
        s.impostorFrames = 8;
        s.treeMeshDist = 160.0f;
        s.treeThinDist = 2400.0f;
        s.treeFarDist = 6500.0f;
        s.extraTrees = 3.5f;
        s.maxImpostors = 65000;
        s.impostorPx = 80;
        s.anisotropy = 8.0f;
    }
    return s;
}

namespace land {
namespace {

const char* const kCommon = R"GLSL(
uniform highp usampler2D uHeightTex;
uniform highp sampler2D uOuterHeightTex;
uniform highp sampler2D uSunVisTex;
uniform sampler2D uNoise;
uniform vec4 uDomain;   // x pad, y play cells, z outer stride, w outer size - 1
uniform vec4 uHScale;   // x hMin, y hScale, z dx [m], w 1/dx
uniform vec4 uCamDom;   // floor(camU), floor(camV), fract(camU), fract(camV)
uniform float uCamH;    // camera altitude MSL [m]
float innerH(ivec2 t) { return uHScale.x + float(texelFetch(uHeightTex, t, 0).r) * uHScale.y; }
float outerH(ivec2 t) { return texelFetch(uOuterHeightTex, t, 0).r; }
bool insidePlay(vec2 p) {
    vec2 q = p - uDomain.x;
    return q.x >= 0.0 && q.y >= 0.0 && q.x <= uDomain.y && q.y <= uDomain.y;
}
float innerBilinear(vec2 q) {
    vec2 f0 = floor(q);
    vec2 f = q - f0;
    ivec2 i = ivec2(f0);
    ivec2 i1 = min(i + 1, ivec2(int(uDomain.y)));
    float h00 = innerH(i), h10 = innerH(ivec2(i1.x, i.y)), h01 = innerH(ivec2(i.x, i1.y)), h11 = innerH(i1);
    return (h00 * (1.0 - f.x) + h10 * f.x) * (1.0 - f.y) + (h01 * (1.0 - f.x) + h11 * f.x) * f.y;
}
float outerBilinear(vec2 p) {
    vec2 o = clamp(p / uDomain.z, vec2(0.0), vec2(uDomain.w));
    vec2 f0 = floor(o);
    vec2 f = o - f0;
    ivec2 i = ivec2(f0);
    ivec2 i1 = min(i + 1, ivec2(int(uDomain.w)));
    float h00 = outerH(i), h10 = outerH(ivec2(i1.x, i.y)), h01 = outerH(ivec2(i.x, i1.y)), h11 = outerH(i1);
    return (h00 * (1.0 - f.x) + h10 * f.x) * (1.0 - f.y) + (h01 * (1.0 - f.x) + h11 * f.x) * f.y;
}
// Bilinear height at domain texel coordinates (same arithmetic as TerrainData::height on the CPU).
float heightAt(vec2 p) {
    vec2 q = p - uDomain.x;
    if (q.x >= 0.0 && q.y >= 0.0 && q.x <= uDomain.y && q.y <= uDomain.y) return innerBilinear(q);
    float h = outerBilinear(p);
    vec2 c = clamp(q, vec2(0.0), vec2(uDomain.y));
    vec2 a = abs(q - c);
    float d = max(a.x, a.y), band = 2.0 * uDomain.z;
    if (d < band) h += (innerBilinear(c) - outerBilinear(c + uDomain.x)) * (1.0 - d / band);
    return h;
}
vec3 domainToRel(vec2 p, float h) {
    return vec3(((p.x - uCamDom.x) - uCamDom.z) * uHScale.z, h - uCamH, -((p.y - uCamDom.y) - uCamDom.w) * uHScale.z);
}
vec2 relToDomain(vec3 r) {
    return vec2(uCamDom.x + (uCamDom.z + r.x * uHScale.w), uCamDom.y + (uCamDom.w - r.z * uHScale.w));
}
vec2 playUv(vec2 p) { return (p - uDomain.x + 0.5) / (uDomain.y + 1.0); }
float sunVisibility(vec2 p) { return insidePlay(p) ? textureLod(uSunVisTex, playUv(p), 0.0).r : 1.0; }
// Low-frequency displacement of landcover lookups [texels] so field and forest borders are not a 20 m staircase.
vec2 coverWarp(vec2 p) {
    vec2 m = p * uHScale.z;
    vec2 a = textureLod(uNoise, m / 610.0, 0.0).rg - 0.5;
    vec2 b = textureLod(uNoise, m / 173.0, 0.0).ba - 0.5;
    return a * 0.9 + b * 0.3;  // the terrain shader repeats this from its own noise taps
}
uniform highp sampler2DShadow uShadowMap;
uniform highp mat4 uShadowMatrix;
uniform vec4 uShadowParams;  // x = 1/size, y = normal offset [m], z = active, w = PCF taps
float shadowFactor(vec3 p, vec3 n, float ndl) {
    if (uShadowParams.z < 0.5) return 1.0;
    vec4 s = uShadowMatrix * vec4(p + n * (uShadowParams.y * (1.0 - 0.5 * ndl)), 1.0);
    vec2 e = abs(s.xy * 2.0 - 1.0);
    float fade = clamp((max(e.x, e.y) - 0.8) * 5.0, 0.0, 1.0);
    if (fade >= 1.0 || s.z >= 1.0) return 1.0;
    float v;
    if (uShadowParams.w > 1.5) {
        float o = 0.75 * uShadowParams.x;
        v = 0.25 * (texture(uShadowMap, vec3(s.xy + vec2(-o, -o), s.z)) + texture(uShadowMap, vec3(s.xy + vec2(o, -o), s.z)) +
                    texture(uShadowMap, vec3(s.xy + vec2(-o, o), s.z)) + texture(uShadowMap, vec3(s.xy + vec2(o, o), s.z)));
    } else {
        v = texture(uShadowMap, s.xyz);
    }
    return mix(v, 1.0, fade);
}
// Sun and sky light on an opaque Lambert surface, with aerial perspective and output encoding.
vec4 shadeSurface(vec3 albedo, vec3 p, vec3 n, float diffuse, float sh, float occlusion) {
    vec3 lit = albedo / PI * (sunIlluminance() * diffuse * sh + skyIrradiance(n) * occlusion);
    return finalizeColor(applyAerialPerspective(lit, p), 1.0);
}
// Foliage: wrap lighting plus back-light translucency (leaves transmit yellow-green).
vec4 shadeFoliage(vec3 albedo, vec3 p, vec3 n, float sh, float occlusion) {
    float ndl = dot(n, uSunDir.xyz);
    float wrap = max(ndl * 0.7 + 0.3, 0.0);
    float back = pow(max(dot(normalize(p), uSunDir.xyz), 0.0), 4.0);
    vec3 sun = sunIlluminance() * sh;
    // Light scattered between the leaves keeps the shaded side from going black (ground bounce is in skyIrradiance).
    vec3 ambient = skyIrradiance(n) * (0.55 + 0.75 * occlusion);
    vec3 lit = albedo / PI * (sun * (wrap + back * vec3(0.5, 0.7, 0.2) * occlusion) + ambient);
    return finalizeColor(applyAerialPerspective(lit, p), 1.0);
}
)GLSL";

const char* const kNoHook = "float sceneShadow(vec3 p) { return 1.0; }\n";

}  // namespace

bool Shared::build(gl::Program& p, const char* name, const char* vs, const char* fs, const char* defines,
                   std::string* log) const {
    const std::string common = std::string(kCommon) + (hook ? hook->glsl() : kNoHook);
    const std::string v = common + vs, f = common + fs;
    std::string d = defines;
    if (logDepth) d += "#define FRAG_DEPTH 1\n";
    if (!shaderlib::buildProgram(p, name, v.c_str(), f.c_str(), d.c_str(), log)) return false;
    p.sampler("uHeightTex", kUnitHeight);
    p.sampler("uOuterHeightTex", kUnitOuterHeight);
    p.sampler("uSunVisTex", kUnitSunVis);
    p.sampler("uNoise", kUnitNoise);
    p.sampler("uShadowMap", kUnitShadow);
    if (hook) hook->setup(p);
    return true;
}

void Shared::use(gl::StateCache& s, gl::Program& p) const {
    s.useProgram(p.id());
    glUniform4fv(p.loc("uDomain"), 1, domain);
    glUniform4fv(p.loc("uHScale"), 1, hScale);
    glUniform4fv(p.loc("uCamDom"), 1, camDom);
    glUniform1f(p.loc("uCamH"), camH);
    glUniformMatrix4fv(p.loc("uShadowMatrix"), 1, GL_FALSE, shadowMatrix.m);
    glUniform4fv(p.loc("uShadowParams"), 1, shadowParams);
    s.bindTexture(kUnitHeight, GL_TEXTURE_2D, height);
    s.bindTexture(kUnitOuterHeight, GL_TEXTURE_2D, outerHeight);
    s.bindTexture(kUnitSunVis, GL_TEXTURE_2D, sunVis);
    s.bindTexture(kUnitNoise, GL_TEXTURE_2D, noise);
    s.bindTexture(kUnitShadow, GL_TEXTURE_2D, shadow);
    if (hook) hook->apply(s, p);
}

}  // namespace land
}  // namespace trike::render
