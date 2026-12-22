// Shared GLSL ES 3.00 chunks.
#include "render/shaders/chunks.h"

namespace trike::render::shaderlib::chunks {

const char* const kHeader = R"GLSL(#version 300 es
precision highp float;
precision highp int;
precision highp sampler2D;
precision highp sampler3D;
precision highp usampler2D;
precision mediump sampler2DArray;
precision highp sampler2DShadow;
)GLSL";

const char* const kFrameUbo = R"GLSL(layout(std140) uniform Frame {
    mat4 uView;
    mat4 uProj;
    mat4 uViewProj;
    vec4 uCamRight;
    vec4 uCamUp;
    vec4 uCamFwd;
    vec4 uSunDir;
    vec4 uDepth;
    vec4 uAtmo;
    vec4 uAP;
    vec4 uPost;
    vec4 uViewport;
    vec4 uGround;
};
const float PI = 3.14159265;
)GLSL";

const char* const kDepth = R"GLSL(// Vertex: replace clip z for the active depth mapping (Outerra log depth; x, y, w untouched).
vec4 finalizeClip(vec4 c) {
#ifdef DEPTH_LOG
    c.z = (log2(max(1e-6, 1.0 + uDepth.y * c.w)) * uDepth.x - 1.0) * c.w;
#endif
    return c;
}
// Fragment variant for large near-camera triangles: gl_FragDepth = logDepthFragment(viewW).
float logDepthFragment(float w) { return log2(max(1e-6, 1.0 + uDepth.y * w)) * uDepth.x * 0.5; }
)GLSL";

const char* const kPostCommon = R"GLSL(// Narkowicz 2016 ACES filmic fit (input pre-exposed, 1.0 -> ~0.8).
vec3 acesFitted(vec3 x) { return clamp((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14), 0.0, 1.0); }
vec3 linearToSrgb(vec3 c) {
    c = clamp(c, 0.0, 1.0);
    return mix(c * 12.92, 1.055 * pow(c, vec3(1.0 / 2.4)) - 0.055, step(vec3(0.0031308), c));
}
// Interleaved gradient noise (Jimenez 2014).
float ign(vec2 p) { return fract(52.9829189 * fract(dot(p, vec2(0.06711056, 0.00583715)))); }
// Scene-pass output: exposed HDR -> render target encoding (HDR float target or tone-mapped sRGB8 target).
vec4 finalizeColor(vec3 exposed, float alpha) {
#ifdef OUTPUT_HDR
    return vec4(min(exposed, vec3(60000.0)), alpha);
#else
    return vec4(acesFitted(exposed), alpha);
#endif
}
)GLSL";

const char* const kAtmoCommon = R"GLSL(uniform sampler2D uTransmittanceLut;
uniform sampler2D uMultiScatLut;
uniform sampler2D uSkyViewLut;
uniform sampler3D uAerialLut;

float toSub(float x, float n) { return 0.5 / n + x * (1.0 - 1.0 / n); }
float raySphereFar(float r, float mu, float R) {
    float d = r * r * (mu * mu - 1.0) + R * R;
    return d < 0.0 ? -1.0 : -r * mu + sqrt(d);
}
float raySphereNear(float r, float mu, float R) {
    float d = r * r * (mu * mu - 1.0) + R * R;
    return d < 0.0 ? -1.0 : -r * mu - sqrt(d);
}
bool rayHitsGround(float r, float mu) { return mu < 0.0 && r * r * (mu * mu - 1.0) + uAtmo.x * uAtmo.x >= 0.0; }

vec2 transmittanceUv(float r, float mu) {
    float Rg = uAtmo.x, Rt = uAtmo.y;
    float H = sqrt(Rt * Rt - Rg * Rg);
    float rho = sqrt(max(r * r - Rg * Rg, 0.0));
    float d = max(0.0, raySphereFar(r, mu, Rt));
    float dmin = Rt - r, dmax = rho + H;
    float xmu = dmax > dmin ? (d - dmin) / (dmax - dmin) : 0.0;
    vec2 n = vec2(textureSize(uTransmittanceLut, 0));
    return vec2(toSub(clamp(xmu, 0.0, 1.0), n.x), toSub(clamp(rho / H, 0.0, 1.0), n.y));
}
vec3 transmittanceToTop(float r, float mu) { return texture(uTransmittanceLut, transmittanceUv(r, mu)).rgb; }
vec3 multiScattering(float r, float muS) {
    vec2 n = vec2(textureSize(uMultiScatLut, 0));
    vec2 uv = vec2(toSub(clamp(0.5 + 0.5 * muS, 0.0, 1.0), n.x),
                   toSub(clamp((r - uAtmo.x) / (uAtmo.y - uAtmo.x), 0.0, 1.0), n.y));
    return texture(uMultiScatLut, uv).rgb;
}
vec2 skyViewUv(vec3 dir, vec3 sunDir, float r) {
    float Rg = uAtmo.x;
    float vHorizon = sqrt(max(r * r - Rg * Rg, 0.0));
    float beta = acos(clamp(vHorizon / r, -1.0, 1.0));
    float zh = PI - beta;
    float vz = clamp(dir.y, -1.0, 1.0);
    float zen = acos(vz);
    float v = rayHitsGround(r, vz) ? 0.5 + 0.5 * sqrt(clamp((zen - zh) / beta, 0.0, 1.0))
                                   : 0.5 * (1.0 - sqrt(clamp(1.0 - zen / zh, 0.0, 1.0)));
    float ld = length(dir.xz), ls = length(sunDir.xz);
    float lv = (ld > 1e-5 && ls > 1e-5) ? dot(dir.xz, sunDir.xz) / (ld * ls) : 1.0;
    float u = sqrt(clamp(-lv * 0.5 + 0.5, 0.0, 1.0));
    vec2 n = vec2(textureSize(uSkyViewLut, 0));
    return vec2(toSub(u, n.x), toSub(v, n.y));
}
// Sky luminance per unit solar illuminance seen from the camera along world direction dir.
vec3 skyRadiance(vec3 dir) { return texture(uSkyViewLut, skyViewUv(dir, uSunDir.xyz, uAtmo.z)).rgb; }
// Sun transmittance at camera altitude (0 below the geometric horizon).
vec3 sunTransmittance() {
    float r = uAtmo.z, mu = uSunDir.y;
    return rayHitsGround(r, mu) ? vec3(0.0) : transmittanceToTop(r, mu);
}
// Exposed solar illuminance (multiply by N.L and BRDF).
vec3 sunIlluminance() { return sunTransmittance() * uSunDir.w; }
// Exposed sky and ground irradiance approximation for normal n (one sky-view tap, cosine-lobe centre); see docs/render.md.
vec3 skyIrradiance(vec3 n) {
    vec3 d = normalize(n + vec3(0.0, 1.001, 0.0));
    vec3 e = PI * skyRadiance(d) * (0.5 + 0.5 * n.y) * uSunDir.w;
    // One tap misses the bright, warm horizon and the eye adapts to shade: pull the tint towards neutral.
    e = mix(vec3(dot(e, vec3(0.2126, 0.7152, 0.0722))), e, 0.65);
    return e + uGround.rgb * sunIlluminance() * max(uSunDir.y, 0.0) * (0.5 - 0.5 * n.y);  // bounce off the ground
}
// Aerial perspective for a camera-relative render-frame position p [m]: rgb in-scatter per unit illuminance,
// a = mean transmittance. Froxel volume: screen-aligned xy, depth w = sqrt(dist / maxDist).
vec4 aerialPerspective(vec3 p) {
    if (uAP.z < 0.5) return vec4(0.0, 0.0, 0.0, 1.0);
    float z = dot(p, uCamFwd.xyz);
    if (z <= 1e-3) return vec4(0.0, 0.0, 0.0, 1.0);
    vec2 ndc = vec2(dot(p, uCamRight.xyz) / (z * uCamRight.w), dot(p, uCamUp.xyz) / (z * uCamUp.w));
    float w = sqrt(length(p) * 0.001 / uAP.x);
    vec4 ap = texture(uAerialLut, vec3(clamp(ndc * 0.5 + 0.5, 0.0, 1.0), min(w, 1.0)));
    float f = clamp(w * uAP.y * 2.0, 0.0, 1.0);
    ap.rgb *= f;
    ap.a = mix(1.0, ap.a, f);
    return ap;
}
// Applies aerial perspective to an exposed colour of a surface at camera-relative position p [m].
vec3 applyAerialPerspective(vec3 exposedColor, vec3 p) {
    vec4 ap = aerialPerspective(p);
    return exposedColor * ap.a + ap.rgb * uSunDir.w;
}
)GLSL";

const char* const kAtmoIntegrate = R"GLSL(uniform vec3 uRayleighScat;
uniform vec2 uMie;      // x scattering, y extinction (km^-1)
uniform vec3 uOzoneAbs;
uniform vec4 uHeights;  // x H_rayleigh, y H_mie, z ozone centre, w ozone half width (km)
uniform int uSteps;

struct Medium { vec3 scat; vec3 ext; vec3 ray; float mie; };
Medium sampleMedium(float h) {
    h = max(h, 0.0);
    float dr = exp(-h / uHeights.x), dm = exp(-h / uHeights.y);
    float doz = max(0.0, 1.0 - abs(h - uHeights.z) / uHeights.w);
    Medium m;
    m.ray = uRayleighScat * dr;
    m.mie = uMie.x * dm;
    m.scat = m.ray + vec3(m.mie);
    m.ext = m.ray + vec3(uMie.y * dm) + uOzoneAbs * doz;
    return m;
}
float rayleighPhase(float c) { return 3.0 / (16.0 * PI) * (1.0 + c * c); }
float cornetteShanks(float g, float c) {
    float k = 3.0 / (8.0 * PI) * (1.0 - g * g) / (2.0 + g * g);
    float d = 1.0 + g * g - 2.0 * g * c;
    return k * (1.0 + c * c) / (d * sqrt(d));
}
// Hillaire 2020 eq. 11 with energy-conserving segment integration; quadratic sample distribution.
vec3 integrateScattering(float r, vec3 v, vec3 s, int steps, float tMax, bool clampPlanet, out vec3 trans) {
    float Rg = uAtmo.x, Rt = uAtmo.y;
    r = clamp(r, Rg + 1e-4, Rt - 1e-4);
    bool g = rayHitsGround(r, v.y);
    float tAtm = g ? raySphereNear(r, v.y, Rg) : raySphereFar(r, v.y, Rt);
    float tEnd = clampPlanet ? min(tAtm, tMax) : tMax;
    float cosT = dot(v, s);
    float phR = rayleighPhase(cosT), phM = cornetteShanks(uGround.w, cosT);
    vec3 P0 = vec3(0.0, r, 0.0);
    vec3 L = vec3(0.0), thr = vec3(1.0);
    float n = float(steps);
    for (int k = 0; k < steps; ++k) {
        float a = float(k) / n, b = float(k + 1) / n;
        float t0 = tEnd * a * a, t1 = tEnd * b * b;
        float dt = t1 - t0, t = t0 + 0.3 * dt;
        vec3 P = P0 + v * t;
        float len = length(P);
        float h = max(len, Rg + 1e-4);
        float mus = dot(P / len, s);
        Medium m = sampleMedium(h - Rg);
        vec3 sT = exp(-m.ext * dt);
        float shadow = rayHitsGround(h, mus) ? 0.0 : 1.0;
        vec3 ps = m.ray * phR + vec3(m.mie * phM);
        vec3 S = transmittanceToTop(h, mus) * ps * shadow + multiScattering(h, mus) * m.scat;
        L += thr * (S - S * sT) / max(m.ext, vec3(1e-9));
        thr *= sT;
    }
    trans = thr;
    return L;
}
)GLSL";

const char* const kFullscreenVS = R"GLSL(out vec2 vUv;
void main() {
    vec2 p = vec2(float((gl_VertexID << 1) & 2), float(gl_VertexID & 2));
    vUv = p;
    gl_Position = vec4(p * 2.0 - 1.0, 0.0, 1.0);
}
)GLSL";

}  // namespace trike::render::shaderlib::chunks
