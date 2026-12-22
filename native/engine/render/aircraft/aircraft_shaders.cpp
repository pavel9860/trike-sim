#include "render/aircraft/aircraft_shaders.h"

namespace trike::render::aircraft::shaders {

const char* const kVS = R"GLSL(
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec4 aNrm;
layout(location = 2) in vec2 aUv;
layout(location = 3) in vec4 aCol;
layout(location = 4) in vec4 aMat;  // roughness, metalness, kind / 255, wing weight
#ifdef INSTANCED
layout(location = 5) in mat4 iModel;    // camera-relative
layout(location = 9) in float iVariant;  // paint scheme 0..2
flat out float vVariant;
#elif defined(SKINNED)
uniform mat4 uBones[7];  // camera-relative; aUv.x = bone + blend towards the next one
#else
uniform mat4 uModelA;
uniform mat4 uModelB;
#endif
out vec3 vPos;
out vec3 vNrm;
out vec2 vUv;
out vec4 vCol;
out vec4 vMat;
out vec3 vLocal;
void main() {
#ifdef INSTANCED
    vPos = (iModel * vec4(aPos, 1.0)).xyz;
    vNrm = mat3(iModel) * aNrm.xyz;
    vVariant = iVariant;
#elif defined(SKINNED)
    int bone = int(aUv.x);
    float t = aUv.x - float(bone);
    vec4 p = vec4(aPos, 1.0);
    vPos = mix((uBones[bone] * p).xyz, (uBones[bone + 1] * p).xyz, t);
    vNrm = mix(mat3(uBones[bone]) * aNrm.xyz, mat3(uBones[bone + 1]) * aNrm.xyz, t);
#else
    float w = aMat.w;
    vec3 pA = (uModelA * vec4(aPos, 1.0)).xyz, pB = (uModelB * vec4(aPos, 1.0)).xyz;
    vPos = mix(pA, pB, w);
    vNrm = mix(mat3(uModelA) * aNrm.xyz, mat3(uModelB) * aNrm.xyz, w);
#endif
    vUv = aUv;
    vCol = aCol;
    vMat = aMat;
    vLocal = aPos;
    gl_Position = finalizeClip(uViewProj * vec4(vPos, 1.0));
}
)GLSL";

const char* const kTrikeShadow = R"GLSL(
uniform vec3 uTsWing[6];
uniform vec3 uTsBodyC;
uniform mat3 uTsBodyInv;
uniform vec4 uTsParams;   // x = enabled, y = sail transmission, z = carriage minimum
float tsTri(vec3 o, vec3 d, vec3 a, vec3 b, vec3 c) {
    vec3 e1 = b - a, e2 = c - a, pv = cross(d, e2);
    float det = dot(e1, pv);
    if (abs(det) < 1e-8) return 0.0;
    float inv = 1.0 / det;
    vec3 tv = o - a;
    float u = dot(tv, pv) * inv;
    if (u < 0.0 || u > 1.0) return 0.0;
    vec3 qv = cross(tv, e1);
    float v = dot(d, qv) * inv;
    if (v < 0.0 || u + v > 1.0) return 0.0;
    return dot(e2, qv) * inv > 0.05 ? 1.0 : 0.0;
}
// Direct-sun visibility of a camera-relative point p behind the trike wing planform and carriage ellipsoid.
float trikeShadow(vec3 p) {
    if (uTsParams.x < 0.5 || uSunDir.y <= 0.0) return 1.0;
    vec3 d = uSunDir.xyz;
    float w = max(max(tsTri(p, d, uTsWing[0], uTsWing[1], uTsWing[2]), tsTri(p, d, uTsWing[0], uTsWing[2], uTsWing[3])),
                  max(tsTri(p, d, uTsWing[0], uTsWing[3], uTsWing[4]), tsTri(p, d, uTsWing[0], uTsWing[4], uTsWing[5])));
    float s = mix(1.0, uTsParams.y, w);
    if (uTsParams.z >= 1.0) return s;
    vec3 q = uTsBodyInv * (p - uTsBodyC), e = uTsBodyInv * d;
    float t = -dot(q, e) / max(dot(e, e), 1e-8);
    if (t > 0.0) s *= mix(uTsParams.z, 1.0, smoothstep(0.7, 1.05, length(q + e * t)));
    return s;
}
)GLSL";

const char* const kCommonFS = R"GLSL(
uniform vec4 uParams;        // x = sail panel colour scheme strength, y = external shadow on
uniform float uAlpha;
uniform highp sampler2DShadow uShadowMap;
uniform mat4 uLightVP;
uniform float uShadowBias;
in vec3 vPos;
in vec3 vNrm;
in vec2 vUv;
in vec4 vCol;
in vec4 vMat;
in vec3 vLocal;
#ifdef INSTANCED
flat in float vVariant;
#endif
vec3 srgbToLinear(vec3 c) { return mix(c / 12.92, pow((c + 0.055) / 1.055, vec3(2.4)), step(vec3(0.04045), c)); }
float dGgx(float NoH, float a) { float a2 = a * a; float d = NoH * NoH * (a2 - 1.0) + 1.0; return a2 / (PI * d * d); }
// Smith-Schlick visibility G / (4 NoL NoV) with k = a / 2 (Karis 2013).
float vSmith(float NoV, float NoL, float a) { float k = 0.5 * a; return 0.25 / ((NoV * (1.0 - k) + k) * (NoL * (1.0 - k) + k)); }
vec3 envBrdfApprox(vec3 F0, float rough, float NoV) {
    const vec4 c0 = vec4(-1.0, -0.0275, -0.572, 0.022);
    const vec4 c1 = vec4(1.0, 0.0425, 1.04, -0.04);
    vec4 r = rough * c0 + c1;
    float a004 = min(r.x * r.x, exp2(-9.28 * NoV)) * r.x + r.y;
    vec2 AB = vec2(-1.04, 1.04) * a004 + r.zw;
    return F0 * AB.x + AB.y;
}
float extShadow(vec3 p) {
    if (uParams.y < 0.5) return 1.0;
    vec4 c = uLightVP * vec4(p, 1.0);
    vec3 s = c.xyz / c.w * 0.5 + 0.5;
    if (any(lessThan(s, vec3(0.0))) || any(greaterThan(s, vec3(1.0)))) return 1.0;
    return texture(uShadowMap, vec3(s.xy, s.z - uShadowBias));
}
float lineAA(float d, float w) { float f = fwidth(d) + 1e-6; return 1.0 - smoothstep(w, w + f, d); }
float edgeAA(float e, float x) { float f = fwidth(x) + 1e-6; return smoothstep(e - f, e + f, x); }
// Radiance reflected toward the camera along R (sky above the horizon, lit ground below).
vec3 envRadiance(vec3 R) {
    if (R.y >= 0.0) return skyRadiance(R) * uSunDir.w;
    vec3 E = sunIlluminance() * max(uSunDir.y, 0.0) + skyIrradiance(vec3(0.0, 1.0, 0.0));
    return uGround.rgb / PI * E;
}
)GLSL";

const char* const kSurfaceFS = R"GLSL(
layout(location = 0) out vec4 oColor;
void main() {
    vec3 albedo = srgbToLinear(vCol.rgb);
    float rough = max(vMat.x, 0.05), metal = vMat.y;
    int kind = int(vMat.z * 255.0 + 0.5);
    vec3 N = normalize(vNrm);
    vec3 V = normalize(-vPos);
    vec3 L = uSunDir.xyz;
    float sail = 0.0;
    if (kind == 1) {
        sail = 1.0;
        float s = abs(vUv.x), xi = abs(vUv.y);
        bool upper = vUv.y > 0.0;
        vec3 navy = srgbToLinear(vec3(0.07, 0.15, 0.40));
        vec3 red = srgbToLinear(vec3(0.76, 0.09, 0.08));
        // Panel layout: dark leading-edge pocket, a swept colour band and coloured tips; mirrored underneath with
        // a broad chevron that reads from the ground.
        float le = 1.0 - edgeAA(upper ? 0.11 : 0.09, xi);
        float band = edgeAA(0.30 + 0.34 * s, xi) * (1.0 - edgeAA(0.50 + 0.34 * s, xi));
        float pin = edgeAA(0.53 + 0.34 * s, xi) * (1.0 - edgeAA(0.57 + 0.34 * s, xi));
        float tip = edgeAA(0.80, s);
        float k = uParams.x;
        albedo = mix(albedo, red, band * (upper ? 0.0 : 1.0) * k);
        albedo = mix(albedo, navy, pin * (upper ? 0.0 : 1.0) * k);
        albedo = mix(albedo, red, pin * (upper ? 1.0 : 0.0) * k);
        albedo = mix(albedo, navy, band * (upper ? 1.0 : 0.0) * k);
        albedo = mix(albedo, red, tip * k);
        albedo = mix(albedo, navy, le * k);
        float d = abs(fract(s * 10.0 + 0.5) - 0.5) * 0.1;                             // batten pockets
        float batt = lineAA(d, 0.0022) * edgeAA(0.07, xi) * (1.0 - edgeAA(0.94, xi)) * step(0.02, s);
        albedo *= 1.0 - (upper ? 0.22 : 0.14) * batt;
        float seam = lineAA(abs(fract(s * 10.0) - 0.5) * 0.1, 0.0008) * edgeAA(0.11, xi);  // cloth seams
        albedo *= 1.0 - 0.08 * seam;
        albedo *= 1.0 - 0.30 * lineAA(s, 0.004);                                       // keel pocket
    }
#ifdef INSTANCED
    // Other owners, other colours: rotate the hue of the paint (greys stay grey).
    if (vVariant > 1.5) albedo = albedo.gbr;
    else if (vVariant > 0.5) albedo = albedo.brg;
#endif
    float ts = trikeShadow(vPos);
    float sh = cloudShadow(vPos) * ts * extShadow(vPos);
    vec3 Esun = sunIlluminance() * sh;
    float NoL = max(dot(N, L), 0.0), NoV = max(dot(N, V), 1e-3);
    vec3 H = normalize(L + V);
    float NoH = max(dot(N, H), 0.0), VoH = max(dot(V, H), 0.0);
    float a = max(rough * rough, 0.02);
    vec3 F0 = mix(vec3(0.04), albedo, metal);
    vec3 F = F0 + (1.0 - F0) * pow(1.0 - VoH, 5.0);
    vec3 diff = albedo * (1.0 - metal) / PI;
    vec3 col = (diff * (1.0 - F) + F * min(dGgx(NoH, a) * vSmith(NoV, NoL, a), 60.0)) * Esun * NoL;
    col += diff * skyIrradiance(N);
    if (kind == 3) {
        // Cloth and soft leather: light wraps round the form (no black side), grazing fibres catch it.
        float wrap = clamp((dot(N, L) + 0.55) / 1.55, 0.0, 1.0) - NoL * 0.65;
        float rim = 1.0 - NoV;
        col += diff * wrap * Esun;
        // Under the wing the sail itself is a broad soft lamp: fill from above, also in its shade.
        col += diff * sunIlluminance() * max(uSunDir.y, 0.0) * cloudShadow(vPos) * (0.10 + 0.06 * N.y);
        col += (albedo * 0.6 + 0.012) * rim * rim * rim * (skyIrradiance(N) + Esun * 0.08);
    }
    // Light bounced off the ground onto downward faces.
    col += diff * uGround.rgb * sunIlluminance() * max(uSunDir.y, 0.0) * max(0.0, -N.y) * 0.6;
    vec3 R = reflect(-V, N);
    vec3 spec = envRadiance(R) * envBrdfApprox(F0, rough, NoV) * (kind == 2 || kind == 3 ? 0.25 : 1.0);
    // Drawn aluminium mirrors a dark ground, a bright horizon and the sky: the bands are what reads as metal.
    float band = exp(-28.0 * (R.y - 0.06) * (R.y - 0.06));
    spec *= mix(1.0, 0.45 + 0.75 * smoothstep(-0.25, 0.45, R.y) + 0.9 * band, metal);
    col += spec;
    // A soft lamp just above the eye: a highlight line along every tube that faces the camera.
    if (metal > 0.5) {
        float glint = pow(max(dot(N, normalize(V + vec3(0.0, 0.8, 0.0))), 0.0), 24.0);
        float core = pow(NoV, 24.0);  // bright along the middle, dark towards the silhouette: reads as round
        col = col * (0.40 + 0.75 * NoV * NoV) +
              F0 * skyIrradiance(vec3(0.0, 1.0, 0.0)) * (glint * 0.8 + core * 0.30);
    }
    if (sail > 0.5) {
        float back = max(dot(-N, L), 0.0);               // sun on the other side of the cloth [low] 0.3 transmission
        col += albedo * 0.3 * back * sunIlluminance() * cloudShadow(vPos) * extShadow(vPos) / PI;
    }
    if (kind == 4) col = col * 0.6 + envRadiance(reflect(-V, N)) * 0.10;   // visor
    float alpha = uAlpha;
    if (kind == 5) {  // tinted windscreen: mostly clear, reflective at grazing angles
        float fr = 0.04 + 0.96 * pow(1.0 - min(abs(dot(N, V)), 1.0), 5.0);
        alpha = clamp(0.10 + fr, 0.0, 0.75);
    }
    vec4 c = finalizeColor(applyAerialPerspective(col, vPos), 1.0);
    oColor = vec4(c.rgb * alpha, alpha);
#ifdef DEPTH_LOG
    gl_FragDepth = logDepthFragment(dot(vPos, uCamFwd.xyz));
#endif
}
)GLSL";

const char* const kDiscFS = R"GLSL(
uniform vec2 uDisc;   // x = opacity, y = propeller radius [m]
uniform vec3 uHub;    // hub in mesh coordinates
layout(location = 0) out vec4 oColor;
void main() {
    float r = length(vLocal.yz - uHub.yz) / uDisc.y;
    // Three blurred blades are uniform in angle; radius profile follows the blade chord, with the painted tips.
    float a = uDisc.x * smoothstep(0.08, 0.18, r) * (1.0 - smoothstep(0.985, 1.0, r)) * (1.25 - 0.6 * r);
    float tip = smoothstep(0.90, 0.92, r) * (1.0 - smoothstep(0.985, 1.0, r));
    a = max(a, uDisc.x * tip * 0.75);
    if (a < 0.003) discard;
    vec3 n = normalize(vNrm);
    vec3 V = normalize(-vPos);
    vec3 albedo = mix(vec3(0.06), vec3(0.30, 0.24, 0.04), tip);
    vec3 col = albedo / PI * (sunIlluminance() * cloudShadow(vPos) * abs(dot(n, uSunDir.xyz)) + skyIrradiance(n))
             + envRadiance(reflect(-V, n)) * 0.05;
    vec4 c = finalizeColor(applyAerialPerspective(col, vPos), 1.0);
    oColor = vec4(c.rgb * a, a);
}
)GLSL";

const char* const kShadowVS = R"GLSL(
layout(location = 0) in vec3 aPos;
layout(location = 4) in vec4 aMat;
uniform mat4 uLightVP;
#ifdef INSTANCED
layout(location = 5) in mat4 iModel;
#else
uniform mat4 uModelA;
uniform mat4 uModelB;
#endif
void main() {
#ifdef INSTANCED
    vec3 p = (iModel * vec4(aPos, 1.0)).xyz;
#else
    vec3 p = mix((uModelA * vec4(aPos, 1.0)).xyz, (uModelB * vec4(aPos, 1.0)).xyz, aMat.w);
#endif
    gl_Position = uLightVP * vec4(p, 1.0);
}
)GLSL";

const char* const kShadowFS = R"GLSL(
void main() {}
)GLSL";

}  // namespace trike::render::aircraft::shaders
