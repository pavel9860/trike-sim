uniform vec4 uParams;        // x = sail panel colour scheme strength, y = external shadow on
uniform vec3 uWingUp;
uniform highp sampler2DShadow uShadowMap;
uniform mat4 uLightVP;
uniform float uShadowBias;
in vec3 vPos;
in vec3 vNrm;
in vec2 vUv;
in vec4 vCol;
in vec4 vMat;
in vec3 vLocal;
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
// Radiance reflected toward the camera along R (sky above the horizon, lit ground below).
vec3 envRadiance(vec3 R) {
    if (R.y >= 0.0) return skyRadiance(R) * uSunDir.w;
    vec3 E = sunIlluminance() * max(uSunDir.y, 0.0) + skyIrradiance(vec3(0.0, 1.0, 0.0));
    return uGround.rgb / PI * E;
}
