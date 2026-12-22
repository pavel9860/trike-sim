uniform sampler2D uFont;
uniform float uFontMax;
uniform float u3D;
uniform vec3 uNormal;
uniform float uEmissive;
in vec2 vL;
in vec2 vUv;
in vec3 vPos;
flat in vec4 vP;
flat in vec4 vE;
flat in vec4 vCol;
layout(location = 0) out vec4 oColor;
float sdf() {
    int t = int(vP.x + 0.5);
    if (t == 0) return (texture(uFont, vUv).r * uFontMax - vP.y) * vP.z;
    if (t == 1) {
        vec2 q = abs(vL) - (vE.xy - vP.y);
        float d = length(max(q, 0.0)) + min(max(q.x, q.y), 0.0) - vP.y;
        return vP.z > 0.0 ? abs(d + 0.5 * vP.z) - 0.5 * vP.z : d;
    }
    if (t == 2) {
        float len = vP.y;
        float x = clamp(vL.x + 0.5 * len, 0.0, len);
        float w = mix(vP.z, vP.w, x / max(len, 1e-6));
        return length(vec2(vL.x + 0.5 * len - x, vL.y)) - w;
    }
    if (t == 3) {
        float r = length(vL);
        float phi = atan(vL.x, vL.y);
        float dphi = abs(mod(phi - vE.x + PI, 2.0 * PI) - PI);
        return max(abs(r - vP.y) - vP.z, (dphi - vE.y) * r);
    }
    if (t == 4) {
        float d = length(vL) - vP.y;
        return vP.z > 0.0 ? abs(d + 0.5 * vP.z) - 0.5 * vP.z : d;
    }
    const float k = 1.7320508;
    vec2 p = vL / vP.y;
    p.x = abs(p.x) - 1.0;
    p.y = p.y + 1.0 / k;
    if (p.x + k * p.y > 0.0) p = vec2(p.x - k * p.y, -k * p.x - p.y) / 2.0;
    p.x -= clamp(p.x, -2.0, 0.0);
    return -length(p) * sign(p.y) * vP.y;
}
vec3 srgbToLinear(vec3 c) { return mix(c / 12.92, pow((c + 0.055) / 1.055, vec3(2.4)), step(vec3(0.04045), c)); }
void main() {
    float d = sdf();
    float aa = max(length(vec2(dFdx(d), dFdy(d))), 1e-6);
    float a = clamp(0.5 - d / aa, 0.0, 1.0) * vCol.a;
    if (a < 0.002) discard;
    vec3 c = vCol.rgb;
    if (u3D > 0.5) {
        vec3 n = normalize(uNormal);
        vec3 E = sunIlluminance() * max(dot(n, uSunDir.xyz), 0.0) * sceneShadow(vPos) + skyIrradiance(n);
        c = finalizeColor(srgbToLinear(c) * (E / PI + uEmissive * uSunDir.w), 1.0).rgb;
    }
    oColor = vec4(c * a, a);
}
