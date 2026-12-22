// Sky draw and LUT shaders (Hillaire 2020 sky-view and aerial-perspective parameterisation).
#include "render/shaders/builtin.h"

namespace trike::render::shaders {

const char* const kSkyVS = R"GLSL(out vec3 vDir;
void main() {
    vec2 p = vec2(float((gl_VertexID << 1) & 2), float(gl_VertexID & 2)) * 2.0 - 1.0;
    vDir = uCamFwd.xyz + p.x * uCamRight.w * uCamRight.xyz + p.y * uCamUp.w * uCamUp.xyz;
#ifdef DEPTH_REVERSED
    gl_Position = vec4(p, 0.0, 1.0);
#else
    gl_Position = vec4(p, 1.0, 1.0);
#endif
}
)GLSL";

const char* const kSkyFS = R"GLSL(in vec3 vDir;
layout(location = 0) out vec4 oColor;
void main() {
    vec3 dir = normalize(vDir);
    float r = uAtmo.z, Rg = uAtmo.x;
    vec3 L = skyRadiance(dir);
    float mu = dir.y;
    if (rayHitsGround(r, mu)) {
        float t = raySphereNear(r, mu, Rg);
        vec3 n = normalize(vec3(0.0, r, 0.0) + dir * t);
        float mus = dot(n, uSunDir.xyz);
        vec3 tview = transmittanceToTop(Rg, dot(n, -dir)) / max(transmittanceToTop(r, -mu), vec3(1e-6));
        vec3 tsun = rayHitsGround(Rg, mus) ? vec3(0.0) : transmittanceToTop(Rg, mus);
        L += tview * tsun * max(mus, 0.0) * uGround.xyz / PI;
    } else {
        float c = dot(dir, uSunDir.xyz);
        float cr = cos(uAtmo.w);
        float fw = max(fwidth(c), 1e-7);
        float disk = smoothstep(cr - fw, cr + fw, c);
        L += sunTransmittance() * disk / (PI * uAtmo.w * uAtmo.w);
    }
    oColor = finalizeColor(L * uSunDir.w, 1.0);
}
)GLSL";

const char* const kSkyViewFS = R"GLSL(uniform vec2 uLutSize;
uniform float uLutSunMu;
layout(location = 0) out vec4 oColor;
void main() {
    vec2 unit = (gl_FragCoord.xy / uLutSize - 0.5 / uLutSize) / (1.0 - 1.0 / uLutSize);
    float r = uAtmo.z, Rg = uAtmo.x;
    float vHorizon = sqrt(max(r * r - Rg * Rg, 0.0));
    float beta = acos(clamp(vHorizon / r, -1.0, 1.0));
    float zh = PI - beta;
    float zen;
    if (unit.y < 0.5) {
        float c = 1.0 - 2.0 * unit.y;
        zen = zh * (1.0 - c * c);
    } else {
        float c = 2.0 * unit.y - 1.0;
        zen = zh + beta * c * c;
    }
    float vz = cos(zen);
    float lv = -(unit.x * unit.x * 2.0 - 1.0);
    float st = sqrt(max(1.0 - vz * vz, 0.0));
    vec3 v = vec3(st * sqrt(max(1.0 - lv * lv, 0.0)), vz, st * lv);
    vec3 s = vec3(0.0, uLutSunMu, sqrt(max(1.0 - uLutSunMu * uLutSunMu, 0.0)));
    vec3 T;
    oColor = vec4(integrateScattering(r, v, s, uSteps, 1e9, true, T), 1.0);
}
)GLSL";

const char* const kAerialFS = R"GLSL(uniform vec3 uLutSize;
uniform float uSlice;
layout(location = 0) out vec4 oColor;
void main() {
    vec2 s = gl_FragCoord.xy / uLutSize.xy * 2.0 - 1.0;
    vec3 v = normalize(uCamFwd.xyz + s.x * uCamRight.w * uCamRight.xyz + s.y * uCamUp.w * uCamUp.xyz);
    float w = (uSlice + 0.5) / uLutSize.z;
    vec3 T;
    vec3 L = integrateScattering(uAtmo.z, v, uSunDir.xyz, uSteps, uAP.x * w * w, false, T);
    oColor = vec4(L, dot(T, vec3(1.0 / 3.0)));
}
)GLSL";

}  // namespace trike::render::shaders
