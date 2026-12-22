uniform vec2 uLutSize;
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
