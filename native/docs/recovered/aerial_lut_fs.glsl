uniform vec3 uLutSize;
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
