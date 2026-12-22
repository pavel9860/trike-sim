#ifdef SHADOW_PASS
void main() {}
#else
in vec3 vPos;
in vec3 vN;
in vec3 vAlb;
in float vVis;
layout(location = 0) out vec4 oColor;
void main() {
    vec3 n = normalize(vN);
    float ndl = dot(n, uSunDir.xyz);
    float wrap = max(ndl * 0.75 + 0.25, 0.0);  // foliage translucency / wrap lighting [low]
    float sh = min(vVis, shadowFactor(vPos, n, max(ndl, 0.0)));
    vec3 lit = vAlb / PI * (sunIlluminance() * wrap * sh + skyIrradiance(n));
    oColor = finalizeColor(applyAerialPerspective(lit, vPos), 1.0);
}
#endif
