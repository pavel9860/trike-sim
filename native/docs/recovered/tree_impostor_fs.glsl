uniform mediump sampler2DArray uImpostor;
in vec3 vPos;
in vec3 vUvL;
in vec3 vRight;
in vec3 vUp;
in vec3 vFwd;
in vec2 vCorner;
in float vVis;
in float vTint;
#ifndef SHADOW_PASS
layout(location = 0) out vec4 oColor;
#endif
void main() {
    vec4 a = texture(uImpostor, vUvL);
    vec2 g = max(abs(dFdx(vUvL.xy)), abs(dFdy(vUvL.xy))) / uTreeLod.y;
    float lod = max(log2(max(g.x, g.y)), 0.0);
    float alpha = a.a * (1.0 + 0.25 * lod);  // keep coverage under minification (Golus 2017)
#ifdef SHADOW_PASS
    if (alpha < 0.5) discard;
#else
    if (uTreeLod.z > 0.5) {
        alpha = clamp((alpha - 0.5) / max(fwidth(alpha), 1e-4) + 0.5, 0.0, 1.0);
    } else if (alpha < 0.5) {
        discard;
    }
    float z = sqrt(max(1.0 - dot(vCorner, vCorner), 0.0));
    vec3 n = normalize(vRight * vCorner.x + vUp * vCorner.y + vFwd * (z + 0.3));
    float ndl = dot(n, uSunDir.xyz);
    float sh = min(vVis, shadowFactor(vPos, n, max(ndl, 0.0)));
    vec3 lit = a.rgb * vTint / PI * (sunIlluminance() * max(ndl * 0.75 + 0.25, 0.0) * sh + skyIrradiance(n));
    oColor = finalizeColor(applyAerialPerspective(lit, vPos), alpha);
#endif
}
