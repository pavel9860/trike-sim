#ifdef SHADOW_PASS
void main() {}
#else
uniform highp usampler2D uLandcover;
uniform sampler2D uNormalTex;
uniform sampler2D uOuterNormalTex;
uniform sampler2D uMacroTex;
uniform sampler2D uOuterAlbedoTex;
uniform mediump sampler2DArray uDetail;
uniform vec4 uDetailParams;  // x = 1 / tile [1/m], y = fade start [m], z = 1 / fade length, w = unused
const int kLayer[10] = int[10](2, 4, 0, 1, 2, 7, 5, 3, 7, 6);
in vec3 vPos;
in vec2 vUv;
layout(location = 0) out vec4 oColor;
vec3 decodeNormal(vec2 ne) { return vec3(ne.y, sqrt(max(1.0 - dot(ne, ne), 0.0)), -ne.x); }
void main() {
    vec2 q = vUv - uDomain.x;
    bool inside = insidePlay(vUv);
    vec2 tuv = playUv(vUv);
    vec2 ouv = (vUv / uDomain.z + 0.5) / (uDomain.w + 1.0);
    vec2 wuv = vUv * (uHScale.z * uDetailParams.x);
    vec2 tdx = dFdx(tuv), tdy = dFdy(tuv), odx = dFdx(ouv), ody = dFdy(ouv), wdx = dFdx(wuv), wdy = dFdy(wuv);
    vec3 n, albedo;
    float vis = 1.0;
    if (inside) {
        n = decodeNormal(textureGrad(uNormalTex, tuv, tdx, tdy).rg);
        albedo = textureGrad(uMacroTex, tuv, tdx, tdy).rgb;
        vis = textureGrad(uSunVisTex, tuv, tdx, tdy).r;
    } else {
        n = decodeNormal(textureGrad(uOuterNormalTex, ouv, odx, ody).rg);
        albedo = textureGrad(uOuterAlbedoTex, ouv, odx, ody).rgb;
    }
    n = normalize(n);
    float dist = length(vPos);
    float dw = inside ? 1.0 - clamp((dist - uDetailParams.y) * uDetailParams.z, 0.0, 1.0) : 0.0;
    if (dw > 0.0) {
        ivec2 i0 = ivec2(floor(q));
        vec2 f = q - floor(q);
        int nmax = int(uDomain.y);
        uint c00 = texelFetch(uLandcover, clamp(i0, ivec2(0), ivec2(nmax)), 0).r;
        uint c10 = texelFetch(uLandcover, clamp(i0 + ivec2(1, 0), ivec2(0), ivec2(nmax)), 0).r;
        uint c01 = texelFetch(uLandcover, clamp(i0 + ivec2(0, 1), ivec2(0), ivec2(nmax)), 0).r;
        uint c11 = texelFetch(uLandcover, clamp(i0 + ivec2(1, 1), ivec2(0), ivec2(nmax)), 0).r;
        vec4 d;
        if (c00 == c10 && c00 == c01 && c00 == c11) {
            d = textureGrad(uDetail, vec3(wuv, float(kLayer[min(int(c00), 9)])), wdx, wdy);
        } else {
            vec4 d0 = textureGrad(uDetail, vec3(wuv, float(kLayer[min(int(c00), 9)])), wdx, wdy);
            vec4 d1 = textureGrad(uDetail, vec3(wuv, float(kLayer[min(int(c10), 9)])), wdx, wdy);
            vec4 d2 = textureGrad(uDetail, vec3(wuv, float(kLayer[min(int(c01), 9)])), wdx, wdy);
            vec4 d3 = textureGrad(uDetail, vec3(wuv, float(kLayer[min(int(c11), 9)])), wdx, wdy);
            vec4 w = vec4((1.0 - f.x) * (1.0 - f.y), f.x * (1.0 - f.y), (1.0 - f.x) * f.y, f.x * f.y);
            vec4 hw = w + 0.6 * vec4(d0.a, d1.a, d2.a, d3.a);
            float mx = max(max(hw.x, hw.y), max(hw.z, hw.w));
            hw = max(hw - (mx - 0.25), 0.0);
            hw /= max(hw.x + hw.y + hw.z + hw.w, 1e-4);
            d = d0 * hw.x + d1 * hw.y + d2 * hw.z + d3 * hw.w;
        }
        albedo *= mix(vec3(1.0), 2.0 * d.rgb, dw);
        float rk = smoothstep(0.87, 0.72, n.y) * dw;
        if (rk > 0.0) {
            vec2 px = vec2(vUv.y * uHScale.z, vPos.y + uCamH) * uDetailParams.x;
            vec2 pz = vec2(vUv.x * uHScale.z, vPos.y + uCamH) * uDetailParams.x;
            vec3 r1 = textureGrad(uDetail, vec3(px, 3.0), dFdx(px), dFdy(px)).rgb;
            vec3 r2 = textureGrad(uDetail, vec3(pz, 3.0), dFdx(pz), dFdy(pz)).rgb;
            float bx = n.x * n.x, bz = n.z * n.z;
            vec3 rock = vec3(0.27, 0.25, 0.22) * 2.0 * (r1 * bx + r2 * bz) / max(bx + bz, 1e-4);
            albedo = mix(albedo, rock, rk);
        }
    }
    float ndl = dot(n, uSunDir.xyz);
    float sh = min(vis, shadowFactor(vPos, n, max(ndl, 0.0)));
    vec3 lit = albedo / PI * (sunIlluminance() * max(ndl, 0.0) * sh + skyIrradiance(n));
    oColor = finalizeColor(applyAerialPerspective(lit, vPos), 1.0);
#ifdef FRAG_DEPTH
    gl_FragDepth = logDepthFragment(dot(vPos, uCamFwd.xyz));
#endif
}
#endif
