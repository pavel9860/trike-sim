uniform highp usampler2D uHeightTex;
uniform highp sampler2D uOuterHeightTex;
uniform highp sampler2D uSunVisTex;
uniform vec4 uDomain;   // x pad, y play cells, z outer stride, w outer size - 1
uniform vec4 uHScale;   // x hMin, y hScale, z dx [m], w 1/dx
uniform vec4 uCamDom;   // floor(camU), floor(camV), fract(camU), fract(camV)
uniform float uCamH;    // camera altitude MSL [m]
float innerH(ivec2 t) { return uHScale.x + float(texelFetch(uHeightTex, t, 0).r) * uHScale.y; }
float outerH(ivec2 t) { return texelFetch(uOuterHeightTex, t, 0).r; }
bool insidePlay(vec2 p) {
    vec2 q = p - uDomain.x;
    return q.x >= 0.0 && q.y >= 0.0 && q.x <= uDomain.y && q.y <= uDomain.y;
}
// Bilinear height at domain texel coordinates (same arithmetic as TerrainData::height on the CPU).
float heightAt(vec2 p) {
    vec2 q = p - uDomain.x;
    if (q.x >= 0.0 && q.y >= 0.0 && q.x <= uDomain.y && q.y <= uDomain.y) {
        vec2 f0 = floor(q);
        vec2 f = q - f0;
        ivec2 i = ivec2(f0);
        ivec2 i1 = min(i + 1, ivec2(int(uDomain.y)));
        float h00 = innerH(i), h10 = innerH(ivec2(i1.x, i.y)), h01 = innerH(ivec2(i.x, i1.y)), h11 = innerH(i1);
        return (h00 * (1.0 - f.x) + h10 * f.x) * (1.0 - f.y) + (h01 * (1.0 - f.x) + h11 * f.x) * f.y;
    }
    vec2 o = clamp(p / uDomain.z, vec2(0.0), vec2(uDomain.w));
    vec2 f0 = floor(o);
    vec2 f = o - f0;
    ivec2 i = ivec2(f0);
    ivec2 i1 = min(i + 1, ivec2(int(uDomain.w)));
    float h00 = outerH(i), h10 = outerH(ivec2(i1.x, i.y)), h01 = outerH(ivec2(i.x, i1.y)), h11 = outerH(i1);
    return (h00 * (1.0 - f.x) + h10 * f.x) * (1.0 - f.y) + (h01 * (1.0 - f.x) + h11 * f.x) * f.y;
}
vec3 domainToRel(vec2 p, float h) {
    return vec3(((p.x - uCamDom.x) - uCamDom.z) * uHScale.z, h - uCamH, -((p.y - uCamDom.y) - uCamDom.w) * uHScale.z);
}
vec2 relToDomain(vec3 r) {
    return vec2(uCamDom.x + (uCamDom.z + r.x * uHScale.w), uCamDom.y + (uCamDom.w - r.z * uHScale.w));
}
vec2 playUv(vec2 p) { return (p - uDomain.x + 0.5) / (uDomain.y + 1.0); }
float sunVisibility(vec2 p) { return insidePlay(p) ? textureLod(uSunVisTex, playUv(p), 0.0).r : 1.0; }
