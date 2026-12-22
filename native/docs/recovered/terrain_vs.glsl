layout(location = 0) in vec2 aGrid;   // grid vertex index (integers)
layout(location = 1) in vec4 aNode;   // u0, v0, step [texels], LOD level
uniform vec4 uMorph[12];              // x = morph start [m], y = 1 / (end - start)
#ifdef SHADOW_PASS
uniform mat4 uLightVP;
#endif
out vec3 vPos;
out vec2 vUv;
void main() {
    vec2 p = aNode.xy + aGrid * aNode.z;
    float hf = heightAt(p);
    vec3 rf = domainToRel(p, hf);
    vec4 mp = uMorph[int(aNode.w + 0.5)];
    float m = clamp((length(rf) - mp.x) * mp.y, 0.0, 1.0);
    vec2 q = p - mod(aGrid, 2.0) * aNode.z;
    float hc = heightAt(q);
    vec2 pm = p * (1.0 - m) + q * m;
    float h = hf * (1.0 - m) + hc * m;
    vec3 r = domainToRel(pm, h);
    vPos = r;
    vUv = pm;
#ifdef SHADOW_PASS
    gl_Position = uLightVP * vec4(r, 1.0);
#else
    gl_Position = finalizeClip(uViewProj * vec4(r, 1.0));
#endif
}
