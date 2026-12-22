layout(location = 0) in vec2 aCorner;
layout(location = 1) in uvec3 aTree;
layout(location = 2) in uvec2 aSpec;
uniform vec4 uImpView;  // w > 0.5: orthographic view direction xyz (towards the viewer), else the camera
#ifdef SHADOW_PASS
uniform mat4 uLightVP;
#endif
out vec3 vPos;
out vec3 vUvL;
out vec3 vRight;
out vec3 vUp;
out vec3 vFwd;
out vec2 vCorner;
out float vVis;
out float vTint;
void main() {
    int sp = int(min(aSpec.x, 4u));
    float H = float(aSpec.y) * 0.25;
    vec2 d = treeDomain(aTree);
    float yaw = hash12(vec2(aTree.xy)) * 6.2831853;
    float c = cos(yaw), s = sin(yaw);
    vec3 center = domainToRel(d, treeGround(aTree)) + vec3(0.0, 0.5 * H, 0.0);
    float dist = length(center);
    vec3 toV = uImpView.w > 0.5 ? uImpView.xyz : -center / max(dist, 1e-3);
    vec3 dl = rotY(toV, c, -s);
    dl.y = max(dl.y, 0.0);
    float N = uTreeGrid.w;
    vec2 f = clamp(floor((hemiOctEncode(dl) * 0.5 + 0.5) * N), vec2(0.0), vec2(N - 1.0));
    vec3 df = hemiOctDecode((f + 0.5) / N * 2.0 - 1.0);
    vec3 rf, uf;
    frameBasis(df, rf, uf);
    vRight = rotY(rf, c, s);
    vUp = rotY(uf, c, s);
    vFwd = rotY(df, c, s);
    float fade = uImpView.w > 0.5 ? 1.0 : 1.0 - smoothstep(0.85, 1.0, dist / uTreeLod.x);
    vPos = center + (vRight * aCorner.x + vUp * aCorner.y) * (0.7 * H * fade);
    vUvL = vec3((aCorner * 0.5 + 0.5 + f) / N, float(sp));
    vCorner = aCorner;
    vVis = sunVisibility(d);
    vTint = 0.85 + 0.3 * hash12(vec2(aTree.yx) + 7.0);
#ifdef SHADOW_PASS
    gl_Position = uLightVP * vec4(vPos, 1.0);
#else
    gl_Position = finalizeClip(uViewProj * vec4(vPos, 1.0));
#endif
}
