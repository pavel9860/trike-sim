layout(location = 0) in vec4 aVert;
layout(location = 1) in uvec3 aTree;
layout(location = 2) in uvec2 aSpec;
#ifdef SHADOW_PASS
uniform mat4 uLightVP;
#endif
out vec3 vPos;
out vec3 vN;
out vec3 vAlb;
out float vVis;
void main() {
    int sp = int(min(aSpec.x, 4u));
    float H = float(aSpec.y) * 0.25;
    vec2 d = treeDomain(aTree);
    float yaw = hash12(vec2(aTree.xy)) * 6.2831853;
    float c = cos(yaw), s = sin(yaw);
    vec3 p, n;
    treeLocal(aVert, sp, p, n);
    vPos = domainToRel(d, treeGround(aTree)) + rotY(p, c, s) * H;
    vN = rotY(n, c, s);
    vAlb = aVert.w < 0.5 ? vec3(0.12, 0.09, 0.06)
                         : uCrownColor[sp].rgb * (0.85 + 0.3 * hash12(vec2(aTree.yx) + 7.0)) * (0.7 + 0.3 * aVert.z);
    vVis = sunVisibility(d);
#ifdef SHADOW_PASS
    gl_Position = uLightVP * vec4(vPos, 1.0);
#else
    gl_Position = finalizeClip(uViewProj * vec4(vPos, 1.0));
#endif
}
