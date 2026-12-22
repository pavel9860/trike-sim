layout(location = 0) in vec4 aVert;   // x along length (+-0.5), height code (0 ground, 1 eave, 2 ridge), z across, face id
layout(location = 1) in vec4 aInst0;  // u, v, base height, heading
layout(location = 2) in vec4 aInst1;  // length, width, height, type
#ifdef SHADOW_PASS
uniform mat4 uLightVP;
#endif
out vec3 vPos;
out vec3 vN;
out vec3 vAlb;
out float vVis;
void main() {
    float L = aInst1.x, W = aInst1.y, H = aInst1.z;
    int type = int(aInst1.w + 0.5);
    float roofH = type == 3 ? 0.12 * W : min(0.35 * H, 0.3 * W);
    float y = aVert.y < 0.5 ? -1.0 : (aVert.y < 1.5 ? H - roofH : H);
    vec3 lp = vec3(aVert.x * L, y, aVert.z * W);
    int face = int(aVert.w + 0.5);
    vec3 ln = face == 0 ? vec3(1, 0, 0) : face == 1 ? vec3(-1, 0, 0) : face == 2 ? vec3(0, 0, 1) : face == 3 ? vec3(0, 0, -1)
            : face == 4 ? normalize(vec3(0.0, 0.5 * W, roofH)) : normalize(vec3(0.0, 0.5 * W, -roofH));
    float ch = cos(aInst0.w), sh = sin(aInst0.w);
    vec3 ax = vec3(sh, 0.0, -ch), az = vec3(ch, 0.0, sh);  // long axis and its right in the render frame
    vec3 wp = ax * lp.x + vec3(0.0, lp.y, 0.0) + az * lp.z;
    vN = ax * ln.x + vec3(0.0, ln.y, 0.0) + az * ln.z;
    vPos = domainToRel(aInst0.xy, aInst0.z) + wp;
    bool roof = face >= 4;
    vec3 wall = type == 3 ? vec3(0.40, 0.42, 0.43) : type == 2 ? vec3(0.62, 0.58, 0.50) : type == 1 ? vec3(0.45, 0.38, 0.30) : vec3(0.55, 0.50, 0.42);
    vec3 rf = type == 3 ? vec3(0.35, 0.37, 0.38) : type == 1 ? vec3(0.35, 0.20, 0.12) : vec3(0.45, 0.18, 0.10);
    vAlb = roof ? rf : wall;
    vVis = sunVisibility(aInst0.xy);
#ifdef SHADOW_PASS
    gl_Position = uLightVP * vec4(vPos, 1.0);
#else
    gl_Position = finalizeClip(uViewProj * vec4(vPos, 1.0));
#endif
}
