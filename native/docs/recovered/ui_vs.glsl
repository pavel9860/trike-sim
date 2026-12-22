layout(location = 0) in vec4 iCH;
layout(location = 1) in vec2 iRot;
layout(location = 2) in vec4 iP;
layout(location = 3) in vec4 iE;
layout(location = 4) in vec4 iCol;
uniform mat4 uModel;
uniform float u3D;
out vec2 vL;
out vec2 vUv;
out vec3 vPos;
flat out vec4 vP;
flat out vec4 vE;
flat out vec4 vCol;
void main() {
    vec2 corners[6] = vec2[6](vec2(-1.0, -1.0), vec2(1.0, -1.0), vec2(1.0, 1.0), vec2(-1.0, -1.0), vec2(1.0, 1.0),
                              vec2(-1.0, 1.0));
    vec2 k = corners[gl_VertexID];
    vec2 l = k * iCH.zw;
    vec2 w = iCH.xy + l.x * iRot + l.y * vec2(-iRot.y, iRot.x);
    vL = l;
    vUv = mix(iE.xy, iE.zw, k * 0.5 + 0.5);
    vP = iP;
    vE = iE;
    vCol = iCol;
    vec4 m = uModel * vec4(w, 0.0, 1.0);
    vPos = m.xyz;
    gl_Position = u3D > 0.5 ? finalizeClip(uViewProj * vec4(m.xyz, 1.0)) : m;
}
