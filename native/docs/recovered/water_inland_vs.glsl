layout(location = 0) in vec3 aPos;   // domain u, v, water level [m]
layout(location = 1) in vec2 aFlow;  // surface drift [m/s] (east, north)
out vec3 vPos;
out vec2 vUv;
out vec2 vFlow;
void main() {
    vec3 p = domainToRel(aPos.xy, aPos.z);
    vPos = p;
    vUv = aPos.xy;
    vFlow = aFlow;
    gl_Position = finalizeClip(uViewProj * vec4(p, 1.0));
}
