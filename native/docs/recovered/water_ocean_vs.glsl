layout(location = 0) in vec2 aPolar;  // segment, ring
uniform float uSeaLevel;
out vec3 vPos;
out vec2 vUv;
out vec2 vFlow;
void main() {
    float a = aPolar.x * (2.0 * PI / float(SEGMENTS));
    float r = RING0 * (pow(RINGQ, aPolar.y) - 1.0) / (RINGQ - 1.0);
    vec3 p = vec3(r * cos(a), uSeaLevel - uCamH, r * sin(a));
    vPos = p;
    vUv = relToDomain(p);
    vFlow = vec2(0.0);
    gl_Position = finalizeClip(uViewProj * vec4(p, 1.0));
}
