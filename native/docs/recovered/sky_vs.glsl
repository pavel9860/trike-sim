out vec3 vDir;
void main() {
    vec2 p = vec2(float((gl_VertexID << 1) & 2), float(gl_VertexID & 2)) * 2.0 - 1.0;
    vDir = uCamFwd.xyz + p.x * uCamRight.w * uCamRight.xyz + p.y * uCamUp.w * uCamUp.xyz;
#ifdef DEPTH_REVERSED
    gl_Position = vec4(p, 0.0, 1.0);
#else
    gl_Position = vec4(p, 1.0, 1.0);
#endif
}
