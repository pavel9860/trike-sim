// Vertex: replace clip z for the active depth mapping (Outerra log depth; x, y, w untouched).
vec4 finalizeClip(vec4 c) {
#ifdef DEPTH_LOG
    c.z = (log2(max(1e-6, 1.0 + uDepth.y * c.w)) * uDepth.x - 1.0) * c.w;
#endif
    return c;
}
// Fragment variant for large near-camera triangles: gl_FragDepth = logDepthFragment(viewW).
float logDepthFragment(float w) { return log2(max(1e-6, 1.0 + uDepth.y * w)) * uDepth.x * 0.5; }
