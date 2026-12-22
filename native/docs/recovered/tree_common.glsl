uniform vec4 uSpecies[5];     // crown base, crown radius, exponent, taper (fractions of height)
uniform vec4 uCrownColor[5];
uniform vec4 uTreeGrid;       // x = texels per 0.5 m quantum, y = pad, z = sink [m], w = impostor frames per side
uniform vec4 uTreeLod;        // x = far distance [m], y = 1/(atlas px), z = alpha-to-coverage, w = unused
float hash12(vec2 p) {
    vec3 p3 = fract(vec3(p.xyx) * 0.1031);
    p3 += dot(p3, p3.yzx + 33.33);
    return fract((p3.x + p3.y) * p3.z);
}
vec2 treeDomain(uvec3 t) { return vec2(uTreeGrid.y) + vec2(float(t.y), float(t.x)) * uTreeGrid.x; }
float treeGround(uvec3 t) { return uHScale.x + float(t.z) * uHScale.y - uTreeGrid.z; }
float crownR(vec4 s, float t) { return s.y * pow(max(4.0 * t * (1.0 - t), 0.0), s.z) * (1.0 - s.w * t); }
// Template vertex a = (cos, sin, t, part) -> local position (H = 1, y up) and normal.
void treeLocal(vec4 a, int sp, out vec3 p, out vec3 n) {
    vec4 s = uSpecies[sp];
    if (a.w < 0.5) {
        p = vec3(a.x * 0.025, a.z * (s.x + 0.05), a.y * 0.025);
        n = vec3(a.x, 0.0, a.y);
        return;
    }
    float t = a.z, hc = 1.0 - s.x;
    float t0 = max(t - 0.02, 0.0), t1 = min(t + 0.02, 1.0);
    float rp = (crownR(s, t1) - crownR(s, t0)) / (t1 - t0);
    float r = crownR(s, t);
    p = vec3(a.x * r, s.x + t * hc, a.y * r);
    n = normalize(vec3(a.x * hc, -rp, a.y * hc));
}
vec3 rotY(vec3 v, float c, float s) { return vec3(c * v.x - s * v.z, v.y, s * v.x + c * v.z); }
vec2 hemiOctEncode(vec3 d) {
    d /= abs(d.x) + abs(d.y) + abs(d.z);
    return vec2(d.x + d.z, d.x - d.z);
}
vec3 hemiOctDecode(vec2 e) {
    vec3 d = vec3(0.5 * (e.x + e.y), 0.0, 0.5 * (e.x - e.y));
    d.y = max(1.0 - abs(d.x) - abs(d.z), 0.0);
    return normalize(d);
}
void frameBasis(vec3 d, out vec3 r, out vec3 u) {
    r = abs(d.y) > 0.999 ? vec3(1.0, 0.0, 0.0) : normalize(cross(vec3(0.0, 1.0, 0.0), d));
    u = cross(d, r);
}
