uniform vec3 uTsWing[6];
uniform vec3 uTsBodyC;
uniform mat3 uTsBodyInv;
uniform vec4 uTsParams;   // x = enabled, y = sail transmission, z = carriage minimum
float tsTri(vec3 o, vec3 d, vec3 a, vec3 b, vec3 c) {
    vec3 e1 = b - a, e2 = c - a, pv = cross(d, e2);
    float det = dot(e1, pv);
    if (abs(det) < 1e-8) return 0.0;
    float inv = 1.0 / det;
    vec3 tv = o - a;
    float u = dot(tv, pv) * inv;
    if (u < 0.0 || u > 1.0) return 0.0;
    vec3 qv = cross(tv, e1);
    float v = dot(d, qv) * inv;
    if (v < 0.0 || u + v > 1.0) return 0.0;
    return dot(e2, qv) * inv > 0.05 ? 1.0 : 0.0;
}
// Direct-sun visibility of a camera-relative point p behind the trike wing planform and carriage ellipsoid.
float trikeShadow(vec3 p) {
    if (uTsParams.x < 0.5 || uSunDir.y <= 0.0) return 1.0;
    vec3 d = uSunDir.xyz;
    float w = max(max(tsTri(p, d, uTsWing[0], uTsWing[1], uTsWing[2]), tsTri(p, d, uTsWing[0], uTsWing[2], uTsWing[3])),
                  max(tsTri(p, d, uTsWing[0], uTsWing[3], uTsWing[4]), tsTri(p, d, uTsWing[0], uTsWing[4], uTsWing[5])));
    float s = mix(1.0, uTsParams.y, w);
    vec3 q = uTsBodyInv * (p - uTsBodyC), e = uTsBodyInv * d;
    float t = -dot(q, e) / max(dot(e, e), 1e-8);
    if (t > 0.0) s *= mix(uTsParams.z, 1.0, smoothstep(0.7, 1.05, length(q + e * t)));
    return s;
}
