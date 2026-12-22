uniform sampler2D uWeatherNear;
uniform sampler2D uWeatherFar;
uniform sampler3D uCloudNoise;
uniform vec4 uCloudNear;   // xy = map centre - camera (render xz), z = 1/extent, w = near->far blend start
uniform vec4 uCloudFar;    // xy, z as above, w = far fade start
uniform vec4 uCloudLayer;  // x = base MSL [m], y = layer depth [m], z = extinction [1/m], w = camera MSL [m]
uniform vec4 uCloudNoiseP; // xy = noise origin (camera + wind drift, wrapped), z = base freq [1/m], w = detail freq
uniform vec4 uCloudShape;  // x = coverage gain, y = density gain, z = detail erosion, w = 1/(2 R_earth) [1/m]

float remapc(float v, float l0, float h0, float l1, float h1) { return l1 + (v - l0) * (h1 - l1) / (h0 - l0); }
float hgPhase(float g, float c) {
    float g2 = g * g;
    return (1.0 - g2) / (4.0 * PI * pow(max(1.0 + g2 - 2.0 * g * c, 1e-4), 1.5));
}
// Dual-lobe Henyey-Greenstein (forward g = 0.8, back g = -0.25, weight 0.75), eccentricity scaled per octave.
float cloudPhase(float c, float k) { return mix(hgPhase(-0.25 * k, c), hgPhase(0.8 * k, c), 0.75); }
// Octave phase: eccentricity scaled by k and blended toward isotropic (higher orders lose directionality).
float octavePhase(float c, float k) { return mix(1.0 / (4.0 * PI), cloudPhase(c, k), k); }

vec2 cloudWeather(vec2 xz) {
    vec2 un = (xz - uCloudNear.xy) * uCloudNear.z + 0.5;
    vec2 e2 = abs(un - 0.5) * 2.0;
    float e = max(e2.x, e2.y);
    vec2 wn = textureLod(uWeatherNear, un, 0.0).rg;
    if (e <= uCloudNear.w) return wn;
    vec2 uf = (xz - uCloudFar.xy) * uCloudFar.z + 0.5;
    vec2 f2 = abs(uf - 0.5) * 2.0;
    vec2 wf = textureLod(uWeatherFar, uf, 0.0).rg * (1.0 - smoothstep(uCloudFar.w, 1.0, max(f2.x, f2.y)));
    return mix(wn, wf, smoothstep(uCloudNear.w, 1.0, min(e, 1.0)));
}
// Height above MSL of a camera-relative point on a spherical Earth (parabolic approximation, < 0.1 m at 100 km).
float cloudHeight(vec3 p) { return uCloudLayer.w + p.y + dot(p.xz, p.xz) * uCloudShape.w; }

// Density (0..gain) and normalised height in the local cloud column hf (0 at the flat LCL base, 1 at the top).
float cloudDensity(vec3 p, float h, float lod, bool detail, out float hf) {
    hf = 0.0;
    vec2 w = cloudWeather(p.xz);
    float cov = clamp(w.r * uCloudShape.x, 0.0, 1.0);
    if (cov < 0.01) return 0.0;
    float colTop = max(w.g * uCloudLayer.y, 25.0);
    hf = (h - uCloudLayer.x) / colTop;
    if (hf < 0.0 || hf > 1.0) return 0.0;
    float hg = smoothstep(0.0, 0.035, hf) * (1.0 - smoothstep(0.45, 1.0, hf));
    vec3 q = vec3(p.x + uCloudNoiseP.x, h, p.z + uCloudNoiseP.y);
    vec4 n = textureLod(uCloudNoise, q * uCloudNoiseP.z, lod);
    float fbm = dot(n.gba, vec3(0.625, 0.25, 0.125));
    float base = clamp(remapc(n.r, 0.5 * (fbm - 1.0), 1.0, 0.0, 1.0), 0.0, 1.0);
    // Envelope (coverage x height gradient) carves the noise: only strong noise survives toward the column edge.
    float shape = cov * hg;
    float c = clamp(remapc(base, 1.0 - 0.9 * shape, 1.0, 0.0, 1.0), 0.0, 1.0) * shape;
    if (detail && c > 0.0 && c < 0.9) {
        float lodD = lod + log2(uCloudNoiseP.w / uCloudNoiseP.z);
        vec3 dn = textureLod(uCloudNoise, q * uCloudNoiseP.w, lodD).gba;
        float hfn = dot(dn, vec3(0.625, 0.25, 0.125));
        float m = mix(hfn, 1.0 - hfn, clamp(hf * 6.0, 0.0, 1.0));  // wispy base, billowy top (Schneider 2015)
        c = clamp(remapc(c, m * uCloudShape.z, 1.0, 0.0, 1.0), 0.0, 1.0);
    }
    return c * uCloudShape.y;
}
#ifdef CLOUD_LDR
vec4 encodeCloudColor(vec4 c) { return vec4(c.rgb * 0.25, c.a); }
vec4 decodeCloudColor(vec4 c) { return vec4(c.rgb * 4.0, c.a); }
vec4 encodeCloudDepth(float d) { float x = sqrt(clamp(d / 65000.0, 0.0, 1.0)) * 65535.0; return vec4(floor(x / 256.0) / 255.0, mod(floor(x), 256.0) / 255.0, 0.0, 1.0); }
float decodeCloudDepth(vec4 e) { float x = (e.r * 255.0 * 256.0 + e.g * 255.0) / 65535.0; return x * x * 65000.0; }
#else
vec4 encodeCloudColor(vec4 c) { return c; }
vec4 decodeCloudColor(vec4 c) { return c; }
vec4 encodeCloudDepth(float d) { return vec4(d, 0.0, 0.0, 1.0); }
float decodeCloudDepth(vec4 e) { return e.r; }
#endif
vec3 cloudRayDir(vec2 uv) {
    vec2 s = uv * 2.0 - 1.0;
    return normalize(uCamFwd.xyz + s.x * uCamRight.w * uCamRight.xyz + s.y * uCamUp.w * uCamUp.xyz);
}
