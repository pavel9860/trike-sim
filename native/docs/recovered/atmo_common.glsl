uniform sampler2D uTransmittanceLut;
uniform sampler2D uMultiScatLut;
uniform sampler2D uSkyViewLut;
uniform sampler3D uAerialLut;

float toSub(float x, float n) { return 0.5 / n + x * (1.0 - 1.0 / n); }
float raySphereFar(float r, float mu, float R) {
    float d = r * r * (mu * mu - 1.0) + R * R;
    return d < 0.0 ? -1.0 : -r * mu + sqrt(d);
}
float raySphereNear(float r, float mu, float R) {
    float d = r * r * (mu * mu - 1.0) + R * R;
    return d < 0.0 ? -1.0 : -r * mu - sqrt(d);
}
bool rayHitsGround(float r, float mu) { return mu < 0.0 && r * r * (mu * mu - 1.0) + uAtmo.x * uAtmo.x >= 0.0; }

vec2 transmittanceUv(float r, float mu) {
    float Rg = uAtmo.x, Rt = uAtmo.y;
    float H = sqrt(Rt * Rt - Rg * Rg);
    float rho = sqrt(max(r * r - Rg * Rg, 0.0));
    float d = max(0.0, raySphereFar(r, mu, Rt));
    float dmin = Rt - r, dmax = rho + H;
    float xmu = dmax > dmin ? (d - dmin) / (dmax - dmin) : 0.0;
    vec2 n = vec2(textureSize(uTransmittanceLut, 0));
    return vec2(toSub(clamp(xmu, 0.0, 1.0), n.x), toSub(clamp(rho / H, 0.0, 1.0), n.y));
}
vec3 transmittanceToTop(float r, float mu) { return texture(uTransmittanceLut, transmittanceUv(r, mu)).rgb; }
vec3 multiScattering(float r, float muS) {
    vec2 n = vec2(textureSize(uMultiScatLut, 0));
    vec2 uv = vec2(toSub(clamp(0.5 + 0.5 * muS, 0.0, 1.0), n.x),
                   toSub(clamp((r - uAtmo.x) / (uAtmo.y - uAtmo.x), 0.0, 1.0), n.y));
    return texture(uMultiScatLut, uv).rgb;
}
vec2 skyViewUv(vec3 dir, vec3 sunDir, float r) {
    float Rg = uAtmo.x;
    float vHorizon = sqrt(max(r * r - Rg * Rg, 0.0));
    float beta = acos(clamp(vHorizon / r, -1.0, 1.0));
    float zh = PI - beta;
    float vz = clamp(dir.y, -1.0, 1.0);
    float zen = acos(vz);
    float v = rayHitsGround(r, vz) ? 0.5 + 0.5 * sqrt(clamp((zen - zh) / beta, 0.0, 1.0))
                                   : 0.5 * (1.0 - sqrt(clamp(1.0 - zen / zh, 0.0, 1.0)));
    float ld = length(dir.xz), ls = length(sunDir.xz);
    float lv = (ld > 1e-5 && ls > 1e-5) ? dot(dir.xz, sunDir.xz) / (ld * ls) : 1.0;
    float u = sqrt(clamp(-lv * 0.5 + 0.5, 0.0, 1.0));
    vec2 n = vec2(textureSize(uSkyViewLut, 0));
    return vec2(toSub(u, n.x), toSub(v, n.y));
}
// Sky luminance per unit solar illuminance seen from the camera along world direction dir.
vec3 skyRadiance(vec3 dir) { return texture(uSkyViewLut, skyViewUv(dir, uSunDir.xyz, uAtmo.z)).rgb; }
// Sun transmittance at camera altitude (0 below the geometric horizon).
vec3 sunTransmittance() {
    float r = uAtmo.z, mu = uSunDir.y;
    return rayHitsGround(r, mu) ? vec3(0.0) : transmittanceToTop(r, mu);
}
// Exposed solar illuminance (multiply by N.L and BRDF).
vec3 sunIlluminance() { return sunTransmittance() * uSunDir.w; }
// Exposed sky irradiance approximation for normal n (one sky-view tap, cosine-lobe centre); see docs/render.md.
vec3 skyIrradiance(vec3 n) {
    vec3 d = normalize(n + vec3(0.0, 1.0, 0.0));
    return PI * skyRadiance(d) * (0.5 + 0.5 * n.y) * uSunDir.w;
}
// Aerial perspective for a camera-relative render-frame position p [m]: rgb in-scatter per unit illuminance,
// a = mean transmittance. Froxel volume: screen-aligned xy, depth w = sqrt(dist / maxDist).
vec4 aerialPerspective(vec3 p) {
    if (uAP.z < 0.5) return vec4(0.0, 0.0, 0.0, 1.0);
    float z = dot(p, uCamFwd.xyz);
    if (z <= 1e-3) return vec4(0.0, 0.0, 0.0, 1.0);
    vec2 ndc = vec2(dot(p, uCamRight.xyz) / (z * uCamRight.w), dot(p, uCamUp.xyz) / (z * uCamUp.w));
    float w = sqrt(length(p) * 0.001 / uAP.x);
    vec4 ap = texture(uAerialLut, vec3(clamp(ndc * 0.5 + 0.5, 0.0, 1.0), min(w, 1.0)));
    float f = clamp(w * uAP.y * 2.0, 0.0, 1.0);
    ap.rgb *= f;
    ap.a = mix(1.0, ap.a, f);
    return ap;
}
// Applies aerial perspective to an exposed colour of a surface at camera-relative position p [m].
vec3 applyAerialPerspective(vec3 exposedColor, vec3 p) {
    vec4 ap = aerialPerspective(p);
    return exposedColor * ap.a + ap.rgb * uSunDir.w;
}
