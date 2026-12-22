uniform vec3 uRayleighScat;
uniform vec2 uMie;      // x scattering, y extinction (km^-1)
uniform vec3 uOzoneAbs;
uniform vec4 uHeights;  // x H_rayleigh, y H_mie, z ozone centre, w ozone half width (km)
uniform int uSteps;

struct Medium { vec3 scat; vec3 ext; vec3 ray; float mie; };
Medium sampleMedium(float h) {
    h = max(h, 0.0);
    float dr = exp(-h / uHeights.x), dm = exp(-h / uHeights.y);
    float doz = max(0.0, 1.0 - abs(h - uHeights.z) / uHeights.w);
    Medium m;
    m.ray = uRayleighScat * dr;
    m.mie = uMie.x * dm;
    m.scat = m.ray + vec3(m.mie);
    m.ext = m.ray + vec3(uMie.y * dm) + uOzoneAbs * doz;
    return m;
}
float rayleighPhase(float c) { return 3.0 / (16.0 * PI) * (1.0 + c * c); }
float cornetteShanks(float g, float c) {
    float k = 3.0 / (8.0 * PI) * (1.0 - g * g) / (2.0 + g * g);
    float d = 1.0 + g * g - 2.0 * g * c;
    return k * (1.0 + c * c) / (d * sqrt(d));
}
// Hillaire 2020 eq. 11 with energy-conserving segment integration; quadratic sample distribution.
vec3 integrateScattering(float r, vec3 v, vec3 s, int steps, float tMax, bool clampPlanet, out vec3 trans) {
    float Rg = uAtmo.x, Rt = uAtmo.y;
    r = clamp(r, Rg + 1e-4, Rt - 1e-4);
    bool g = rayHitsGround(r, v.y);
    float tAtm = g ? raySphereNear(r, v.y, Rg) : raySphereFar(r, v.y, Rt);
    float tEnd = clampPlanet ? min(tAtm, tMax) : tMax;
    float cosT = dot(v, s);
    float phR = rayleighPhase(cosT), phM = cornetteShanks(uGround.w, cosT);
    vec3 P0 = vec3(0.0, r, 0.0);
    vec3 L = vec3(0.0), thr = vec3(1.0);
    float n = float(steps);
    for (int k = 0; k < steps; ++k) {
        float a = float(k) / n, b = float(k + 1) / n;
        float t0 = tEnd * a * a, t1 = tEnd * b * b;
        float dt = t1 - t0, t = t0 + 0.3 * dt;
        vec3 P = P0 + v * t;
        float len = length(P);
        float h = max(len, Rg + 1e-4);
        float mus = dot(P / len, s);
        Medium m = sampleMedium(h - Rg);
        vec3 sT = exp(-m.ext * dt);
        float shadow = rayHitsGround(h, mus) ? 0.0 : 1.0;
        vec3 ps = m.ray * phR + vec3(m.mie * phM);
        vec3 S = transmittanceToTop(h, mus) * ps * shadow + multiScattering(h, mus) * m.scat;
        L += thr * (S - S * sT) / max(m.ext, vec3(1e-9));
        thr *= sT;
    }
    trans = thr;
    return L;
}
