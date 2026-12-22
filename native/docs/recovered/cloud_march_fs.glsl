uniform vec4 uMarch;    // x = max steps, y = light steps, z = step growth k (ds = k t), w = min step [m]
uniform vec4 uMarch2;   // x = max step [m], y = max distance [m], z = frame index, w = empty-space step multiplier
uniform vec4 uMarch3;   // x = first light segment [m], y = lod scale (pixel footprint * base freq * size), z = low height
uniform vec4 uRayGrid;  // xy = sub-pixel offset in the history grid (checkerboard), z = rays-to-history scale
uniform vec2 uRayInv;   // 1 / history size
in vec2 vUv;
layout(location = 0) out vec4 oColor;
layout(location = 1) out vec4 oDepth;

// Interval of t where h(t) = h0 + b t + a t^2 <= H (a >= 0, convex).
bool belowInterval(float h0, vec3 d, float H, out float t0, out float t1) {
    float a = (1.0 - d.y * d.y) * uCloudShape.w, b = d.y, c = h0 - H;
    t0 = -1e30; t1 = 1e30;
    if (a < 1e-14) {
        if (abs(b) < 1e-9) return c <= 0.0;
        float t = -c / b;
        if (b > 0.0) t1 = t; else t0 = t;
        return true;
    }
    float disc = b * b - 4.0 * a * c;
    if (disc < 0.0) return false;
    float s = sqrt(disc);
    float q = -0.5 * (b + (b >= 0.0 ? s : -s));
    float r1 = q / a, r2 = abs(q) > 1e-20 ? c / q : r1;
    t0 = min(r1, r2); t1 = max(r1, r2);
    return true;
}

void main() {
    vec2 hp = floor(gl_FragCoord.xy) * uRayGrid.z + uRayGrid.xy;
    vec3 dir = cloudRayDir((hp + 0.5) * uRayInv);
    float h0 = uCloudLayer.w, base = uCloudLayer.x, top = uCloudLayer.x + uCloudLayer.y;
    float tMax = uMarch2.y;
    float T0, T1, B0, B1;
    float tA = 1.0, tB = 0.0;
    if (belowInterval(h0, dir, top, T0, T1)) {
        bool hasB = belowInterval(h0, dir, base, B0, B1);
        float a0 = max(T0, 0.0), a1 = min(hasB ? min(T1, B0) : T1, tMax);
        float b0 = max(hasB ? max(T0, B1) : 1e30, 0.0), b1 = min(T1, tMax);
        if (a1 > a0) { tA = a0; tB = a1; }
        else if (hasB && b1 > b0) { tA = b0; tB = b1; }
    }
    if (tB <= tA) {
        oColor = encodeCloudColor(vec4(0.0));
        oDepth = encodeCloudDepth(tMax);
        return;
    }
    vec3 sun = uSunDir.xyz;
    float cosT = dot(dir, sun);
    float ph0 = octavePhase(cosT, 1.0), ph1 = octavePhase(cosT, 0.5), ph2 = octavePhase(cosT, 0.25),
          ph3 = octavePhase(cosT, 0.125);
    float rKm = uAtmo.x + (base + 0.5 * uCloudLayer.y) * 0.001;
    vec3 eSun = (rayHitsGround(rKm, sun.y) ? vec3(0.0) : transmittanceToTop(rKm, sun.y)) * uSunDir.w;
    vec3 eSky = skyIrradiance(vec3(0.0, 1.0, 0.0));
    vec3 lSky = eSky / PI;
    vec3 lGnd = uGround.xyz * (eSun * max(sun.y, 0.0) + eSky) / PI;
    float ext = uCloudLayer.z;
    float jitter = fract(ign(hp) + 0.61803399 * uMarch2.z);
    float t = tA + jitter * clamp(tA * uMarch.z, uMarch.w, uMarch2.x);
    float T = 1.0, front = -1.0, wsum = 0.0, tsum = 0.0;
    vec3 L = vec3(0.0);
    int steps = int(uMarch.x), lsteps = int(uMarch.y);
    bool wasEmpty = false;
    int cooldown = 0;
    for (int i = 0; i < steps; ++i) {
        if (t > tB || T < 0.01) break;
        float ds = clamp(t * uMarch.z, uMarch.w, uMarch2.x);
        vec3 p = dir * t;
        float lod = max(0.0, log2(max(t * uMarch3.y, 1e-6)));
        float hf;
        float d = cloudDensity(p, cloudHeight(p), lod, true, hf);
        --cooldown;
        if (d > 0.0 && wasEmpty && cooldown < 0) {
            // Entered a cloud after a coarse empty step: back off and re-enter at the fine step (Schneider 2015).
            wasEmpty = false;
            cooldown = 3;
            t = max(tA, t - ds * (uMarch2.w - 1.0));
            continue;
        }
        if (d > 0.0) {
            wasEmpty = false;
            float tauL = 0.0, lt = 0.0, seg = uMarch3.x;
            for (int j = 0; j < lsteps; ++j) {
                vec3 pl = p + sun * (lt + 0.5 * seg);
                float hl;
                tauL += cloudDensity(pl, cloudHeight(pl), lod + float(j), false, hl) * seg;
                lt += seg;
                seg *= 2.0;
            }
            tauL *= ext;
            // Multi-octave multiple scattering (Wrenninge 2013 / Hillaire 2016): attenuation a = 0.5,
            // contribution b = 0.8, eccentricity c = 0.5 (see docs/render_scene_objects.md for the calibration).
            vec3 S = eSun * (exp(-tauL) * ph0 + 0.8 * exp(-0.5 * tauL) * ph1 + 0.64 * exp(-0.25 * tauL) * ph2
                             + 0.512 * exp(-0.125 * tauL) * ph3)
                   + lSky * mix(0.3, 0.9, hf) + lGnd * (1.0 - hf) * 0.5;
            float Ts = exp(-d * ext * ds);
            float a = T * (1.0 - Ts);
            L += S * a;   // single-scattering albedo 1: integral of T sigma_s S over the step (Hillaire 2016)
            wsum += a; tsum += a * t;
            T *= Ts;
            if (front < 0.0 && T < 0.8) front = t;
            t += ds;
        } else {
            t += ds * (cooldown > 0 ? 1.0 : uMarch2.w);
            wasEmpty = true;
        }
    }
    float opacity = 1.0 - T;
    float depth = front > 0.0 ? front : (wsum > 1e-5 ? tsum / wsum : tB);
    vec4 ap = aerialPerspective(dir * depth);
    L = L * ap.a + ap.rgb * uSunDir.w * opacity;
    oColor = encodeCloudColor(vec4(L, opacity));
    oDepth = encodeCloudDepth(depth);
}
