#include "render/clouds/cloud_shaders.h"

namespace trike::render::clouds {

const char* const kCloudShadow = R"GLSL(layout(std140) uniform CloudShadow {
    vec4 uCsMap;     // xy = map centre - camera (render xz, m), z = 1/extent, w = enabled
    vec4 uCsLayer;   // x = base MSL [m], y = layer depth [m], z = extinction per unit density [1/m], w = camera MSL [m]
    vec4 uCsParams;  // x = optical-depth scale for the soft column estimate, y = min transmittance
};
uniform sampler2D uCloudShadowMap;
// Direct-sun transmittance through the cumulus layer for a camera-relative render-frame point p [m].
float cloudShadow(vec3 p) {
    if (uCsMap.w < 0.5 || uSunDir.y < 0.03) return 1.0;
    float h = uCsLayer.w + p.y;
    float hMid = uCsLayer.x + 0.3 * uCsLayer.y;
    if (h > hMid) return 1.0;
    vec3 q = p + uSunDir.xyz * ((hMid - h) / uSunDir.y);
    vec2 uv = (q.xz - uCsMap.xy) * uCsMap.z + 0.5;
    vec2 e = abs(uv - 0.5);
    float inside = clamp((0.5 - max(e.x, e.y)) * 12.0, 0.0, 1.0);
    vec2 w = texture(uCloudShadowMap, uv).rg;
    float tau = smoothstep(0.1, 1.0, w.r) * w.g * uCsLayer.y * uCsLayer.z * uCsParams.x * inside /
                max(uSunDir.y, 0.2);
    return mix(uCsParams.y, 1.0, exp(-tau));
}
)GLSL";

const char* const kCloudCommonFS = R"GLSL(
vec3 cloudRayDir(vec2 uv) {
    vec2 s = uv * 2.0 - 1.0;
    return normalize(uCamFwd.xyz + s.x * uCamRight.w * uCamRight.xyz + s.y * uCamUp.w * uCamUp.xyz);
}
#ifdef CLOUD_LDR
vec4 encodeCloudColor(vec4 c) { return vec4(sqrt(clamp(c.rgb * 0.25, 0.0, 1.0)), c.a); }
vec4 decodeCloudColor(vec4 c) { return vec4(c.rgb * c.rgb * 4.0, c.a); }
vec4 encodeCloudDepth(float d) {
    float x = floor(sqrt(clamp(d / 65000.0, 0.0, 1.0)) * 65535.0);
    return vec4(floor(x / 256.0) / 255.0, mod(x, 256.0) / 255.0, 0.0, 1.0);
}
float decodeCloudDepth(vec4 e) {
    float x = (floor(e.r * 255.0 + 0.5) * 256.0 + floor(e.g * 255.0 + 0.5)) / 65535.0;
    return x * x * 65000.0;
}
#else
vec4 encodeCloudColor(vec4 c) { return c; }
vec4 decodeCloudColor(vec4 c) { return c; }
vec4 encodeCloudDepth(float d) { return vec4(d, 0.0, 0.0, 1.0); }
float decodeCloudDepth(vec4 e) { return e.r; }
#endif
)GLSL";

const char* const kCloudMarchFS = R"GLSL(
uniform mediump sampler2D uWeatherNear;
uniform mediump sampler2D uWeatherFar;
uniform mediump sampler3D uCloudNoise;
uniform vec4 uCloudNear;   // xy = map centre - camera (render xz), z = 1/extent, w = near->far blend start
uniform vec4 uCloudFar;    // xy, z as above, w = far fade start
uniform vec4 uCloudLayer;  // x = base MSL [m], y = layer depth [m], z = extinction [1/m], w = camera MSL [m]
uniform vec4 uCloudNoiseP; // xy = noise origin (camera + wind drift, wrapped), z = base freq [1/m], w = detail freq
uniform vec4 uCloudShape;  // x = coverage gain, y = density gain, z = detail erosion, w = 1/(2 R_earth) [1/m]
uniform vec4 uMarch;       // x = max steps, y = light steps, z = step growth k (ds = k t), w = min step [m]
uniform vec4 uMarch2;      // x = max step [m], y = max distance [m], z = frame index, w = empty-space step factor
uniform vec4 uMarch3;      // x = first light segment [m], y = lod scale (pixel angle * base freq * size)
uniform vec4 uRayGrid;     // xy = sub-pixel offset in the history grid (checkerboard), z = rays-to-history scale
uniform vec2 uRayInv;      // 1 / history size
uniform vec4 uCirrus;      // xy = camera in the cirrus frame [m] (wrapped), z = altitude MSL [m], w = opacity
layout(location = 0) out vec4 oColor;
layout(location = 1) out vec4 oDepth;

float hgPhase(float g, float c) {
    float g2 = g * g;
    return (1.0 - g2) / (4.0 * PI * pow(max(1.0 + g2 - 2.0 * g * c, 1e-4), 1.5));
}
// Dual-lobe Henyey-Greenstein; the forward lobe gives the silver lining. Higher scattering orders (k < 1) lose
// eccentricity and blend toward isotropic.
float octavePhase(float c, float k) {
    return mix(1.0 / (4.0 * PI), mix(hgPhase(-0.25 * k, c), hgPhase(0.75 * k, c), 0.72), k);
}

vec2 cloudWeather(vec2 xz) {
    vec2 un = (xz - uCloudNear.xy) * uCloudNear.z + 0.5;
    vec2 e2 = abs(un - 0.5) * 2.0;
    float e = max(e2.x, e2.y);
    if (e <= uCloudNear.w) return textureLod(uWeatherNear, un, 0.0).rg;
    vec2 uf = (xz - uCloudFar.xy) * uCloudFar.z + 0.5;
    vec2 f2 = abs(uf - 0.5) * 2.0;
    vec2 wf = textureLod(uWeatherFar, uf, 0.0).rg * (1.0 - smoothstep(uCloudFar.w, 1.0, max(f2.x, f2.y)));
    if (e >= 1.0) return wf;
    return mix(textureLod(uWeatherNear, un, 0.0).rg, wf, smoothstep(uCloudNear.w, 1.0, e));
}
// Height above MSL of a camera-relative point on a spherical Earth (parabolic approximation).
float cloudHeight(vec3 p) { return uCloudLayer.w + p.y + dot(p.xz, p.xz) * uCloudShape.w; }

// Density (0..gain) and height in the local column hf (0 at the condensation-level base, 1 at the top).
// quality: 2 = view sample close to the camera, 1 = view sample, 0 = light sample.
float cloudDensity(vec3 p, float h, float lod, int quality, float t, out float hf) {
    hf = 0.0;
    float above = h - uCloudLayer.x;
    if (above < 0.0) return 0.0;
    vec2 w = cloudWeather(p.xz);
    // Cheap rejections from the map alone: outside the footprint, or clearly above the dome.
    if (w.r < 0.07 || above > w.g * uCloudLayer.y * 1.3) return 0.0;
    vec3 q = vec3(p.x + uCloudNoiseP.x, h, p.z + uCloudNoiseP.y);
    vec4 n = textureLod(uCloudNoise, q * uCloudNoiseP.z, lod);
    float far = smoothstep(7000.0, 16000.0, t);
    if (quality > 0 && far < 1.0 && w.r < 0.85) {  // only the flanks need it
        // Height-dependent domain warp: breaks the vertical walls a top-down map would otherwise extrude.
        vec2 warp = (n.ga - 0.5) * 2.0 + (n.bg - 0.5);
        w = cloudWeather(p.xz + warp * 85.0 * (1.0 - far));
    }
    float colTop = w.g * uCloudLayer.y * (0.8 + 0.45 * n.g);  // turrets
    hf = above / max(colTop, 1.0);
    if (hf >= 1.0) return 0.0;
    // Envelope: a rounded dome whose radius shrinks continuously with height, on a slightly ragged flat base.
    float shape = clamp(w.r * uCloudShape.x * 1.35, 0.0, 1.0) * (1.0 - hf * hf) - 0.22 * hf;
    shape *= clamp(above / 30.0 + (n.a - 0.45) * 1.5, 0.0, 1.0);
    float base = 0.5 * n.r + 0.5 * dot(n.gba, vec3(0.6, 0.3, 0.1));
    base = mix(base, 0.55, far);  // the horizon reads as soft bands, not as grain
    // Outside the dome's body the threshold rises steeply, so that no detached crumbs survive.
    float v = (base - 0.52) * 1.6 + 1.3 * shape - 0.56 + 1.6 * min(shape - 0.3, 0.0);
    if (v <= -0.05) return 0.0;
    float billow = clamp(hf * 3.0, 0.0, 1.0);  // wispy base, billowy top (Schneider 2015)
    if (quality > 0 && v < 0.55 && lod < 2.0) {
        float lodD = lod + log2(uCloudNoiseP.w / uCloudNoiseP.z);
        vec3 dn = textureLod(uCloudNoise, q * uCloudNoiseP.w, lodD).gba;
        float hfn = dot(dn, vec3(0.625, 0.25, 0.125));
        v -= mix(hfn, 1.0 - hfn, billow) * uCloudShape.z * (1.0 - 0.5 * smoothstep(1.0, 2.0, lod));
        if (quality > 1 && v < 0.3 && v > -0.08) {
            float near = 1.0 - smoothstep(350.0, 600.0, t);
            float fn = textureLod(uCloudNoise, q * (uCloudNoiseP.w * 2.6), 0.0).g;
            v += (mix(0.5 - fn, fn - 0.5, billow)) * 0.45 * near;
        }
    } else {
        v -= 0.45 * uCloudShape.z * (1.0 - far);
    }
    // The contrast drops with distance, where a long step cannot resolve a hard surface.
    float c = clamp(v * mix(max(5.0 - 1.3 * lod, 2.2), 1.3, far), 0.0, 1.0);
    // Liquid water content rises with height above the condensation level: soft dim base, dense crisp top.
    return c * uCloudShape.y * (0.55 + 0.45 * clamp(hf * 2.5, 0.0, 1.0));
}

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

// Thin high cirrus on a shell: stretched noise, three fetches, composited behind the cumulus.
vec4 cirrus(vec3 dir, vec3 eSun, vec3 lSky) {
    float h0 = uCloudLayer.w, t0, t1;
    if (uCirrus.w <= 0.0 || h0 >= uCirrus.z || dir.y <= 0.015) return vec4(0.0);
    if (!belowInterval(h0, dir, uCirrus.z, t0, t1) || t1 <= 0.0) return vec4(0.0);
    vec2 x = dir.xz * t1 + uCirrus.xy;
    // Rotated, stretched coordinates; every frequency is a multiple of 1/36 km so the wrap is seamless.
    vec2 r = vec2(x.x + x.y, x.y - x.x);
    float patchy = textureLod(uCloudNoise, vec3(x / 36000.0, 0.31), 0.0).r;
    vec3 warp = textureLod(uCloudNoise, vec3(x / 12000.0, 0.73), 1.0).rgb;
    float streak = textureLod(uCloudNoise, vec3(r.x / 36000.0 + 0.1 * warp.g, r.y / 4500.0 + 0.16 * warp.r, 0.57),
                              1.0).b;
    float d = smoothstep(0.45, 0.95, patchy) * smoothstep(0.15, 1.1, streak * 0.75 + warp.b * 0.35);
    float a = d * uCirrus.w * smoothstep(0.015, 0.12, dir.y);
    float cosT = dot(dir, uSunDir.xyz);
    vec3 col = eSun * (0.55 * octavePhase(cosT, 0.8) + 0.03) + lSky * 0.75;
    vec4 ap = aerialPerspective(dir * t1);
    return vec4((col * ap.a + ap.rgb * uSunDir.w) * a, a);
}

void main() {
    vec2 hp = floor(gl_FragCoord.xy) * uRayGrid.z + uRayGrid.xy;
    vec3 dir = cloudRayDir((hp + 0.5) * uRayInv);
    float h0 = uCloudLayer.w, base = uCloudLayer.x, top = uCloudLayer.x + uCloudLayer.y * 1.3;
    float tMax = uMarch2.y;
    float T0, T1, B0, B1;
    float tA = 1.0, tB = 0.0;
    if (uCloudShape.x > 0.0 && belowInterval(h0, dir, top, T0, T1)) {
        bool hasB = belowInterval(h0, dir, base, B0, B1);
        float a0 = max(T0, 0.0), a1 = min(hasB ? min(T1, B0) : T1, tMax);
        float b0 = max(hasB ? max(T0, B1) : 1e30, 0.0), b1 = min(T1, tMax);
        if (a1 > a0) { tA = a0; tB = a1; }
        else if (hasB && b1 > b0) { tA = b0; tB = b1; }
    }
    vec3 sun = uSunDir.xyz;
    float rKm = uAtmo.x + (base + 0.5 * uCloudLayer.y) * 0.001;
    vec3 eSun = (rayHitsGround(rKm, sun.y) ? vec3(0.0) : transmittanceToTop(rKm, sun.y)) * uSunDir.w;
    vec3 eSky = skyIrradiance(vec3(0.0, 1.0, 0.0));
    vec3 lSky = eSky / PI;
    // Cloud droplets scatter all wavelengths alike and the eye adapts to daylight: keep only part of the warm cast
    // of the low-atmosphere sunlight while the sun is high.
    vec3 eCloud = mix(eSun, vec3(dot(eSun, vec3(0.2126, 0.7152, 0.0722))), 0.75 * smoothstep(0.08, 0.5, sun.y)) * 1.3;

    float T = 1.0, front = -1.0, wsum = 0.0, tsum = 0.0;
    vec3 L = vec3(0.0);
    if (tB > tA) {
        float cosT = dot(dir, sun);
        float ph0 = octavePhase(cosT, 1.0), ph1 = octavePhase(cosT, 0.5), ph2 = octavePhase(cosT, 0.2);
        // Zenith sky is blue; a cloud also sees the whiter horizon sky and other clouds.
        vec3 amb = mix(lSky, vec3(dot(lSky, vec3(0.2126, 0.7152, 0.0722))), 0.25) * 1.15;
        vec3 lGnd = vec3(dot(uGround.xyz, vec3(0.2126, 0.7152, 0.0722))) * (eSun * max(sun.y, 0.0) + eSky) / PI;
        float fogVar = -1.0;
        float ext = uCloudLayer.z;
        float jitter = fract(ign(hp) + 0.61803399 * uMarch2.z);
        float t = tA + jitter * clamp(tA * uMarch.z, uMarch.w, uMarch2.x);
        int steps = int(uMarch.x), lsteps = int(uMarch.y);
        bool wasEmpty = true;
        for (int i = 0; i < steps; ++i) {
            if (t > tB || T < 0.05) break;
            // Steps grow with distance, capped below the cloud size.
            float ds = clamp(t * uMarch.z, uMarch.w, uMarch2.x);
            vec3 p = dir * t;
            float lod = max(0.0, log2(max(t * uMarch3.y, 1e-6)));
            float hf;
            float d = cloudDensity(p, cloudHeight(p), lod, t < 600.0 ? 2 : 1, t, hf);
            if (d <= 0.0) {
                t += ds * uMarch2.w;
                wasEmpty = true;
                continue;
            }
            if (wasEmpty && uMarch2.w > 1.0) {
                // Entered a cloud after coarse empty steps: back off and continue finely (Schneider 2015).
                wasEmpty = false;
                t = max(tA, t - ds * (uMarch2.w - 1.0));
                continue;
            }
            float tauL = 0.0, lt = 0.0, seg = uMarch3.x;
            // Deep and distant samples contribute little: fewer light samples there.
            int nl = T < 0.5 ? 1 : (t < 1800.0 ? lsteps : min(lsteps, 2));
            for (int j = 0; j < nl; ++j) {
                vec3 pl = p + sun * (lt + 0.5 * seg);
                float hl;
                tauL += cloudDensity(pl, cloudHeight(pl), lod + float(j), 0, t, hl) * seg;
                lt += seg;
                seg *= 2.6;
            }
            tauL *= ext;
            // In-scattering probability: thin outer parts and crevices look darker with the sun behind the viewer.
            float powder = 1.0 - (0.35 - 0.3 * max(cosT, 0.0)) * exp(-d * 3.0);
            // Multi-octave multiple scattering (Wrenninge 2013): attenuation, contribution and eccentricity fall
            // per octave.
            vec3 S = eCloud * powder *
                         (exp(-tauL) * ph0 + 0.6 * exp(-0.3 * tauL) * ph1 + 0.55 * exp(-0.07 * tauL) * ph2) +
                     amb * (0.3 + 0.8 * clamp(hf * 1.3, 0.0, 1.0)) * (1.15 - 0.35 * min(d, 1.0)) +
                     lGnd * (1.0 - clamp(hf * 2.0, 0.0, 1.0)) * 0.35;
            if (t < 220.0) {
                // Inside or right next to a cloud: the many scattering orders make a bright, softly varying fog.
                if (fogVar < 0.0) {
                    vec3 fp = vec3(uCloudNoiseP.x, uCloudLayer.w, uCloudNoiseP.y) + dir * 130.0;
                    fogVar = textureLod(uCloudNoise, fp * uCloudNoiseP.z, 1.0).r;
                }
                float k = (1.0 - t / 220.0) * (0.55 + 0.9 * fogVar) * (1.0 + 0.25 * cosT + 0.25 * dir.y);
                S += (eCloud * max(sun.y, 0.1) * 0.11 + amb * 0.25) * k;
            }
            float Ts = exp(-d * ext * ds);
            float a = T * (1.0 - Ts);
            L += S * a;  // single-scattering albedo 1: integral of T sigma_s S over the step (Hillaire 2016)
            wsum += a;
            tsum += a * t;
            T *= Ts;
            if (front < 0.0 && T < 0.8) front = t;
            t += ds;
        }
    }
    float opacity = min((1.0 - T) / 0.95, 1.0);  // the early exit must not leave the sun bleeding through
    float depth = front > 0.0 ? front : (wsum > 1e-5 ? tsum / wsum : tMax);
    if (opacity > 0.0) {
        vec4 ap = aerialPerspective(dir * depth);
        L = L * ap.a + ap.rgb * uSunDir.w * opacity;
        // Stronger aerial perspective for the far field (haze below the cloud base), then dissolve at the horizon.
        float mistAmount = 1.0 - exp(-max(depth - 5000.0, 0.0) / 14000.0);
        vec3 mist = skyRadiance(normalize(vec3(dir.x, max(dir.y, 0.02), dir.z))) * uSunDir.w;
        L = mix(L, mist * opacity, mistAmount);
        float haze = smoothstep(0.55 * tMax, tMax, depth);
        L *= 1.0 - haze;
        opacity *= 1.0 - haze;
    }
    if (opacity < 1.0) {
        vec4 ci = cirrus(dir, eSun, lSky);
        L += ci.rgb * (1.0 - opacity);
        if (opacity < 0.05 && ci.a > opacity) depth = tMax;
        opacity += ci.a * (1.0 - opacity);
    }
    oColor = encodeCloudColor(vec4(L, opacity));
    oDepth = encodeCloudDepth(depth);
}
)GLSL";

const char* const kCloudResolveFS = R"GLSL(
uniform mediump sampler2D uCur;
uniform highp sampler2D uCurDepth;
uniform mediump sampler2D uHist;
uniform highp sampler2D uHistDepth;
uniform mat4 uPrevViewProj;
uniform vec4 uCamDelta;   // xyz = camera(now) - camera(prev) relative to the cloud field [m], w = 1 if history valid
uniform vec4 uLow;        // xy = history size [px], zw = previous history size / allocated size
uniform vec4 uChecker;    // xy = this frame's traced sub-pixel, z = rays-to-history scale, w = history weight at
                          // freshly traced pixels
uniform vec4 uRaySize;    // xy = traced size [px], zw = 1 / allocated ray target size
layout(location = 0) out vec4 oColor;
layout(location = 1) out vec4 oDepth;
void main() {
    ivec2 ip = ivec2(gl_FragCoord.xy);
    int sc = int(uChecker.z);
    ivec2 lim = ivec2(uRaySize.xy) - 1;
    ivec2 cp = min(ip / sc, lim);
    bool fresh = sc == 1 || all(equal(ip - cp * sc, ivec2(uChecker.xy)));
    ivec2 n0 = clamp(cp + ivec2(1, 0), ivec2(0), lim), n1 = clamp(cp - ivec2(1, 0), ivec2(0), lim);
    ivec2 n2 = clamp(cp + ivec2(0, 1), ivec2(0), lim), n3 = clamp(cp - ivec2(0, 1), ivec2(0), lim);
    vec4 c = decodeCloudColor(texelFetch(uCur, cp, 0));
    vec4 c0 = decodeCloudColor(texelFetch(uCur, n0, 0)), c1 = decodeCloudColor(texelFetch(uCur, n1, 0));
    vec4 c2 = decodeCloudColor(texelFetch(uCur, n2, 0)), c3 = decodeCloudColor(texelFetch(uCur, n3, 0));
    vec4 mn = min(c, min(min(c0, c1), min(c2, c3))), mx = max(c, max(max(c0, c1), max(c2, c3)));
    if (mx.a < 0.004) {
        // Clear sky all around: the history clamp would give the same result, so skip it.
        oColor = encodeCloudColor(vec4(0.0));
        oDepth = encodeCloudDepth(60000.0);
        return;
    }
    float curA = c.a;
    float d = decodeCloudDepth(texelFetch(uCurDepth, cp, 0));
    // Partial coverage: take the nearest cloud around (empty rays report the maximum distance).
    if (mn.a < 0.9 && (!fresh || curA <= 0.02))
        d = min(d, min(min(decodeCloudDepth(texelFetch(uCurDepth, n0, 0)), decodeCloudDepth(texelFetch(uCurDepth, n1, 0))),
                       min(decodeCloudDepth(texelFetch(uCurDepth, n2, 0)), decodeCloudDepth(texelFetch(uCurDepth, n3, 0)))));
    vec4 slack = (mx - mn) * 0.35;
    mn -= slack;
    mx += slack;
    // Without usable history a stale pixel takes the bilinear value of this frame's rays.
    if (!fresh) {
        vec2 rp = clamp((vec2(ip) - uChecker.xy) / float(sc) + 0.5, vec2(0.5), uRaySize.xy - 0.5);
        c = decodeCloudColor(texture(uCur, rp * uRaySize.zw));
    }
    vec3 dir = cloudRayDir((vec2(ip) + 0.5) / uLow.xy);
    float dr = c.a > 0.02 ? d : 20000.0;
    vec4 clip = uPrevViewProj * vec4(dir * dr + uCamDelta.xyz, 1.0);
    if (uCamDelta.w > 0.0 && clip.w > 1e-3) {
        vec2 puv = clip.xy / clip.w * 0.5 + 0.5;
        if (all(greaterThanEqual(puv, vec2(0.0))) && all(lessThanEqual(puv, vec2(1.0)))) {
            vec4 raw = decodeCloudColor(texture(uHist, puv * uLow.zw));
            vec4 h = clamp(raw, mn, mx);  // neighbourhood clamp rejects disocclusions: no ghosting
            float hd = decodeCloudDepth(texture(uHistDepth, puv * uLow.zw));
            float w = fresh ? uChecker.w : 0.92;
            c = mix(c, fresh ? h : mix(raw, h, 0.7), fresh ? w : 1.0);
            // Never blend a cloud distance with the empty-sky distance: the result would sit behind the terrain.
            // At partial coverage keep the nearer one, so that no edge pixel drops behind the terrain.
            if (h.a > 0.02) d = fresh && curA > 0.02 && hd < 29000.0 ? mix(d, hd, w) : min(hd, mn.a < 0.9 ? d : hd);
        }
    }
    oColor = encodeCloudColor(c);
    oDepth = encodeCloudDepth(d);
}
)GLSL";

const char* const kCloudCompositeFS = R"GLSL(
uniform mediump sampler2D uHist;
uniform highp sampler2D uHistDepth;
uniform vec4 uLow;  // zw = history size / allocated size
layout(location = 0) out vec4 oColor;
void main() {
    vec2 uv = gl_FragCoord.xy * uViewport.zw;
    vec4 c = decodeCloudColor(texture(uHist, uv * uLow.zw));
    if (c.a < 0.004) discard;
    float d = decodeCloudDepth(texture(uHistDepth, uv * uLow.zw));
    if (c.a < 0.97 || d > 20000.0) {
        // Edge pixel: the nearest depth texel may be empty sky, which would fail the depth test in a stair step.
        ivec2 size = textureSize(uHistDepth, 0);
        vec2 st = uv * uLow.zw * vec2(size) - 0.5;
        ivec2 i0 = max(ivec2(floor(st)), ivec2(0));
        ivec2 i1 = min(i0 + 1, size - 1);
        d = min(d, min(min(decodeCloudDepth(texelFetch(uHistDepth, i0, 0)), decodeCloudDepth(texelFetch(uHistDepth, i1, 0))),
                       min(decodeCloudDepth(texelFetch(uHistDepth, ivec2(i1.x, i0.y), 0)),
                           decodeCloudDepth(texelFetch(uHistDepth, ivec2(i0.x, i1.y), 0)))));
    }
    vec4 clip = finalizeClip(uViewProj * vec4(cloudRayDir(uv) * d, 1.0));
    float z = clip.z / clip.w;
#ifdef DEPTH_REVERSED
    gl_FragDepth = clamp(z, 0.0, 1.0);
#else
    gl_FragDepth = uDepth.z + uDepth.w * clamp(z * 0.5 + 0.5, 0.0, 1.0);
#endif
    // Half an 8-bit step of noise hides banding in the soft gradients.
    vec3 col = finalizeColor(c.rgb / c.a, 1.0).rgb;
    col = max(col + (ign(gl_FragCoord.xy) - 0.5) / 512.0, 0.0);
    oColor = vec4(col * c.a, c.a);
}
)GLSL";

}  // namespace trike::render::clouds
