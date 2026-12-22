uniform sampler2D uCur;
uniform sampler2D uCurDepth;
uniform sampler2D uHist;
uniform sampler2D uHistDepth;
uniform mat4 uPrevViewProj;
uniform vec4 uCamDelta;   // xyz = camera(now) - camera(prev), render frame [m]; w = history weight (0 = reset)
uniform vec4 uLow;        // xy = history size [px], zw = uv scale (size / allocated size)
uniform vec4 uChecker;    // xy = this frame's traced sub-pixel, z = rays-to-history scale (1 or 2), w = weight of
                          // history at freshly traced pixels
uniform vec2 uRaySize;
in vec2 vUv;
layout(location = 0) out vec4 oColor;
layout(location = 1) out vec4 oDepth;
void main() {
    ivec2 ip = ivec2(gl_FragCoord.xy);
    int sc = int(uChecker.z);
    ivec2 cp = ip / sc;
    ivec2 lim = ivec2(uRaySize) - 1;
    cp = min(cp, lim);
    bool fresh = sc == 1 || all(equal(ip - cp * sc, ivec2(uChecker.xy)));
    vec4 c = decodeCloudColor(texelFetch(uCur, cp, 0));
    float d = decodeCloudDepth(texelFetch(uCurDepth, cp, 0));
    vec4 mn = c, mx = c;
    const ivec2 kCross[4] = ivec2[4](ivec2(1, 0), ivec2(-1, 0), ivec2(0, 1), ivec2(0, -1));
    for (int k = 0; k < 4; ++k) {
        vec4 n = decodeCloudColor(texelFetch(uCur, clamp(cp + kCross[k], ivec2(0), lim), 0));
        mn = min(mn, n);
        mx = max(mx, n);
    }
    vec2 uv = (vec2(ip) + 0.5) / uLow.xy;
    vec3 dir = cloudRayDir(uv);
    float dr = c.a > 0.02 ? d : 20000.0;
    vec4 clip = uPrevViewProj * vec4(dir * dr + uCamDelta.xyz, 1.0);
    if (uCamDelta.w > 0.0 && clip.w > 1e-3) {
        vec2 puv = clip.xy / clip.w * 0.5 + 0.5;
        if (all(greaterThanEqual(puv, vec2(0.0))) && all(lessThanEqual(puv, vec2(1.0)))) {
            vec4 h = clamp(decodeCloudColor(texture(uHist, puv * uLow.zw)), mn, mx);
            float hd = decodeCloudDepth(texture(uHistDepth, puv * uLow.zw));
            float w = fresh ? uChecker.w : 1.0;
            if (c.a > 0.02 && h.a > 0.02) d = mix(d, hd, w);
            else if (h.a > 0.02) d = hd;
            c = mix(c, h, w);
        }
    }
    oColor = encodeCloudColor(c);
    oDepth = encodeCloudDepth(d);
}
