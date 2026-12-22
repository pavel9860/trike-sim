uniform sampler2D uWaterNormal;
uniform vec4 uWaterParams;  // x = time [s], y = wave strength, z = wind dir x, w = wind dir y
in vec3 vPos;
in vec2 vUv;
in vec2 vFlow;
layout(location = 0) out vec4 oColor;
const vec3 kAbsorb = vec3(0.26, 0.057, 0.012) + vec3(0.12);  // pure water (Pope & Fry 1997) + turbidity [low]
const vec3 kScatter = vec3(0.012, 0.035, 0.040);              // single-scattering colour [low]
void main() {
    float level = vPos.y + uCamH;
    float depth = max(level - heightAt(vUv), 0.0);
    vec2 wp = vUv * uHScale.z;
    float t = uWaterParams.x;
    vec2 drift = vFlow * t + uWaterParams.zw * (0.4 * t);
    vec4 n1 = texture(uWaterNormal, (wp - drift) / 19.0);
    vec4 n2 = texture(uWaterNormal, (vec2(wp.y, -wp.x) - 0.7 * drift) / 7.3);
    vec2 s = ((n1.rg * 2.0 - 1.0) * n1.a + (n2.rg * 2.0 - 1.0) * n2.a * 0.6) * 4.0 * uWaterParams.y;
    float dist = length(vPos);
    s *= 1.0 / (1.0 + dist * 0.0004);
    vec3 n = normalize(vec3(-s.x, 1.0, s.y));
    vec3 v = vPos / max(dist, 1e-3) * -1.0;
    float ndv = max(dot(n, v), 1e-3);
    float F = 0.02 + 0.98 * pow(1.0 - ndv, 5.0);
    vec3 r = reflect(-v, n);
    r.y = max(r.y, 0.01);
    vec3 sky = skyRadiance(normalize(r)) * uSunDir.w;
    vec3 L = uSunDir.xyz;
    vec3 h = normalize(v + L);
    float ndh = max(dot(n, h), 0.0), ndl = max(dot(n, L), 0.0);
    float a2 = 0.0064;
    float dd = ndh * ndh * (a2 - 1.0) + 1.0;
    float D = a2 / (PI * dd * dd);
    float Fs = 0.02 + 0.98 * pow(1.0 - max(dot(h, v), 0.0), 5.0);
    vec3 sunI = sunIlluminance() * sunVisibility(vUv);
    vec3 spec = sunI * (D * Fs * ndl / (4.0 * ndv * max(ndl, 1e-3) + 1e-3)) * ndl;
    vec3 T = exp(-kAbsorb * (2.0 * depth));
    vec3 up = kScatter * (sunI * max(L.y, 0.0) + skyIrradiance(vec3(0.0, 1.0, 0.0))) * (vec3(1.0) - T);
    float k = (1.0 - F) * dot(T, vec3(0.333));
    vec3 col = F * sky + spec + (1.0 - F) * up;
    float shore = smoothstep(0.0, 0.25, depth);
    float foam = (1.0 - smoothstep(0.1, 0.9, depth)) * smoothstep(0.55, 0.75, n1.b * 0.6 + n2.b * 0.4 + 0.15 * sin(t * 0.8 + depth * 6.0));
    foam *= shore;
    col = mix(col, vec3(0.8) / PI * (sunI * max(L.y, 0.0) + skyIrradiance(vec3(0.0, 1.0, 0.0))), foam);
    k = mix(k, 0.0, foam);
    col *= shore;
    k = mix(1.0, k, shore);
    vec4 ap = aerialPerspective(vPos);
    vec3 outc = col * ap.a + (1.0 - k) * ap.rgb * uSunDir.w;
    oColor = finalizeColor(outc, 1.0 - k);
#ifdef FRAG_DEPTH
    gl_FragDepth = logDepthFragment(dot(vPos, uCamFwd.xyz));
#endif
}
