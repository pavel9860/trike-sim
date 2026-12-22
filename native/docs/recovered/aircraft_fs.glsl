layout(location = 0) out vec4 oColor;
void main() {
    vec3 albedo = srgbToLinear(vCol.rgb);
    float rough = max(vMat.x, 0.05), metal = vMat.y;
    int kind = int(vMat.z * 255.0 + 0.5);
    vec3 N = normalize(vNrm);
    vec3 V = normalize(-vPos);
    vec3 L = uSunDir.xyz;
    float sail = 0.0;
    if (kind == 1) {
        sail = 1.0;
        float s = abs(vUv.x), xi = abs(vUv.y);
        bool upper = vUv.y > 0.0;
        vec3 accent = srgbToLinear(vec3(0.10, 0.20, 0.52));
        vec3 accent2 = srgbToLinear(vec3(0.82, 0.12, 0.10));
        if (upper) {
            albedo = mix(albedo, accent, (1.0 - smoothstep(0.085, 0.095, xi)) * uParams.x);   // LE pocket
            albedo = mix(albedo, accent2, smoothstep(0.78, 0.785, s) * (1.0 - smoothstep(0.86, 0.865, s)) *
                                          step(0.095, xi) * uParams.x);                            // tip stripe
        } else {
            albedo *= 0.92;
        }
        float d = abs(fract(s * 10.0 + 0.5) - 0.5) * 0.1;                                          // batten pockets
        float batt = lineAA(d, 0.0035) * step(0.07, xi) * step(xi, 0.93) * step(0.02, s);
        albedo *= 1.0 - (upper ? 0.30 : 0.18) * batt;
        albedo *= 1.0 - 0.35 * lineAA(s, 0.006);                                                    // keel pocket
    }
    float sh = cloudShadow(vPos) * trikeShadow(vPos) * extShadow(vPos);
    vec3 Esun = sunIlluminance() * sh;
    float NoL = max(dot(N, L), 0.0), NoV = max(dot(N, V), 1e-3);
    vec3 H = normalize(L + V);
    float NoH = max(dot(N, H), 0.0), VoH = max(dot(V, H), 0.0);
    float a = rough * rough;
    vec3 F0 = mix(vec3(0.04), albedo, metal);
    vec3 F = F0 + (1.0 - F0) * pow(1.0 - VoH, 5.0);
    vec3 diff = albedo * (1.0 - metal) / PI;
    vec3 col = (diff * (1.0 - F) + F * dGgx(NoH, a) * vSmith(NoV, NoL, a)) * Esun * NoL;
    col += diff * skyIrradiance(N);
    col += envRadiance(reflect(-V, N)) * envBrdfApprox(F0, rough, NoV) * (kind == 2 ? 0.3 : 1.0);
    if (sail > 0.5) {
        float back = max(dot(-N, L), 0.0);               // sun on the other side of the cloth [low] 0.3 transmission
        col += albedo * 0.3 * back * sunIlluminance() * cloudShadow(vPos) * extShadow(vPos) / PI;
    }
    if (kind == 4) col = col * 0.6 + envRadiance(reflect(-V, N)) * 0.08;   // visor
    oColor = finalizeColor(applyAerialPerspective(col, vPos), 1.0);
#ifdef DEPTH_LOG
    gl_FragDepth = logDepthFragment(dot(vPos, uCamFwd.xyz));
#endif
}
