uniform highp sampler2DShadow uShadowMap;
uniform highp mat4 uShadowMatrix;
uniform vec4 uShadowParams;  // x = 1/size, y = normal offset [m], z = active, w = PCF taps
float shadowFactor(vec3 p, vec3 n, float ndl) {
    if (uShadowParams.z < 0.5) return 1.0;
    vec4 s = uShadowMatrix * vec4(p + n * (uShadowParams.y * (1.0 - 0.5 * ndl)), 1.0);
    vec2 e = abs(s.xy * 2.0 - 1.0);
    float fade = clamp((max(e.x, e.y) - 0.8) * 5.0, 0.0, 1.0);
    if (fade >= 1.0 || s.z >= 1.0) return 1.0;
    float v;
    if (uShadowParams.w > 1.5) {
        float o = 0.75 * uShadowParams.x;
        v = 0.25 * (texture(uShadowMap, vec3(s.xy + vec2(-o, -o), s.z)) + texture(uShadowMap, vec3(s.xy + vec2(o, -o), s.z)) +
                    texture(uShadowMap, vec3(s.xy + vec2(-o, o), s.z)) + texture(uShadowMap, vec3(s.xy + vec2(o, o), s.z)));
    } else {
        v = texture(uShadowMap, s.xyz);
    }
    return mix(v, 1.0, fade);
}
