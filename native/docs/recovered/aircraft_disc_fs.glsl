uniform vec2 uDisc;   // x = opacity, y = propeller radius [m]
layout(location = 0) out vec4 oColor;
void main() {
    float r = length(vLocal.yz) / uDisc.y;
    float a = uDisc.x * smoothstep(0.06, 0.14, r) * (1.0 - smoothstep(0.93, 1.0, r)) * (0.55 + 0.45 * r);
    if (a < 0.003) discard;
    vec3 n = normalize(vNrm);
    vec3 albedo = vec3(0.02);
    vec3 col = albedo / PI * (sunIlluminance() * cloudShadow(vPos) * abs(dot(n, uSunDir.xyz)) + skyIrradiance(n))
             + envRadiance(reflect(-normalize(-vPos), n)) * 0.04;
    vec4 c = finalizeColor(applyAerialPerspective(col, vPos), 1.0);
    oColor = vec4(c.rgb * a, a);
}
