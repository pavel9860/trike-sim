in vec3 vDir;
layout(location = 0) out vec4 oColor;
void main() {
    vec3 dir = normalize(vDir);
    float r = uAtmo.z, Rg = uAtmo.x;
    vec3 L = skyRadiance(dir);
    float mu = dir.y;
    if (rayHitsGround(r, mu)) {
        float t = raySphereNear(r, mu, Rg);
        vec3 n = normalize(vec3(0.0, r, 0.0) + dir * t);
        float mus = dot(n, uSunDir.xyz);
        vec3 tview = transmittanceToTop(Rg, dot(n, -dir)) / max(transmittanceToTop(r, -mu), vec3(1e-6));
        vec3 tsun = rayHitsGround(Rg, mus) ? vec3(0.0) : transmittanceToTop(Rg, mus);
        L += tview * tsun * max(mus, 0.0) * uGround.xyz / PI;
    } else {
        float c = dot(dir, uSunDir.xyz);
        float cr = cos(uAtmo.w);
        float fw = max(fwidth(c), 1e-7);
        float disk = smoothstep(cr - fw, cr + fw, c);
        L += sunTransmittance() * disk / (PI * uAtmo.w * uAtmo.w);
    }
    oColor = finalizeColor(L * uSunDir.w, 1.0);
}
