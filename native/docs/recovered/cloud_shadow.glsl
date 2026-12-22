layout(std140) uniform CloudShadow {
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
    vec2 w = texture(uCloudShadowMap, (q.xz - uCsMap.xy) * uCsMap.z + 0.5).rg;
    float tau = w.r * w.g * uCsLayer.y * uCsLayer.z * uCsParams.x / max(uSunDir.y, 0.1);
    return max(exp(-tau), uCsParams.y);
}
