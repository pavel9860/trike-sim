uniform sampler2D uHist;
uniform sampler2D uHistDepth;
uniform vec4 uLow;   // zw = uv scale (low size / allocated low size)
layout(location = 0) out vec4 oColor;
void main() {
    vec2 uv = gl_FragCoord.xy * uViewport.zw;
    vec4 c = decodeCloudColor(texture(uHist, uv * uLow.zw));
    if (c.a < 0.004) discard;
    float d = decodeCloudDepth(texture(uHistDepth, uv * uLow.zw));
    vec4 clip = finalizeClip(uViewProj * vec4(cloudRayDir(uv) * d, 1.0));
    float z = clip.z / clip.w;
#ifdef DEPTH_REVERSED
    gl_FragDepth = clamp(z, 0.0, 1.0);
#else
    gl_FragDepth = clamp(z * 0.5 + 0.5, 0.0, 1.0);
#endif
    vec3 col = c.rgb / c.a;
    oColor = vec4(finalizeColor(col, 1.0).rgb * c.a, c.a);
}
