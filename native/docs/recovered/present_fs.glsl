precision mediump float;
uniform sampler2D uScene;
uniform vec4 uScale;  // xy = uv scale (render size / allocated size), zw = max uv
in vec2 vUv;
layout(location = 0) out vec4 oColor;
void main() {
    vec2 uv = min(vUv * uScale.xy, uScale.zw);
    vec3 c = texture(uScene, uv).rgb;
#ifdef OUTPUT_HDR
    c = acesFitted(c);
#endif
    vec3 s = linearToSrgb(c);
    float d = (ign(gl_FragCoord.xy) + ign(gl_FragCoord.xy + vec2(17.0, 59.0)) - 1.0) * uPost.w / 255.0;
    oColor = vec4(s + vec3(d), 1.0);
}
