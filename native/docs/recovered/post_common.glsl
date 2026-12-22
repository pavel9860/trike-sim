// Narkowicz 2016 ACES filmic fit (input pre-exposed, 1.0 -> ~0.8).
vec3 acesFitted(vec3 x) { return clamp((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14), 0.0, 1.0); }
vec3 linearToSrgb(vec3 c) {
    c = clamp(c, 0.0, 1.0);
    return mix(c * 12.92, 1.055 * pow(c, vec3(1.0 / 2.4)) - 0.055, step(vec3(0.0031308), c));
}
// Interleaved gradient noise (Jimenez 2014).
float ign(vec2 p) { return fract(52.9829189 * fract(dot(p, vec2(0.06711056, 0.00583715)))); }
// Scene-pass output: exposed HDR -> render target encoding (HDR float target or tone-mapped sRGB8 target).
vec4 finalizeColor(vec3 exposed, float alpha) {
#ifdef OUTPUT_HDR
    return vec4(min(exposed, vec3(60000.0)), alpha);
#else
    return vec4(acesFitted(exposed), alpha);
#endif
}
