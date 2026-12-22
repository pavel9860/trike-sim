in vec3 vN;
in vec3 vAlb;
layout(location = 0) out vec4 oColor;
void main() {
    float ao = 0.65 + 0.35 * clamp(normalize(vN).y * 0.5 + 0.5, 0.0, 1.0);  // baked sky occlusion [low]
    oColor = vec4(vAlb * ao * 1.4, 1.0);
}
