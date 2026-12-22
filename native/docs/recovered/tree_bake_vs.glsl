layout(location = 0) in vec4 aVert;
uniform vec4 uBakeDir;   // xyz frame direction (towards the viewer), w = species
out vec3 vN;
out vec3 vAlb;
void main() {
    int sp = int(uBakeDir.w + 0.5);
    vec3 p, n;
    treeLocal(aVert, sp, p, n);
    vec3 r, u;
    frameBasis(uBakeDir.xyz, r, u);
    vec3 q = p - vec3(0.0, 0.5, 0.0);
    vN = n;
    vAlb = aVert.w < 0.5 ? vec3(0.12, 0.09, 0.06) : uCrownColor[sp].rgb * (0.7 + 0.3 * aVert.z);
    gl_Position = vec4(dot(q, r) / 0.7, dot(q, u) / 0.7, -dot(q, uBakeDir.xyz) / 0.8, 1.0);
}
