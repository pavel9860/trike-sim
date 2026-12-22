layout(location = 0) in vec3 aPos;
layout(location = 1) in vec4 aNrm;
layout(location = 2) in vec2 aUv;
layout(location = 3) in vec4 aCol;
layout(location = 4) in vec4 aMat;
uniform mat4 uModelA;
uniform mat4 uModelB;
out vec3 vPos;
out vec3 vNrm;
out vec2 vUv;
out vec4 vCol;
out vec4 vMat;
out vec3 vLocal;
void main() {
    float w = aMat.w;
    vec3 pA = (uModelA * vec4(aPos, 1.0)).xyz, pB = (uModelB * vec4(aPos, 1.0)).xyz;
    vPos = mix(pA, pB, w);
    vNrm = mix(mat3(uModelA) * aNrm.xyz, mat3(uModelB) * aNrm.xyz, w);
    vUv = aUv;
    vCol = aCol;
    vMat = aMat;
    vLocal = aPos;
    gl_Position = finalizeClip(uViewProj * vec4(vPos, 1.0));
}
