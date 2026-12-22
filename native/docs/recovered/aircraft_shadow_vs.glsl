layout(location = 0) in vec3 aPos;
layout(location = 4) in vec4 aMat;
uniform mat4 uLightVP;
uniform mat4 uModelA;
uniform mat4 uModelB;
void main() {
    vec3 p = mix((uModelA * vec4(aPos, 1.0)).xyz, (uModelB * vec4(aPos, 1.0)).xyz, aMat.w);
    gl_Position = uLightVP * vec4(p, 1.0);
}
