#include "render/shaders/shader_lib.h"

#include "render/shaders/builtin.h"
#include "render/shaders/chunks.h"

namespace trike::render::shaderlib {
namespace {
std::string& defines() {
    static std::string d;
    return d;
}
}  // namespace

const char* const kTestMeshVS = R"GLSL(
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
out vec3 vPos;
out vec3 vN;
void main() {
    vPos = aPos;
    vN = aNormal;
    gl_Position = finalizeClip(uViewProj * vec4(aPos, 1.0));
}
)GLSL";

const char* const kTestMeshFS = R"GLSL(
uniform vec3 uAlbedo;
in vec3 vPos;
in vec3 vN;
layout(location = 0) out vec4 oColor;
void main() {
    vec3 n = normalize(vN);
    if (dot(n, vPos) > 0.0) n = -n;
    vec3 E = sunIlluminance() * max(dot(n, uSunDir.xyz), 0.0) + skyIrradiance(n);
    oColor = finalizeColor(applyAerialPerspective(uAlbedo / PI * E, vPos), 1.0);
#ifdef DEPTH_LOG
    gl_FragDepth = logDepthFragment(dot(vPos, uCamFwd.xyz));
#endif
}
)GLSL";

const char* snippet(Snippet s) {
    switch (s) {
        case Snippet::Header: return chunks::kHeader;
        case Snippet::FrameUbo: return chunks::kFrameUbo;
        case Snippet::Depth: return chunks::kDepth;
        case Snippet::PostCommon: return chunks::kPostCommon;
        case Snippet::AtmoCommon: return chunks::kAtmoCommon;
        case Snippet::AtmoIntegrate: return chunks::kAtmoIntegrate;
        case Snippet::FullscreenVS: return chunks::kFullscreenVS;
    }
    return "";
}

void setGlobalDefines(const std::string& d) { defines() = d; }
const std::string& globalDefines() { return defines(); }

bool buildProgram(gl::Program& p, const char* name, const char* vsBody, const char* fsBody, const char* extraDefines,
                  std::string* log, bool integrator) {
    const char* parts[2][9];
    int n[2] = {0, 0};
    const char* bodies[2] = {vsBody, fsBody};
    for (int stage = 0; stage < 2; ++stage) {
        auto add = [&](const char* s) { parts[stage][n[stage]++] = s; };
        add(chunks::kHeader);
        add(defines().c_str());
        add(extraDefines ? extraDefines : "");
        add(chunks::kFrameUbo);
        add(chunks::kDepth);
        add(chunks::kPostCommon);
        add(chunks::kAtmoCommon);
        if (integrator) add(chunks::kAtmoIntegrate);
        add(bodies[stage]);
    }
    if (!p.build(parts[0], n[0], parts[1], n[1], log, name)) return false;
    p.bindBlock("Frame", kFrameBinding);
    p.sampler("uTransmittanceLut", kUnitTransmittance);
    p.sampler("uMultiScatLut", kUnitMultiScat);
    p.sampler("uSkyViewLut", kUnitSkyView);
    p.sampler("uAerialLut", kUnitAerial);
    return true;
}

const NamedProgram* programs(int* count) {
    static const NamedProgram k[] = {
        {"sky", shaders::kSkyVS, shaders::kSkyFS, false},
        {"skyview_lut", chunks::kFullscreenVS, shaders::kSkyViewFS, true},
        {"aerial_lut", chunks::kFullscreenVS, shaders::kAerialFS, true},
        {"present", chunks::kFullscreenVS, shaders::kPresentFS, false},
        {"test_mesh", kTestMeshVS, kTestMeshFS, false},
    };
    if (count) *count = static_cast<int>(sizeof k / sizeof k[0]);
    return k;
}

}  // namespace trike::render::shaderlib
