// Program assembly: header + global defines + extra defines + shared chunks + stage body.
// Every program built here sees (both stages): Frame UBO, finalizeClip/logDepthFragment, finalizeColor and friends,
// and the atmosphere helpers (skyRadiance, sunIlluminance, skyIrradiance, aerialPerspective, ...).
#pragma once
#include <string>

#include "render/gl/objects.h"

namespace trike::render::shaderlib {

// Reserved bindings: uniform block 0 = Frame, texture units 12..15 = atmosphere LUTs (bound by the renderer).
// Features use units 0..11 and uniform block bindings >= 1.
constexpr int kFrameBinding = 0;
constexpr int kFirstReservedUnit = 12;
constexpr int kUnitTransmittance = 12;
constexpr int kUnitMultiScat = 13;
constexpr int kUnitSkyView = 14;
constexpr int kUnitAerial = 15;

enum class Snippet { Header, FrameUbo, Depth, PostCommon, AtmoCommon, AtmoIntegrate, FullscreenVS };
const char* snippet(Snippet s);

// Defines applied to every program (set by Renderer::init: DEPTH_REVERSED / DEPTH_LOG, OUTPUT_HDR).
void setGlobalDefines(const std::string& defines);
const std::string& globalDefines();

// integrator: also include the in-shader scattering integrator (LUT passes). Binds the Frame block and the
// atmosphere samplers. On failure the compile/link log is appended to *log.
bool buildProgram(gl::Program& p, const char* name, const char* vsBody, const char* fsBody,
                  const char* extraDefines = "", std::string* log = nullptr, bool integrator = false);

struct NamedProgram {
    const char* name;
    const char* vs;
    const char* fs;
    bool integrator;
};
const NamedProgram* programs(int* count);  // the foundation's own programs

// Simple lit mesh (location 0 camera-relative position [m], 1 normal; uniform vec3 uAlbedo), two-sided, with sun,
// sky irradiance and aerial perspective. Used by tests and debug drawing.
extern const char* const kTestMeshVS;
extern const char* const kTestMeshFS;

}  // namespace trike::render::shaderlib
