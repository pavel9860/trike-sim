// Stage bodies of the programs owned by the render foundation (assembled by shaderlib::buildProgram).
#pragma once

namespace trike::render::shaders {

extern const char* const kSkyVS;
extern const char* const kSkyFS;
extern const char* const kSkyViewFS;  // needs the integrator chunk
extern const char* const kAerialFS;   // needs the integrator chunk
extern const char* const kPresentFS;

}  // namespace trike::render::shaders
