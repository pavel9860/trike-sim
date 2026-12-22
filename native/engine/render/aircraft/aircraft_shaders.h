// GLSL of the trike: lit paint/metal/cloth surfaces, propeller blur disc, shadow-map pass and the analytic shadow
// that the trike casts onto other surfaces.
#pragma once

namespace trike::render::aircraft::shaders {

extern const char* const kVS;
extern const char* const kCommonFS;  // needs cloudShadow() and trikeShadow() before it
extern const char* const kSurfaceFS;
extern const char* const kDiscFS;
extern const char* const kShadowVS;
extern const char* const kShadowFS;
extern const char* const kTrikeShadow;  // float trikeShadow(vec3 cameraRelativePos)

}  // namespace trike::render::aircraft::shaders
