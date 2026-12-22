// GLSL of the volumetric cumulus layer and the seam other features use to receive cloud shadows.
#pragma once

namespace trike::render::clouds {

// Cloud-shadow seam: prepend kCloudShadow to a receiver's fragment shader (after the shaderlib chunks, which give
// uSunDir), bind block "CloudShadow" to kShadowUboBinding and sampler "uCloudShadowMap" to kUnitShadow, call
// CloudRenderer::bindShadow() before drawing, and multiply direct sunlight by cloudShadow(cameraRelativePos).
constexpr int kShadowUboBinding = 3;
constexpr int kUnitShadow = 11;
extern const char* const kCloudShadow;

extern const char* const kCloudCommonFS;  // ray direction and colour/depth encodings (march, resolve, composite)
extern const char* const kCloudMarchFS;
extern const char* const kCloudResolveFS;
extern const char* const kCloudCompositeFS;

}  // namespace trike::render::clouds
