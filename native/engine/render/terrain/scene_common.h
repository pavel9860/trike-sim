// State shared by the landscape features: quality settings, the height/sun-visibility textures every landscape
// shader reads, the GLSL chunk with domain maths, shadows and foliage lighting, and the hook through which the
// frame owner adds cloud / aircraft shadows.
#pragma once
#include <string>

#include "render/renderer.h"

namespace trike::render {

struct SceneQuality {
    Quality tier = Quality::Medium;
    int gridDim = 16;            // CDLOD quads per node side
    float lodRange0 = 900.0f;    // raised if needed to stay crack free
    int shadowSize = 1536;
    float shadowRadius = 120.0f;  // [m]
    int shadowTaps = 4;
    float treeMeshDist = 80.0f;   // near trees are meshes, farther ones impostors [m]
    float treeThinDist = 1300.0f; // beyond this a random subset of trees is drawn, each wider
    float treeFarDist = 4500.0f;
    float extraTrees = 3.0f;      // render-only trees added per forest sample
    int maxImpostors = 36000;
    int impostorFrames = 8, impostorPx = 64;
    int detailSize = 512;
    float anisotropy = 4.0f;
    bool grass = true;            // 3D grass near the camera

    static SceneQuality preset(Quality q);
};

// Direct-sun factor contributed by other modules (cumulus and aircraft shadows). glsl() must define
// `float sceneShadow(vec3 p)` (p camera-relative render frame). Its samplers use texture unit 11 only and its
// uniform blocks binding 3 (the landscape uses no uniform blocks besides Frame).
class ISceneShadow {
public:
    virtual ~ISceneShadow() = default;
    virtual const char* glsl() const = 0;
    virtual void setup(gl::Program& p) = 0;                        // once after linking
    virtual void apply(gl::StateCache& s, gl::Program& p) = 0;     // before draws; p is current
};

namespace land {

enum Unit { kUnitHeight, kUnitOuterHeight, kUnitSunVis, kUnitLandcover, kUnitNormal, kUnitOuterNormal, kUnitMacro,
            kUnitOuterAlbedo, kUnitDetail, kUnitShadow, kUnitNoise, kUnitHook };

struct Shared {
    // Textures (owned elsewhere).
    GLuint height = 0, outerHeight = 0, sunVis = 0, noise = 0, shadow = 0;
    float domain[4] = {0, 0, 1, 1}, hScale[4] = {0, 1, 1, 1};
    // Per frame.
    float camDom[4] = {0, 0, 0, 0};
    float camH = 0.0f;
    double camU = 0.0, camV = 0.0;
    Mat4 shadowMatrix;
    float shadowParams[4] = {0, 0, 0, 0};
    ISceneShadow* hook = nullptr;
    bool logDepth = false;

    // Builds a program with the common chunk in both stages; binds the common sampler units.
    bool build(gl::Program& p, const char* name, const char* vs, const char* fs, const char* defines,
               std::string* log) const;
    // Makes p current and sets the common uniforms and textures.
    void use(gl::StateCache& s, gl::Program& p) const;
};

}  // namespace land
}  // namespace trike::render
