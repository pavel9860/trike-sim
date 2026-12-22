// Volumetric fair-weather cumulus: weather maps from the simulated cloud list, tiling Perlin-Worley noise, a
// reduced-resolution ray march with checkerboard temporal reconstruction, composite in the Transparent pass and
// the cloud-shadow seam (cloud_shaders.h). Per frame: update(dt), then between beginFrame and endFrame prepare().
// No allocation per frame.
#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>

#include "core/math.h"
#include "render/clouds/cloud_shaders.h"
#include "render/clouds/weather_map.h"
#include "render/renderer.h"
#include "sim/env/thermals.h"

namespace trike::render::clouds {

struct CloudFieldInput {
    const CumulusCloud* clouds = nullptr;  // copied by setField
    size_t count = 0;
    double baseMsl = 1500.0;    // condensation level [m]
    double periodM = 20000.0;   // the field repeats with this period
    Vec3 windNed;               // drift of the field [m/s]
    bool present = false;       // false: no cumulus (dry air)
};

struct CloudSettings {
    int steps = 52;        // view-ray samples
    int lightSteps = 3;    // samples toward the sun per lit sample
    int div = 2;           // history resolution = render size / div
    bool checker = true;   // trace one of 2x2 history pixels per frame
    float stepGrowth = 0.019f;  // step length / distance
    float minStepM = 17.0f;
    float maxStepM = 240.0f;
    float emptyStep = 2.0f;     // step factor outside clouds
    float maxDistanceM = 30000.0f;
    float cirrus = 0.36f;       // opacity of the high layer, 0 = off
    static CloudSettings preset(Quality q);
};

class CloudRenderer final : public IRenderFeature {
public:
    CloudRenderer(Quality q, uint32_t seed);

    const char* name() const override { return "clouds"; }
    uint32_t passMask() const override { return passBit(Pass::Transparent); }
    bool init(Renderer& r, std::string* log) override;
    void draw(const FrameContext& ctx) override;
    void resize(Renderer& r) override;
    void onContextLost() override;

    void setField(const CloudFieldInput& f);
    void update(double dt);  // wind drift
    void prepare(Renderer& r, const Camera& camera);  // off-screen march and temporal resolve
    void resetHistory() { historyValid_ = false; }
    void setSettings(const CloudSettings& s);
    const CloudSettings& settings() const { return s_; }

    // Binds the CloudShadow block and its map (see cloud_shaders.h).
    void bindShadow(gl::StateCache& state) const;

    bool ldr() const { return ldr_; }  // 8-bit history (no half-float render targets)
    int rayWidth() const { return rayW_; }
    int rayHeight() const { return rayH_; }
    int lowWidth() const { return lowW_; }
    int lowHeight() const { return lowH_; }
    double lastMarchMs() const { return timer_.ms(kTimerMarch); }
    double lastResolveMs() const { return timer_.ms(kTimerResolve); }
    double lastPrepareGpuMs() const { return timer_.frameMs(); }

private:
    static constexpr int kTimerMarch = 0, kTimerResolve = 1, kUboRing = 3;
    static constexpr int kMapSize = 256;
    struct Map {
        WeatherMap cpu;
        gl::Texture tex;
        double fieldTime = 0.0;  // time of the positions it was built from
        double builtAt = -1e9;
        bool dirty = true;
    };
    bool allocTargets(Renderer& r);
    void updateMaps(const Camera& camera);
    void rebuild(Map& m, double camX, double camZ);
    void writeShadowBlock(const Camera& camera);

    CloudSettings s_;
    uint32_t seed_;
    std::vector<CumulusCloud> clouds_;
    std::vector<uint8_t> noiseData_;
    double baseMsl_ = 1500.0, periodM_ = 20000.0, depthM_ = 300.0;
    double windX_ = 0.0, windZ_ = 0.0;  // render frame [m/s]
    double time_ = 0.0, fieldTime_ = 0.0;
    double driftX_ = 0.0, driftZ_ = 0.0;  // accumulated, for the noise
    bool present_ = false, haveField_ = false;

    Map near_, far_;
    gl::Texture noise_;
    gl::Program march_, resolve_, composite_;
    gl::Texture rayColor_, rayDepth_, histColor_[2], histDepth_[2];
    gl::Framebuffer rayFbo_, histFbo_[2];
    gl::Buffer shadowUbo_[kUboRing];
    gl::PassTimer timer_;
    Renderer* renderer_ = nullptr;
    GLuint vao_ = 0;

    int uboIndex_ = 0, histIndex_ = 0;
    uint32_t frame_ = 0;
    int allocLowW_ = 0, allocLowH_ = 0, allocRayW_ = 0, allocRayH_ = 0;
    int lowW_ = 0, lowH_ = 0, rayW_ = 0, rayH_ = 0, prevLowW_ = 0, prevLowH_ = 0;
    bool ldr_ = false, ready_ = false, historyValid_ = false, drawable_ = false;
    Mat4 prevViewProj_;
    Vec3 prevPos_{};
    double prevDriftX_ = 0.0, prevDriftZ_ = 0.0;
};

}  // namespace trike::render::clouds
