// Forward renderer for tile-based GPUs: Frame uniform block, atmosphere LUTs, one scene pass (opaque, sky,
// transparent) with optional HDR and MSAA, present pass (tone map, upscale, dither) and UI. Features plug in through
// IRenderFeature. Usage and rules: docs/render.md.
#pragma once
#include <array>
#include <chrono>
#include <cstdint>
#include <string>
#include <vector>

#include "render/camera.h"
#include "render/gl/caps.h"
#include "render/gl/objects.h"
#include "render/gl/timer.h"
#include "render/headless.h"
#include "render/shaders/shader_lib.h"
#include "render/sky/sky.h"

namespace trike::render {

enum class Quality { Low, Medium, High };
enum class Pass { Opaque, Sky, Transparent, Post, UI };
constexpr int kPassCount = 5;
constexpr int kTimerLuts = kPassCount;  // extra FrameStats::passMs slot
constexpr uint32_t passBit(Pass p) { return 1u << static_cast<uint32_t>(p); }

struct QualitySettings {
    Quality tier = Quality::Medium;
    DepthMode depth = DepthMode::ReversedZ;  // falls back to Logarithmic without EXT_clip_control
    bool hdrTarget = false;                  // float scene target, tone mapped in the present pass
    bool gpuLuts = true;
    int msaaSamples = 1;                     // needs EXT_multisampled_render_to_texture
    float renderScale = 1.0f, minRenderScale = 0.5f, maxRenderScale = 1.0f;
    bool dynamicResolution = false;          // needs a GPU timer
    float targetGpuMs = 11.0f;
    LutConfig lut;

    static QualitySettings preset(Quality q);
};

struct FrameParams {
    Vec3f sunDir{0.3f, 0.8f, 0.52f};  // render frame, towards the sun
    float timeSec = 0.0f;
    bool aerialPerspective = true;
    float ditherLsb = 1.0f;
    float exposureCompensation = 0.0f;  // [EV], positive = brighter
};

struct FrameStats {
    std::array<double, kPassCount + 1> passMs{};  // indexed by Pass, then kTimerLuts
    double frameMs = 0.0;                          // sum of the timed passes
    double cpuFrameMs = 0.0;                       // beginFrame..endFrame wall time
    bool gpuTimer = false;                         // passMs are GPU times (else CPU submit times)
    float ev100 = 0.0f;
    float renderScale = 1.0f;
    int renderW = 0, renderH = 0;
    int drawCalls = 0;
    long long triangles = 0;
};

// std140 mirror of the "Frame" uniform block (frame_ubo chunk).
struct FrameBlock {
    float view[16], proj[16], viewProj[16];
    float camRight[4];  // xyz, w = tan(half horizontal fov)
    float camUp[4];     // xyz, w = tan(half vertical fov)
    float camFwd[4];
    float sunDir[4];    // xyz, w = exposed solar illuminance
    float depth[4];     // x = log-depth coefficient, y = log-depth C, zw = depth range (offset, scale)
    float atmo[4];      // x ground radius, y top radius, z camera radius [km], w sun angular radius [rad]
    float ap[4];        // x max distance [km], y slices, z enabled
    float post[4];      // w = dither [LSB]
    float viewport[4];  // xy render size, zw = 1 / size
    float ground[4];    // rgb ground albedo, w = Mie g
};
static_assert(sizeof(FrameBlock) == 352, "std140 layout");

class Renderer;

// Development switches for finding expensive parts on a device (Android: system property debug.trike.opt).
// skip: comma-framed list such as ",terrain,clouds,shadow,luts,timer,"; scale > 0 fixes the render scale.
struct DebugOptions {
    std::string skip;
    float scale = 0.0f;
    bool skips(const char* what) const { return !skip.empty() && skip.find("," + std::string(what) + ",") != std::string::npos; }
};
DebugOptions& debugOptions();

struct FrameContext {
    Renderer& renderer;
    gl::StateCache& state;
    const Camera& camera;  // the renderer's copy, with the active depth mode
    const FrameParams& params;
    Pass pass;
};

// A part of the scene. The renderer does not own features; they must outlive the frames that draw them.
class IRenderFeature {
public:
    virtual ~IRenderFeature() = default;
    virtual const char* name() const = 0;
    virtual uint32_t passMask() const = 0;  // bits of passBit(Pass)
    virtual bool init(Renderer&, std::string* /*log*/) { return true; }  // create GL objects
    virtual void draw(const FrameContext& ctx) = 0;  // once per pass in passMask
    virtual void resize(Renderer&) {}
    virtual void onContextLost() {}
    virtual bool nearObject() const { return false; }  // DepthMode::Split: drawn in the front depth range
};

struct ShadowContext {
    Renderer& renderer;
    gl::StateCache& state;
    const Mat4& lightViewProj;  // camera-relative world -> light clip (GL -1..1 convention)
    Vec3f centre;               // camera-relative centre and radius of the shadowed region, for culling
    float radius;
};

// Implemented by features that cast into the shadow map; the shadow-map owner calls every registered caster.
class IShadowCaster {
public:
    virtual ~IShadowCaster() = default;
    virtual void drawShadow(const ShadowContext& ctx) = 0;
};

class Renderer {
public:
    Renderer() = default;
    Renderer(const Renderer&) = delete;
    Renderer& operator=(const Renderer&) = delete;

    // Needs a current context. capsOverride is for testing fallback paths.
    bool init(int width, int height, const QualitySettings& q, std::string* log = nullptr,
              const gl::Caps* capsOverride = nullptr);
    void shutdown();       // releases GL objects and forgets features (does not call into them)
    void onContextLost();  // call with the features alive; then init() and addFeature() again
    bool resize(int width, int height, std::string* log = nullptr);
    bool initialized() const { return ready_; }

    // beginFrame: camera, exposure, Frame block, atmosphere LUTs. Off-screen feature passes (shadow map, clouds) go
    // between beginFrame and endFrame. endFrame: scene, present into targetFbo, UI.
    void beginFrame(const Camera& camera, const FrameParams& params);
    void endFrame(GLuint targetFbo = 0);

    bool addFeature(IRenderFeature* f, std::string* log = nullptr);  // calls f->init
    void removeFeature(IRenderFeature* f);
    void addShadowCaster(IShadowCaster* c) { casters_.push_back(c); }
    void removeShadowCaster(IShadowCaster* c);
    const std::vector<IShadowCaster*>& shadowCasters() const { return casters_; }

    void countDraw(long long triangles) {
        ++stats_.drawCalls;
        stats_.triangles += triangles;
    }
    // Frame block (binding 0) and atmosphere LUTs (units 12..15); done by the renderer in beginFrame/endFrame.
    void bindFrameUniforms();

    const gl::Caps& caps() const { return caps_; }
    const QualitySettings& quality() const { return q_; }  // effective settings after capability fallbacks
    Sky& sky() { return sky_; }
    gl::StateCache& state() { return state_; }
    gl::PassTimer& timer() { return timer_; }
    const FrameStats& stats() const;
    const FrameBlock& frameBlock() const { return block_; }
    const Camera& camera() const { return camera_; }
    const FrameParams& params() const { return params_; }
    bool hdr() const { return q_.hdrTarget; }
    int sampleCount() const { return samples_; }  // > 1: alpha-to-coverage is usable
    gl::DepthFunc sceneDepthFunc() const {
        return q_.depth == DepthMode::ReversedZ ? gl::DepthFunc::GEqual : gl::DepthFunc::LEqual;
    }
    int width() const { return width_; }  // output size
    int height() const { return height_; }
    int renderWidth() const { return renderW_; }  // scene size this frame
    int renderHeight() const { return renderH_; }
    GLuint sceneFbo() const { return sceneFbo_.id(); }

    // DepthMode::Split: planes of the near range; the camera passed to beginFrame carries those of the landscape.
    void setNearRange(float nearPlane, float farPlane) { nearLens_[0] = nearPlane; nearLens_[1] = farPlane; }
    static constexpr float kNearSlice = 0.1f;  // share of the depth buffer for the near range

    void setRenderScale(float s);  // clamped; no reallocation
    float renderScale() const { return scale_; }
    void setDynamicResolution(bool on) { q_.dynamicResolution = on; }
    // Scale that would bring a GPU time to the budget (pixel cost ~ scale^2), with a dead band and bounded steps.
    float suggestRenderScale(double gpuMs, double budgetMs) const;

private:
    bool createTargets(std::string* log);
    void runPass(Pass p);

    static constexpr int kUboRing = 3;  // one buffer per frame in flight: no write-after-read stall
    bool ready_ = false;
    gl::Caps caps_;
    QualitySettings q_;
    Sky sky_;
    gl::StateCache state_;
    gl::PassTimer timer_;
    gl::Program present_;
    gl::Texture sceneColor_;
    gl::Renderbuffer sceneDepth_;
    gl::Framebuffer sceneFbo_;
    gl::Buffer ubo_[kUboRing], uboNear_[kUboRing];
    float nearLens_[2] = {0.06f, 60.0f};
    int uboIndex_ = 0;
    std::vector<IRenderFeature*> features_;
    std::vector<IShadowCaster*> casters_;
    Camera camera_;
    FrameParams params_;
    FrameBlock block_{};
    mutable FrameStats stats_;
    std::chrono::steady_clock::time_point frameStart_;
    int width_ = 0, height_ = 0, allocW_ = 0, allocH_ = 0, renderW_ = 0, renderH_ = 0, samples_ = 1;
    float scale_ = 1.0f;
    float expoR_ = -1.0f, expoMu_ = -2.0f, expoIll_ = 1.0f;  // cached illuminance
    double gpuAverage_ = 0.0;
    int framesSinceScale_ = 0;
};

}  // namespace trike::render
