#include "render/renderer.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "render/shaders/builtin.h"

namespace trike::render {
namespace {

// Incident-light meter: EV100 = log2(E * 100 / C) with C = 250 lx s; exposure = 1 / (1.2 * 2^EV100)
// (saturation-based sensor sensitivity, Lagarde & de Rousiers 2014). The floor keeps night darker than day.
constexpr double kMeterC = 250.0;
constexpr float kMinEv = 4.0f, kMaxEv = 17.0f;
constexpr int kScaleInterval = 6;  // timer results lag a few frames

void put(float* dst, float x, float y, float z, float w) {
    dst[0] = x;
    dst[1] = y;
    dst[2] = z;
    dst[3] = w;
}

}  // namespace

DebugOptions& debugOptions() {
    static DebugOptions o;
    return o;
}

QualitySettings QualitySettings::preset(Quality q) {
    QualitySettings s;
    s.tier = q;
    LutConfig& l = s.lut;
    if (q != Quality::High) {  // the multiple-scattering LUT is very smooth: fewer samples, ~2.5x faster start-up
        l.msDirsSqrt = 6;
        l.msSteps = 16;
    }
    switch (q) {
        case Quality::Low:
            s.renderScale = 0.75f;
            s.targetGpuMs = 13.0f;
            l.skyW = 96;
            l.skyH = 50;
            l.skySteps = 12;
            l.apD = 8;
            l.apSteps = 8;
            break;
        case Quality::Medium:
            s.renderScale = 0.9f;
            s.msaaSamples = 4;
            l.skyW = 128;
            l.skyH = 72;
            l.skySteps = 16;
            l.apSteps = 12;
            break;
        case Quality::High:
            s.hdrTarget = true;
            s.msaaSamples = 4;
            s.targetGpuMs = 14.0f;
            break;
    }
    return s;
}

bool Renderer::init(int width, int height, const QualitySettings& q, std::string* log, const gl::Caps* capsOverride) {
    shutdown();
    if (width <= 0 || height <= 0) return false;
    caps_ = gl::Caps::query();
    if (capsOverride) caps_ = *capsOverride;
    if (debugOptions().skips("timer")) caps_.timerQuery = false;
    q_ = q;
    if (debugOptions().skips("msaa")) q_.msaaSamples = 1;
    q_.maxRenderScale = std::max(0.25f, q_.maxRenderScale);
    q_.minRenderScale = std::min(q_.minRenderScale, q_.maxRenderScale);
    if (q_.depth == DepthMode::ReversedZ && !(caps_.clipControl && gl::ext().clipControl))
        q_.depth = DepthMode::Logarithmic;
    if (q_.hdrTarget && !gl::isColorRenderable(GL_RGBA16F, caps_) &&
        !gl::isColorRenderable(GL_R11F_G11F_B10F, caps_))
        q_.hdrTarget = false;
    samples_ = 1;
    if (q_.msaaSamples > 1 && caps_.msaaRenderToTexture && gl::ext().renderbufferStorageMultisample)
        samples_ = std::min(q_.msaaSamples, caps_.maxSamples);

    std::string defines;
    if (q_.depth == DepthMode::ReversedZ) defines += "#define DEPTH_REVERSED 1\n";
    if (q_.depth == DepthMode::Logarithmic) defines += "#define DEPTH_LOG 1\n";
    if (q_.hdrTarget) defines += "#define OUTPUT_HDR 1\n";
    shaderlib::setGlobalDefines(defines);

    width_ = width;
    height_ = height;
    scale_ = q_.maxRenderScale;
    if (!createTargets(log)) return false;
    setRenderScale(q_.renderScale);

    if (!sky_.init(caps_, q_.lut, q_.gpuLuts, log)) return false;
    q_.gpuLuts = sky_.gpuLuts();
    if (!shaderlib::buildProgram(present_, "present", shaderlib::snippet(shaderlib::Snippet::FullscreenVS),
                                 shaders::kPresentFS, "", log))
        return false;
    present_.sampler("uScene", 0);
    for (gl::Buffer& b : ubo_) b.create(GL_UNIFORM_BUFFER, sizeof(FrameBlock), nullptr, GL_DYNAMIC_DRAW);
    if (q_.depth == DepthMode::Split)
        for (gl::Buffer& b : uboNear_) b.create(GL_UNIFORM_BUFFER, sizeof(FrameBlock), nullptr, GL_DYNAMIC_DRAW);
    timer_.init(caps_);
    state_.invalidate();
    ready_ = gl::check("renderer init");
    return ready_;
}

bool Renderer::createTargets(std::string* log) {
    allocW_ = std::max(1, static_cast<int>(std::lround(static_cast<float>(width_) * q_.maxRenderScale)));
    allocH_ = std::max(1, static_cast<int>(std::lround(static_cast<float>(height_) * q_.maxRenderScale)));
    // LDR: sRGB8 stores the tone-mapped linear colour with perceptual precision and blends in linear space.
    GLenum format = GL_SRGB8_ALPHA8;
    if (q_.hdrTarget)
        format = gl::isColorRenderable(GL_R11F_G11F_B10F, caps_) ? GL_R11F_G11F_B10F : GL_RGBA16F;
    const GLenum depth = q_.depth == DepthMode::ReversedZ ? GL_DEPTH_COMPONENT32F : GL_DEPTH_COMPONENT24;
    for (;;) {
        bool ok = sceneColor_.create2D(format, allocW_, allocH_) &&
                  sceneDepth_.create(depth, allocW_, allocH_, samples_);
        if (ok) {
            sceneFbo_.create();
            sceneFbo_.attachColorMultisample(sceneColor_, samples_);
            sceneFbo_.attachDepth(sceneDepth_);
            ok = sceneFbo_.complete();
        }
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        if (ok) return true;
        if (samples_ > 1) {
            samples_ = 1;
            continue;
        }
        if (log) *log += "renderer: scene FBO incomplete: " + std::to_string(allocW_) + "x" + std::to_string(allocH_) + "\n";
        return false;
    }
}

void Renderer::shutdown() {
    features_.clear();
    casters_.clear();
    sky_.shutdown();
    present_.reset();
    sceneFbo_.reset();
    sceneDepth_.reset();
    sceneColor_.reset();
    for (gl::Buffer& b : ubo_) b.reset();
    for (gl::Buffer& b : uboNear_) b.reset();
    timer_.shutdown();
    state_.invalidate();
    stats_ = FrameStats{};
    expoR_ = -1.0f;
    gpuAverage_ = 0.0;
    framesSinceScale_ = 0;
    ready_ = false;
}

void Renderer::onContextLost() {
    gl::notifyContextLost();  // every wrapper forgets its name instead of deleting it
    for (IRenderFeature* f : features_) f->onContextLost();
    shutdown();
}

bool Renderer::resize(int width, int height, std::string* log) {
    if (!ready_ || width <= 0 || height <= 0) return false;
    if (width == width_ && height == height_) return true;
    width_ = width;
    height_ = height;
    if (!createTargets(log)) return ready_ = false;
    setRenderScale(scale_);
    for (IRenderFeature* f : features_) f->resize(*this);
    state_.invalidate();
    return true;
}

void Renderer::setRenderScale(float s) {
    scale_ = std::min(std::max(s, q_.minRenderScale), q_.maxRenderScale);
    renderW_ = std::min(allocW_, std::max(1, static_cast<int>(std::lround(static_cast<float>(width_) * scale_))));
    renderH_ = std::min(allocH_, std::max(1, static_cast<int>(std::lround(static_cast<float>(height_) * scale_))));
}

float Renderer::suggestRenderScale(double gpuMs, double budgetMs) const {
    if (gpuMs <= 0.0 || (gpuMs <= budgetMs && gpuMs >= 0.75 * budgetMs)) return scale_;
    float s = scale_ * static_cast<float>(std::sqrt(0.9 * budgetMs / gpuMs));
    s = std::min(std::max(s, scale_ - 0.15f), scale_ + 0.05f);  // drop fast, recover slowly
    return std::min(std::max(s, q_.minRenderScale), q_.maxRenderScale);
}

bool Renderer::addFeature(IRenderFeature* f, std::string* log) {
    if (!ready_ || !f || !f->init(*this, log)) return false;
    features_.push_back(f);
    glBindVertexArray(0);
    state_.invalidate();
    return true;
}
void Renderer::removeFeature(IRenderFeature* f) {
    features_.erase(std::remove(features_.begin(), features_.end(), f), features_.end());
}
void Renderer::removeShadowCaster(IShadowCaster* c) {
    casters_.erase(std::remove(casters_.begin(), casters_.end(), c), casters_.end());
}

void Renderer::bindFrameUniforms() {
    glBindBufferBase(GL_UNIFORM_BUFFER, shaderlib::kFrameBinding, ubo_[uboIndex_].id());
    sky_.bindLuts(state_);
}

void Renderer::beginFrame(const Camera& camera, const FrameParams& params) {
    if (!ready_) return;
    frameStart_ = std::chrono::steady_clock::now();
    params_ = params;
    params_.sunDir = normalize(params.sunDir);
    camera_ = camera;
    camera_.setDepthMode(q_.depth);
    stats_.drawCalls = 0;
    stats_.triangles = 0;

    if (q_.dynamicResolution && timer_.gpu() && timer_.frameMs() > 0.0) {
        gpuAverage_ = gpuAverage_ > 0.0 ? gpuAverage_ + 0.2 * (timer_.frameMs() - gpuAverage_) : timer_.frameMs();
        if (++framesSinceScale_ >= kScaleInterval) {
            framesSinceScale_ = 0;
            setRenderScale(suggestRenderScale(gpuAverage_, static_cast<double>(q_.targetGpuMs)));
        }
    }

    const AtmosphereParams& ap = sky_.atmosphere().params();
    const LutConfig& lc = sky_.atmosphere().config();
    const float altKm = static_cast<float>(clamp(camera_.altitudeMsl(), 1.0, 50000.0) * 1e-3);
    const float r = ap.bottomRadius + altKm;
    const Vec3f sun = params_.sunDir;

    if (std::fabs(r - expoR_) > 0.05f || std::fabs(sun.y - expoMu_) > 2e-3f) {
        float direct = 0.0f, diffuse = 0.0f;
        sky_.atmosphere().illuminance(r, sun, &direct, &diffuse);
        expoIll_ = direct + diffuse;
        expoR_ = r;
        expoMu_ = sun.y;
    }
    const double lux = static_cast<double>(expoIll_) * static_cast<double>(kSolarIlluminanceLux);
    float ev = static_cast<float>(std::log2(std::max(lux * 100.0 / kMeterC, 1e-6)));
    ev = std::min(std::max(ev, kMinEv), kMaxEv) - params_.exposureCompensation;
    stats_.ev100 = ev;

    FrameBlock& b = block_;
    std::memcpy(b.view, camera_.view().m, sizeof b.view);
    std::memcpy(b.proj, camera_.proj().m, sizeof b.proj);
    std::memcpy(b.viewProj, camera_.viewProj().m, sizeof b.viewProj);
    const Vec3f right = camera_.right(), up = camera_.up(), fwd = camera_.forward();
    put(b.camRight, right.x, right.y, right.z, camera_.tanHalfX());
    put(b.camUp, up.x, up.y, up.z, camera_.tanHalfY());
    put(b.camFwd, fwd.x, fwd.y, fwd.z, 0.0f);
    put(b.sunDir, sun.x, sun.y, sun.z, kSolarIlluminanceLux / (1.2f * std::exp2(ev)));
    put(b.depth, camera_.logDepthCoef(), static_cast<float>(Camera::kLogDepthC),
        q_.depth == DepthMode::Split ? kNearSlice : 0.0f, q_.depth == DepthMode::Split ? 1.0f - kNearSlice : 1.0f);
    put(b.atmo, ap.bottomRadius, ap.topRadius, r, ap.sunAngularRadius);
    put(b.ap, lc.apMaxDistanceKm, static_cast<float>(lc.apD), params_.aerialPerspective ? 1.0f : 0.0f, 0.0f);
    put(b.post, 0.0f, 0.0f, 0.0f, params_.ditherLsb);
    const float fw = static_cast<float>(renderW_), fh = static_cast<float>(renderH_);
    put(b.viewport, fw, fh, 1.0f / fw, 1.0f / fh);
    put(b.ground, ap.groundAlbedo.x, ap.groundAlbedo.y, ap.groundAlbedo.z, ap.mieG);

    uboIndex_ = (uboIndex_ + 1) % kUboRing;
    ubo_[uboIndex_].update(0, sizeof block_, &block_);
    if (q_.depth == DepthMode::Split) {
        Camera c = camera_;
        c.setLens(camera_.fovY(), camera_.aspect(), nearLens_[0], nearLens_[1]);
        FrameBlock n = block_;
        std::memcpy(n.proj, c.proj().m, sizeof n.proj);
        std::memcpy(n.viewProj, c.viewProj().m, sizeof n.viewProj);
        uboNear_[uboIndex_].update(0, sizeof n, &n);
    }
    glBindBufferBase(GL_UNIFORM_BUFFER, shaderlib::kFrameBinding, ubo_[uboIndex_].id());

    state_.invalidate();
    glDisable(GL_SCISSOR_TEST);
    timer_.beginFrame();
    timer_.begin(kTimerLuts);
    SkyView v;
    v.r = r;
    v.sun = sun;
    v.fwd = fwd;
    v.right = right;
    v.up = up;
    v.tanHalfX = camera_.tanHalfX();
    v.tanHalfY = camera_.tanHalfY();
    if (!debugOptions().skips("luts")) sky_.update(v, state_);
    timer_.end();
    bindFrameUniforms();
    state_.bindVertexArray(0);
    gl::check("beginFrame");
}

void Renderer::runPass(Pass p) {
    const FrameContext ctx{*this, state_, camera_, params_, p};
    const bool split = q_.depth == DepthMode::Split && p != Pass::Post && p != Pass::UI;
    auto drawAll = [&](bool nearOnes) {
        for (IRenderFeature* f : features_) {
            if (!(f->passMask() & passBit(p)) || (split && f->nearObject() != nearOnes)) continue;
            if (debugOptions().skips(f->name()) || (p != Pass::UI && debugOptions().skips("all"))) continue;
            f->draw(ctx);
        }
    };
    if (!split) {
        drawAll(false);
        return;
    }
    // Opaque: the trike first, it hides much of the landscape. Transparent: last, it is in front.
    auto drawNear = [&] {
        glBindBufferBase(GL_UNIFORM_BUFFER, shaderlib::kFrameBinding, uboNear_[uboIndex_].id());
        glDepthRangef(0.0f, kNearSlice);
        drawAll(true);
        glBindBufferBase(GL_UNIFORM_BUFFER, shaderlib::kFrameBinding, ubo_[uboIndex_].id());
        glDepthRangef(kNearSlice, 1.0f);
    };
    if (p == Pass::Opaque) drawNear();
    glDepthRangef(kNearSlice, 1.0f);
    drawAll(false);
    if (p == Pass::Transparent) drawNear();
    glDepthRangef(0.0f, 1.0f);
}

void Renderer::endFrame(GLuint targetFbo) {
    if (!ready_) return;
    const bool reversed = q_.depth == DepthMode::ReversedZ;
    state_.invalidate();  // off-screen feature passes may have changed anything
    bindFrameUniforms();
    glDisable(GL_SCISSOR_TEST);

    // Scene pass: clear everything (no tile load), store colour only.
    sceneFbo_.bind();
    state_.viewport(0, 0, renderW_, renderH_);
    if (reversed) gl::ext().clipControl(GL_LOWER_LEFT_EXT, GL_ZERO_TO_ONE_EXT);
    state_.depth(true, true, sceneDepthFunc());
    state_.colorMask(true);
    glClearColor(0.0f, 0.0f, 0.0f, 1.0f);
    glClearDepthf(reversed ? 0.0f : 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    timer_.begin(static_cast<int>(Pass::Opaque));
    runPass(Pass::Opaque);
    timer_.end();
    timer_.begin(static_cast<int>(Pass::Sky));
    // Depth 1 in any mode with an upper far end; the split range ends there too.
    if (!debugOptions().skips("sky")) sky_.draw(state_, sceneDepthFunc());
    countDraw(1);
    runPass(Pass::Sky);
    timer_.end();
    timer_.begin(static_cast<int>(Pass::Transparent));
    runPass(Pass::Transparent);
    const GLenum depthAttachment = GL_DEPTH_ATTACHMENT;
    glBindFramebuffer(GL_FRAMEBUFFER, sceneFbo_.id());
    glInvalidateFramebuffer(GL_FRAMEBUFFER, 1, &depthAttachment);
    timer_.end();
    if (reversed) gl::ext().clipControl(GL_LOWER_LEFT_EXT, GL_NEGATIVE_ONE_TO_ONE_EXT);

    // Present: overwrite the whole target.
    timer_.begin(static_cast<int>(Pass::Post));
    glBindFramebuffer(GL_FRAMEBUFFER, targetFbo);
    const GLenum defaultAttachments[] = {GL_COLOR, GL_DEPTH, GL_STENCIL};
    const GLenum fboAttachments[] = {GL_COLOR_ATTACHMENT0, GL_DEPTH_ATTACHMENT, GL_STENCIL_ATTACHMENT};
    glInvalidateFramebuffer(GL_FRAMEBUFFER, 3, targetFbo == 0 ? defaultAttachments : fboAttachments);
    state_.viewport(0, 0, width_, height_);
    state_.depth(false, false, gl::DepthFunc::Always);
    state_.blend(gl::Blend::Off);
    state_.cull(gl::Cull::Off);
    state_.colorMask(true);
    state_.useProgram(present_.id());
    state_.bindVertexArray(sky_.fullscreenVao());
    state_.bindTexture(0, GL_TEXTURE_2D, sceneColor_.id());
    const float aw = static_cast<float>(allocW_), ah = static_cast<float>(allocH_);
    const float rw = static_cast<float>(renderW_), rh = static_cast<float>(renderH_);
    glUniform4f(present_.loc("uScale"), rw / aw, rh / ah, (rw - 0.5f) / aw, (rh - 0.5f) / ah);
    glDrawArrays(GL_TRIANGLES, 0, 3);
    countDraw(1);
    runPass(Pass::Post);
    timer_.end();

    timer_.begin(static_cast<int>(Pass::UI));
    runPass(Pass::UI);
    timer_.end();
    timer_.endFrame();
    state_.bindVertexArray(0);

    stats_.renderW = renderW_;
    stats_.renderH = renderH_;
    stats_.renderScale = scale_;
    stats_.cpuFrameMs =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - frameStart_).count();
    gl::check("endFrame");
}

const FrameStats& Renderer::stats() const {
    for (int i = 0; i <= kPassCount; ++i) stats_.passMs[static_cast<size_t>(i)] = timer_.ms(i);
    stats_.frameMs = timer_.frameMs();
    stats_.gpuTimer = timer_.gpu();
    return stats_;
}

}  // namespace trike::render
