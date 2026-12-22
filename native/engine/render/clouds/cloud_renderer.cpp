#include "render/clouds/cloud_renderer.h"

#include <algorithm>
#include <cmath>
#include <string>
#include <thread>

#include "render/clouds/cloud_noise.h"

namespace trike::render::clouds {
namespace {

constexpr int kNoiseSize = 64;
constexpr int kNoiseCells = 4;
constexpr float kNearTexel = 40.0f;   // 10 km near map
constexpr float kFarTexel = 160.0f;   // 41 km far map
constexpr double kBaseTile = 1200.0;  // [m] repeat of the shape noise
constexpr int kDetailRepeat = 5;      // detail tiles per shape tile
constexpr double kCirrusAlt = 7500.0, kCirrusTile = 36000.0;
// Visible cloud size relative to the thermal: condensate spreads well beyond the updraft core [low]. The drawn
// footprint includes the soft skirt that the noise carves away (visible width about 1.3 x the radius).
constexpr double kRadiusScale = 2.3;
constexpr float kExtinction = 0.06f;  // [1/m] at full density; cumulus 0.04..0.1 [low]
constexpr double kEarthRadius = 6371000.0;
constexpr double kRebuildSeconds = 3.0, kRebuildMoveM = 600.0, kResetJumpM = 400.0;

double wrapTo(double v, double period) { return v - period * std::floor(v / period); }

// How a simulated thermal's cloud is drawn. Not every thermal carries a visible cumulus: weak ones (growing or
// decaying) shrink to nothing and a share of the others stays blue, leaving 20..30 % sky cover with a wide range
// of sizes. Returns false if nothing is drawn.
bool visibleCloud(const CumulusCloud& in, CumulusCloud& out) {
    uint64_t h = static_cast<uint64_t>(in.lifetime * 1024.0) * 0x9e3779b97f4a7c15ULL;
    h ^= h >> 29;
    const double u = static_cast<double>((h >> 8) & 0xffffu) / 65535.0;
    const double v = static_cast<double>((h >> 32) & 0xffffu) / 65535.0;
    if (u < 0.55) return false;
    const double life = smoothstep(0.3, 0.8, in.strength);
    const double size = (0.55 + 1.25 * v * v) * (0.35 + 0.65 * life);
    if (life <= 0.02) return false;
    out = in;
    out.radius = std::min(in.radius * kRadiusScale * size, 700.0);
    // Humilis to mediocris: the column is 0.55..0.9 radii, which looks 1.5..3 times as wide as high.
    const double depth = out.radius * (0.55 + 0.35 * static_cast<double>((h >> 48) & 0xffu) / 255.0) * life;
    out.topMsl = out.baseMsl + std::min(depth, 520.0);
    return out.radius > 40.0;
}

enum Unit { kUnitNear = 0, kUnitFar = 1, kUnitNoise = 2, kUnitCur = 3, kUnitCurDepth = 4, kUnitHist = 5,
            kUnitHistDepth = 6 };

}  // namespace

CloudSettings CloudSettings::preset(Quality q) {
    CloudSettings s;
    switch (q) {
        case Quality::Low:
            s.steps = 36;
            s.lightSteps = 2;
            s.div = 4;
            s.checker = false;
            s.stepGrowth = 0.028f;
            s.minStepM = 22.0f;
            break;
        case Quality::Medium:
            break;
        case Quality::High:
            s.steps = 90;
            s.lightSteps = 5;
            s.stepGrowth = 0.010f;
            s.minStepM = 9.0f;
            break;
    }
    return s;
}

CloudRenderer::CloudRenderer(Quality q, uint32_t seed) : s_(CloudSettings::preset(q)), seed_(seed) {
    near_.cpu.configure(kMapSize, kNearTexel);
    far_.cpu.configure(kMapSize, kFarTexel);
}

bool CloudRenderer::init(Renderer& r, std::string* log) {
    ready_ = false;
    renderer_ = &r;
    ldr_ = !gl::isColorRenderable(GL_RGBA16F, r.caps());
    const std::string def = ldr_ ? "#define CLOUD_LDR 1\n" : "";
    auto build = [&](gl::Program& p, const char* name, const char* body) {
        const std::string fs = std::string(kCloudCommonFS) + body;
        return shaderlib::buildProgram(p, name, shaderlib::snippet(shaderlib::Snippet::FullscreenVS), fs.c_str(),
                                       def.c_str(), log);
    };
    if (!build(march_, "cloud_march", kCloudMarchFS) || !build(resolve_, "cloud_resolve", kCloudResolveFS) ||
        !build(composite_, "cloud_composite", kCloudCompositeFS))
        return false;
    march_.sampler("uWeatherNear", kUnitNear);
    march_.sampler("uWeatherFar", kUnitFar);
    march_.sampler("uCloudNoise", kUnitNoise);
    resolve_.sampler("uCur", kUnitCur);
    resolve_.sampler("uCurDepth", kUnitCurDepth);
    resolve_.sampler("uHist", kUnitHist);
    resolve_.sampler("uHistDepth", kUnitHistDepth);
    composite_.sampler("uHist", kUnitHist);
    composite_.sampler("uHistDepth", kUnitHistDepth);

    // The volume is kept in memory so that a lost context only needs the upload.
    if (noiseData_.empty()) {
        const int threads = static_cast<int>(std::min(8u, std::max(1u, std::thread::hardware_concurrency())));
        generateCloudNoise(kNoiseSize, kNoiseCells, seed_, noiseData_, threads);
    }
    if (!noise_.create3D(GL_RGBA8, kNoiseSize, kNoiseSize, kNoiseSize, 0)) {
        if (log) *log += "clouds: noise volume allocation failed\n";
        return false;
    }
    noise_.upload3D(0, 0, 0, 0, kNoiseSize, kNoiseSize, kNoiseSize, GL_RGBA, GL_UNSIGNED_BYTE, noiseData_.data());
    noise_.generateMips();
    noise_.setFilter(GL_LINEAR_MIPMAP_NEAREST, GL_LINEAR);
    noise_.setWrap(GL_REPEAT, GL_REPEAT, GL_REPEAT);

    for (Map* m : {&near_, &far_}) {
        if (!m->tex.create2D(GL_RG8, kMapSize, kMapSize)) {
            if (log) *log += "clouds: weather map allocation failed\n";
            return false;
        }
        m->tex.upload2D(0, 0, 0, kMapSize, kMapSize, GL_RG, GL_UNSIGNED_BYTE, m->cpu.data());
        m->dirty = true;
    }
    for (gl::Buffer& b : shadowUbo_) {
        const float zero[12] = {};
        b.create(GL_UNIFORM_BUFFER, sizeof zero, zero, GL_DYNAMIC_DRAW);
    }
    timer_.shutdown();
    timer_.init(r.caps());
    vao_ = r.sky().fullscreenVao();
    frame_ = 0;
    drawable_ = false;
    if (!allocTargets(r)) {
        if (log) *log += "clouds: low-res target allocation failed\n";
        return false;
    }
    ready_ = true;
    return gl::check("clouds init");
}

bool CloudRenderer::allocTargets(Renderer& r) {
    const float maxScale = r.quality().maxRenderScale;
    const int w = std::max(1, static_cast<int>(std::lround(static_cast<float>(r.width()) * maxScale)));
    const int h = std::max(1, static_cast<int>(std::lround(static_cast<float>(r.height()) * maxScale)));
    const int sc = s_.checker ? 2 : 1;
    allocLowW_ = (w + s_.div - 1) / s_.div;
    allocLowH_ = (h + s_.div - 1) / s_.div;
    allocRayW_ = (allocLowW_ + sc - 1) / sc;
    allocRayH_ = (allocLowH_ + sc - 1) / sc;
    const GLenum colorFormat = ldr_ ? GL_RGBA8 : GL_RGBA16F;
    const GLenum depthFormat = ldr_ ? GL_RGBA8 : GL_R16F;
    auto target = [&](gl::Framebuffer& fbo, gl::Texture& color, gl::Texture& depth, int tw, int th) {
        if (!color.create2D(colorFormat, tw, th) || !depth.create2D(depthFormat, tw, th)) return false;
        depth.setFilter(GL_NEAREST, GL_NEAREST);
        fbo.create();
        fbo.attachColor(color, 0);
        fbo.attachColor(depth, 1);
        fbo.drawBuffers(2);
        return fbo.complete();
    };
    const bool ok = target(rayFbo_, rayColor_, rayDepth_, allocRayW_, allocRayH_) &&
                    target(histFbo_[0], histColor_[0], histDepth_[0], allocLowW_, allocLowH_) &&
                    target(histFbo_[1], histColor_[1], histDepth_[1], allocLowW_, allocLowH_);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    lowW_ = prevLowW_ = allocLowW_;
    lowH_ = prevLowH_ = allocLowH_;
    rayW_ = allocRayW_;
    rayH_ = allocRayH_;
    historyValid_ = false;
    drawable_ = false;
    r.state().invalidate();
    return ok;
}

void CloudRenderer::resize(Renderer& r) {
    if (ready_) ready_ = allocTargets(r);
}

void CloudRenderer::onContextLost() {
    // The wrappers already ignore names of a lost context; init() recreates everything.
    ready_ = false;
    drawable_ = false;
    historyValid_ = false;
}

void CloudRenderer::setSettings(const CloudSettings& s) {
    const bool realloc = s.div != s_.div || s.checker != s_.checker;
    s_ = s;
    s_.div = std::max(1, s_.div);
    if (realloc && ready_ && renderer_) ready_ = allocTargets(*renderer_);
}

void CloudRenderer::setField(const CloudFieldInput& f) {
    const size_t n = f.present && f.clouds ? f.count : 0;
    const bool first = !haveField_;
    haveField_ = true;
    // Grows only when the field itself grows (the thermal count is fixed for a flight).
    if (n > clouds_.capacity()) clouds_.reserve(n + n / 2 + 16);
    clouds_.clear();
    CumulusCloud drawn;
    for (size_t i = 0; i < n; ++i)
        if (visibleCloud(f.clouds[i], drawn)) clouds_.push_back(drawn);
    const bool changed = first || present_ != (f.present && n > 0) || std::fabs(f.baseMsl - baseMsl_) > 1.0;
    present_ = f.present && n > 0;
    baseMsl_ = f.baseMsl;
    periodM_ = std::max(f.periodM, 1000.0);
    windX_ = f.windNed.y;
    windZ_ = -f.windNed.x;
    fieldTime_ = time_;
    double depth = 150.0;
    for (const CumulusCloud& c : clouds_) depth = std::max(depth, c.topMsl - c.baseMsl);
    // Quantised and never shrinking within a field, so stored column fractions stay comparable.
    depth = std::ceil(depth / 100.0) * 100.0;
    if (changed || depth > depthM_) {
        depthM_ = depth;
        near_.dirty = far_.dirty = true;
    }
}

void CloudRenderer::update(double dt) {
    time_ += dt;
    driftX_ += windX_ * dt;
    driftZ_ += windZ_ * dt;
}

void CloudRenderer::rebuild(Map& m, double camX, double camZ) {
    // Map coordinates are those of the positions captured by setField; the field has drifted since.
    const double age = time_ - fieldTime_;
    const double texel = m.cpu.extent() / kMapSize;
    const double cx = std::round((camX - windX_ * age) / texel) * texel;
    const double cz = std::round((camZ - windZ_ * age) / texel) * texel;
    m.cpu.build(clouds_.data(), clouds_.size(), depthM_, cx, cz, periodM_);
    m.tex.upload2D(0, 0, 0, kMapSize, kMapSize, GL_RG, GL_UNSIGNED_BYTE, m.cpu.data());
    m.fieldTime = fieldTime_;
    m.builtAt = time_;
    m.dirty = false;
}

void CloudRenderer::updateMaps(const Camera& camera) {
    const double camX = camera.positionNed().y, camZ = -camera.positionNed().x;
    auto stale = [&](const Map& m, double seconds) {
        const double age = time_ - m.fieldTime;
        const double dx = camX - m.cpu.centreX() - windX_ * age, dz = camZ - m.cpu.centreZ() - windZ_ * age;
        const double moved = std::max(std::fabs(dx), std::fabs(dz));
        return moved > kRebuildMoveM * m.cpu.extent() / (kMapSize * static_cast<double>(kNearTexel)) ||
               time_ - m.builtAt > seconds;
    };
    if (near_.dirty || far_.dirty) {
        rebuild(near_, camX, camZ);
        rebuild(far_, camX, camZ);
    } else if (stale(near_, kRebuildSeconds)) {
        rebuild(near_, camX, camZ);
    } else if (stale(far_, 4.0 * kRebuildSeconds)) {  // one map per frame at most
        rebuild(far_, camX, camZ);
    }
}

void CloudRenderer::writeShadowBlock(const Camera& camera) {
    const Vec3& pos = camera.positionNed();
    const double age = time_ - near_.fieldTime;
    const float block[12] = {
        static_cast<float>(near_.cpu.centreX() + windX_ * age - pos.y),
        static_cast<float>(near_.cpu.centreZ() + windZ_ * age + pos.x),
        static_cast<float>(1.0 / near_.cpu.extent()),
        present_ ? 1.0f : 0.0f,
        static_cast<float>(baseMsl_),
        static_cast<float>(depthM_),
        kExtinction,
        static_cast<float>(camera.altitudeMsl()),
        0.30f,  // part of the column that is dense along the sun ray
        0.38f,  // light scattered down through even thick cumulus
        0.0f,
        0.0f};
    uboIndex_ = (uboIndex_ + 1) % kUboRing;
    shadowUbo_[uboIndex_].update(0, sizeof block, block);
}

void CloudRenderer::bindShadow(gl::StateCache& state) const {
    glBindBufferBase(GL_UNIFORM_BUFFER, static_cast<GLuint>(kShadowUboBinding), shadowUbo_[uboIndex_].id());
    state.bindTexture(kUnitShadow, GL_TEXTURE_2D, near_.tex.id());
}

void CloudRenderer::prepare(Renderer& r, const Camera& camera) {
    if (!ready_) return;
    gl::StateCache& st = r.state();
    updateMaps(camera);
    writeShadowBlock(camera);
    st.invalidate();

    // Traced size for this frame's render resolution.
    lowW_ = std::min(allocLowW_, (r.renderWidth() + s_.div - 1) / s_.div);
    lowH_ = std::min(allocLowH_, (r.renderHeight() + s_.div - 1) / s_.div);
    const int sc = s_.checker ? 2 : 1;
    rayW_ = std::min(allocRayW_, (lowW_ + sc - 1) / sc);
    rayH_ = std::min(allocRayH_, (lowH_ + sc - 1) / sc);

    const Vec3 pos = camera.positionNed();
    const double camX = pos.y, camZ = -pos.x;
    const double dx = camX - prevPos_.y - (driftX_ - prevDriftX_), dz = camZ + prevPos_.x - (driftZ_ - prevDriftZ_);
    const double dy = prevPos_.z - pos.z;
    if (dx * dx + dy * dy + dz * dz > kResetJumpM * kResetJumpM) historyValid_ = false;

    // 2x2 order that covers the diagonal first.
    static constexpr int kSub[4][2] = {{0, 0}, {1, 1}, {1, 0}, {0, 1}};
    const uint32_t phase = frame_ & 3u;
    const float subX = s_.checker ? static_cast<float>(kSub[phase][0]) : 0.0f;
    const float subY = s_.checker ? static_cast<float>(kSub[phase][1]) : 0.0f;

    timer_.beginFrame();
    timer_.begin(kTimerMarch);
    rayFbo_.bind();
    const GLenum both[2] = {GL_COLOR_ATTACHMENT0, GL_COLOR_ATTACHMENT1};
    glInvalidateFramebuffer(GL_FRAMEBUFFER, 2, both);
    st.viewport(0, 0, rayW_, rayH_);
    st.depth(false, false, gl::DepthFunc::Always);
    st.blend(gl::Blend::Off);
    st.cull(gl::Cull::Off);
    st.colorMask(true);
    st.useProgram(march_.id());
    st.bindVertexArray(vao_);
    st.bindTexture(kUnitNear, GL_TEXTURE_2D, near_.tex.id());
    st.bindTexture(kUnitFar, GL_TEXTURE_2D, far_.tex.id());
    st.bindTexture(kUnitNoise, GL_TEXTURE_3D, noise_.id());

    auto mapUniform = [&](const char* nameU, const Map& m, float blend) {
        const double age = time_ - m.fieldTime;
        glUniform4f(march_.loc(nameU), static_cast<float>(m.cpu.centreX() + windX_ * age - camX),
                    static_cast<float>(m.cpu.centreZ() + windZ_ * age - camZ), static_cast<float>(1.0 / m.cpu.extent()),
                    blend);
    };
    mapUniform("uCloudNear", near_, 0.75f);
    mapUniform("uCloudFar", far_, 0.85f);
    glUniform4f(march_.loc("uCloudLayer"), static_cast<float>(baseMsl_), static_cast<float>(depthM_), kExtinction,
                static_cast<float>(camera.altitudeMsl()));
    const double baseFreq = 1.0 / kBaseTile;
    glUniform4f(march_.loc("uCloudNoiseP"), static_cast<float>(wrapTo(camX - driftX_, kBaseTile)),
                static_cast<float>(wrapTo(camZ - driftZ_, kBaseTile)), static_cast<float>(baseFreq),
                static_cast<float>(baseFreq * kDetailRepeat));
    glUniform4f(march_.loc("uCloudShape"), present_ ? 1.0f : 0.0f, 1.0f, 0.27f,
                static_cast<float>(0.5 / kEarthRadius));
    glUniform4f(march_.loc("uMarch"), static_cast<float>(s_.steps), static_cast<float>(s_.lightSteps), s_.stepGrowth,
                s_.minStepM);
    glUniform4f(march_.loc("uMarch2"), s_.maxStepM, s_.maxDistanceM, static_cast<float>((s_.checker ? frame_ >> 2 : frame_) & 31u), s_.emptyStep);
    // Mip level: footprint of a history pixel in noise texels at distance t.
    const float pixelAngle = 2.0f * camera.tanHalfY() / static_cast<float>(lowH_);
    glUniform4f(march_.loc("uMarch3"), 70.0f / static_cast<float>(1 << std::max(0, s_.lightSteps - 2)) + 4.0f,
                pixelAngle * static_cast<float>(baseFreq) * kNoiseSize, 0.0f, 0.0f);
    glUniform4f(march_.loc("uRayGrid"), subX, subY, static_cast<float>(sc), 0.0f);
    glUniform2f(march_.loc("uRayInv"), 1.0f / static_cast<float>(lowW_), 1.0f / static_cast<float>(lowH_));
    glUniform4f(march_.loc("uCirrus"), static_cast<float>(wrapTo(camX - 2.0 * driftX_, kCirrusTile)),
                static_cast<float>(wrapTo(camZ - 2.0 * driftZ_, kCirrusTile)), static_cast<float>(kCirrusAlt),
                s_.cirrus);
    glDrawArrays(GL_TRIANGLES, 0, 3);
    r.countDraw(1);
    timer_.end();

    // Temporal resolve into the other history target.
    const int prev = histIndex_;
    histIndex_ ^= 1;
    timer_.begin(kTimerResolve);
    histFbo_[histIndex_].bind();
    glInvalidateFramebuffer(GL_FRAMEBUFFER, 2, both);
    st.viewport(0, 0, lowW_, lowH_);
    st.useProgram(resolve_.id());
    st.bindTexture(kUnitCur, GL_TEXTURE_2D, rayColor_.id());
    st.bindTexture(kUnitCurDepth, GL_TEXTURE_2D, rayDepth_.id());
    st.bindTexture(kUnitHist, GL_TEXTURE_2D, histColor_[prev].id());
    st.bindTexture(kUnitHistDepth, GL_TEXTURE_2D, histDepth_[prev].id());
    glUniformMatrix4fv(resolve_.loc("uPrevViewProj"), 1, GL_FALSE, prevViewProj_.m);
    glUniform4f(resolve_.loc("uCamDelta"), static_cast<float>(dx), static_cast<float>(dy), static_cast<float>(dz),
                historyValid_ ? 1.0f : 0.0f);
    glUniform4f(resolve_.loc("uLow"), static_cast<float>(lowW_), static_cast<float>(lowH_),
                static_cast<float>(prevLowW_) / static_cast<float>(allocLowW_),
                static_cast<float>(prevLowH_) / static_cast<float>(allocLowH_));
    glUniform4f(resolve_.loc("uChecker"), subX, subY, static_cast<float>(sc), s_.checker ? 0.65f : 0.8f);
    glUniform4f(resolve_.loc("uRaySize"), static_cast<float>(rayW_), static_cast<float>(rayH_),
                1.0f / static_cast<float>(allocRayW_), 1.0f / static_cast<float>(allocRayH_));
    glDrawArrays(GL_TRIANGLES, 0, 3);
    r.countDraw(1);
    timer_.end();
    timer_.endFrame();

    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    prevViewProj_ = camera.viewProj();
    prevPos_ = pos;
    prevDriftX_ = driftX_;
    prevDriftZ_ = driftZ_;
    prevLowW_ = lowW_;
    prevLowH_ = lowH_;
    historyValid_ = true;
    drawable_ = true;
    ++frame_;
    gl::check("clouds prepare");
}

void CloudRenderer::draw(const FrameContext& ctx) {
    if (!ready_ || !drawable_) return;
    gl::StateCache& st = ctx.state;
    st.depth(true, false, ctx.renderer.sceneDepthFunc());
    st.blend(gl::Blend::Premultiplied);
    st.cull(gl::Cull::Off);
    st.useProgram(composite_.id());
    st.bindVertexArray(vao_);
    st.bindTexture(kUnitHist, GL_TEXTURE_2D, histColor_[histIndex_].id());
    st.bindTexture(kUnitHistDepth, GL_TEXTURE_2D, histDepth_[histIndex_].id());
    glUniform4f(composite_.loc("uLow"), 0.0f, 0.0f, static_cast<float>(lowW_) / static_cast<float>(allocLowW_),
                static_cast<float>(lowH_) / static_cast<float>(allocLowH_));
    glDrawArrays(GL_TRIANGLES, 0, 3);
    ctx.renderer.countDraw(1);
}

}  // namespace trike::render::clouds
