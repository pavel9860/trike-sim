#include "render/sky/sky.h"

#include <chrono>
#include <cmath>

#include "render/image/half.h"
#include "render/shaders/builtin.h"
#include "render/shaders/shader_lib.h"

namespace trike::render {
namespace {

constexpr int kCpuSlicesPerFrame = 4;

bool near3(const Vec3f& a, const Vec3f& b, float eps) {
    return std::fabs(a.x - b.x) < eps && std::fabs(a.y - b.y) < eps && std::fabs(a.z - b.z) < eps;
}
// Sky-view depends on camera radius and sun elevation only; 5 m and 0.03 deg are below visibility.
bool sameSky(const SkyView& a, const SkyView& b) {
    return std::fabs(a.r - b.r) < 0.005f && std::fabs(a.sun.y - b.sun.y) < 5e-4f;
}
bool sameAerial(const SkyView& a, const SkyView& b) {
    return std::fabs(a.r - b.r) < 0.005f && near3(a.sun, b.sun, 5e-4f) && near3(a.fwd, b.fwd, 2e-4f) &&
           near3(a.up, b.up, 2e-4f) && std::fabs(a.tanHalfX - b.tanHalfX) < 1e-4f &&
           std::fabs(a.tanHalfY - b.tanHalfY) < 1e-4f;
}

double msSince(std::chrono::steady_clock::time_point t0) {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

}  // namespace

void Sky::upload(gl::Texture& t, const float* rgba, size_t texels, int zoffset, int depth) {
    half_.resize(texels * 4);
    for (size_t i = 0; i < texels * 4; ++i) half_[i] = floatToHalf(rgba[i]);
    if (t.target() == GL_TEXTURE_3D)
        t.upload3D(0, 0, 0, zoffset, t.width(), t.height(), depth, GL_RGBA, GL_HALF_FLOAT, half_.data());
    else
        t.upload2D(0, 0, 0, t.width(), t.height(), GL_RGBA, GL_HALF_FLOAT, half_.data());
}

bool Sky::init(const gl::Caps& caps, const LutConfig& lut, bool gpuLuts, std::string* log) {
    atmo_.init(AtmosphereParams{}, lut);
    const LutConfig& c = atmo_.config();
    gpu_ = gpuLuts && gl::isColorRenderable(GL_RGBA16F, caps);
    haveSky_ = haveAp_ = false;
    apNext_ = apPending_ = 0;

    if (!shaderlib::buildProgram(skyProg_, "sky", shaders::kSkyVS, shaders::kSkyFS, "", log)) return false;
    if (!transTex_.create2D(GL_RGBA16F, c.transW, c.transH) || !msTex_.create2D(GL_RGBA16F, c.msSize, c.msSize) ||
        !skyTex_.create2D(GL_RGBA16F, c.skyW, c.skyH) || !apTex_.create3D(GL_RGBA16F, c.apW, c.apH, c.apD)) {
        if (log) *log += "sky: LUT texture allocation failed\n";
        return false;
    }
    upload(transTex_, atmo_.transmittanceLut().data(), static_cast<size_t>(c.transW) * static_cast<size_t>(c.transH),
           0, 1);
    upload(msTex_, atmo_.multiScatteringLut().data(), static_cast<size_t>(c.msSize) * static_cast<size_t>(c.msSize), 0,
           1);
    vao_.create();
    glBindVertexArray(0);

    if (gpu_) {
        const char* vs = shaderlib::snippet(shaderlib::Snippet::FullscreenVS);
        if (!shaderlib::buildProgram(viewProg_, "skyview_lut", vs, shaders::kSkyViewFS, "", log, true) ||
            !shaderlib::buildProgram(apProg_, "aerial_lut", vs, shaders::kAerialFS, "", log, true))
            return false;
        skyFbo_.create();
        skyFbo_.attachColor(skyTex_);
        bool ok = skyFbo_.complete();
        apFbo_.clear();
        apFbo_.resize(static_cast<size_t>(c.apD));
        for (int z = 0; z < c.apD && ok; ++z) {
            apFbo_[static_cast<size_t>(z)].create();
            apFbo_[static_cast<size_t>(z)].attachColor(apTex_, 0, 0, z);
            ok = apFbo_[static_cast<size_t>(z)].complete();
        }
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        if (!ok) {
            if (log) *log += "sky: LUT framebuffer incomplete\n";
            return false;
        }
    }
    return gl::check("sky init");
}

void Sky::shutdown() {
    skyProg_.reset();
    viewProg_.reset();
    apProg_.reset();
    vao_.reset();
    transTex_.reset();
    msTex_.reset();
    skyTex_.reset();
    apTex_.reset();
    skyFbo_.reset();
    apFbo_.clear();
    haveSky_ = haveAp_ = false;
}

void Sky::setMediumUniforms(gl::Program& p, int steps) const {
    const AtmosphereParams& a = atmo_.params();
    glUniform3f(p.loc("uRayleighScat"), a.rayleighScattering.x, a.rayleighScattering.y, a.rayleighScattering.z);
    glUniform2f(p.loc("uMie"), a.mieScattering, a.mieScattering + a.mieAbsorption);
    glUniform3f(p.loc("uOzoneAbs"), a.ozoneAbsorption.x, a.ozoneAbsorption.y, a.ozoneAbsorption.z);
    glUniform4f(p.loc("uHeights"), a.rayleighScaleHeight, a.mieScaleHeight, a.ozoneCenter, a.ozoneHalfWidth);
    glUniform1i(p.loc("uSteps"), steps);
}

void Sky::update(const SkyView& v, gl::StateCache& s) {
    const LutConfig& c = atmo_.config();
    const bool newSky = !haveSky_ || !sameSky(v, lastSky_);
    const bool newAp = !haveAp_ || !sameAerial(v, lastAp_);
    if (gpu_) {
        if (!newSky && !newAp) return;
        s.depth(false, false, gl::DepthFunc::Always);
        s.blend(gl::Blend::Off);
        s.cull(gl::Cull::Off);
        s.colorMask(true);
        s.bindVertexArray(vao_.id());
        // The targets must not stay bound for sampling while they are rendered to.
        s.bindTexture(shaderlib::kUnitSkyView, GL_TEXTURE_2D, 0);
        s.bindTexture(shaderlib::kUnitAerial, GL_TEXTURE_3D, 0);
        s.bindTexture(shaderlib::kUnitTransmittance, GL_TEXTURE_2D, transTex_.id());
        s.bindTexture(shaderlib::kUnitMultiScat, GL_TEXTURE_2D, msTex_.id());
        const GLenum color = GL_COLOR_ATTACHMENT0;
        if (newSky) {
            skyFbo_.invalidate(&color, 1);
            s.viewport(0, 0, c.skyW, c.skyH);
            s.useProgram(viewProg_.id());
            setMediumUniforms(viewProg_, c.skySteps);
            glUniform2f(viewProg_.loc("uLutSize"), static_cast<float>(c.skyW), static_cast<float>(c.skyH));
            glUniform1f(viewProg_.loc("uLutSunMu"), v.sun.y);
            glDrawArrays(GL_TRIANGLES, 0, 3);
        }
        if (newAp) {
            s.viewport(0, 0, c.apW, c.apH);
            s.useProgram(apProg_.id());
            setMediumUniforms(apProg_, c.apSteps);
            glUniform3f(apProg_.loc("uLutSize"), static_cast<float>(c.apW), static_cast<float>(c.apH),
                        static_cast<float>(c.apD));
            const GLint slice = apProg_.loc("uSlice");
            for (int z = 0; z < c.apD; ++z) {
                apFbo_[static_cast<size_t>(z)].invalidate(&color, 1);
                glUniform1f(slice, static_cast<float>(z));
                glDrawArrays(GL_TRIANGLES, 0, 3);
            }
        }
    } else {
        if (newSky) {
            const auto t0 = std::chrono::steady_clock::now();
            atmo_.computeSkyView(v.r, v.sun.y, cpuSky_);
            upload(skyTex_, cpuSky_.data(), static_cast<size_t>(c.skyW) * static_cast<size_t>(c.skyH), 0, 1);
            skyCpuMs_ = msSince(t0);
            s.invalidate();  // the upload rebound textures
        }
        if (newAp) apPending_ = c.apD;
        if (apPending_ > 0) {
            const auto t0 = std::chrono::steady_clock::now();
            const int n = haveAp_ ? std::min(kCpuSlicesPerFrame, c.apD - apNext_) : c.apD;
            const int z0 = haveAp_ ? apNext_ : 0;
            atmo_.computeAerialPerspective(v.r, v.sun, v.fwd, v.right, v.up, v.tanHalfX, v.tanHalfY, cpuAp_, z0,
                                           z0 + n);
            const size_t layer = static_cast<size_t>(c.apW) * static_cast<size_t>(c.apH);
            upload(apTex_, cpuAp_.data() + layer * 4 * static_cast<size_t>(z0), layer * static_cast<size_t>(n), z0, n);
            apNext_ = (z0 + n) % c.apD;
            apPending_ -= n;
            apCpuMs_ = msSince(t0);
            s.invalidate();
        }
    }
    if (newSky) lastSky_ = v;
    if (newAp) lastAp_ = v;
    haveSky_ = haveAp_ = true;
}

void Sky::bindLuts(gl::StateCache& s) const {
    s.bindTexture(shaderlib::kUnitTransmittance, GL_TEXTURE_2D, transTex_.id());
    s.bindTexture(shaderlib::kUnitMultiScat, GL_TEXTURE_2D, msTex_.id());
    s.bindTexture(shaderlib::kUnitSkyView, GL_TEXTURE_2D, skyTex_.id());
    s.bindTexture(shaderlib::kUnitAerial, GL_TEXTURE_3D, apTex_.id());
}

void Sky::draw(gl::StateCache& s, gl::DepthFunc func) const {
    s.depth(true, false, func);
    s.blend(gl::Blend::Off);
    s.cull(gl::Cull::Off);
    s.useProgram(skyProg_.id());
    s.bindVertexArray(vao_.id());
    glDrawArrays(GL_TRIANGLES, 0, 3);
}

}  // namespace trike::render
