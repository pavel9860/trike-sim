// GPU side of the atmosphere: constant transmittance / multiple-scattering LUTs (built once on the CPU), the per-frame
// sky-view and aerial-perspective LUTs (GPU passes, or CPU when RGBA16F is not renderable), and the sky draw.
#pragma once
#include <string>
#include <vector>

#include "render/gl/caps.h"
#include "render/gl/objects.h"
#include "render/sky/atmosphere.h"

namespace trike::render {

struct SkyView {  // what the dynamic LUTs depend on
    float r = 0.0f;  // camera radius [km]
    Vec3f sun, fwd, right, up;
    float tanHalfX = 1.0f, tanHalfY = 1.0f;
};

class Sky {
public:
    // Builds programs with the current shaderlib global defines. gpuLuts is honoured only if the caps allow it.
    bool init(const gl::Caps& caps, const LutConfig& lut, bool gpuLuts, std::string* log);
    void shutdown();

    // Refreshes the dynamic LUTs; does nothing for inputs that have not changed. Needs the Frame block bound.
    // The CPU path spreads the aerial volume over several frames.
    void update(const SkyView& v, gl::StateCache& s);
    void bindLuts(gl::StateCache& s) const;  // units 12..15
    // Full-screen sky at the far plane (scene pass state is set here).
    void draw(gl::StateCache& s, gl::DepthFunc func) const;

    bool gpuLuts() const { return gpu_; }
    const Atmosphere& atmosphere() const { return atmo_; }
    gl::Texture& transmittanceTex() { return transTex_; }
    gl::Texture& multiScatteringTex() { return msTex_; }
    gl::Texture& skyViewTex() { return skyTex_; }
    gl::Texture& aerialTex() { return apTex_; }
    GLuint fullscreenVao() const { return vao_.id(); }  // attribute-less triangle
    double lastSkyViewCpuMs() const { return skyCpuMs_; }
    double lastAerialCpuMs() const { return apCpuMs_; }

private:
    void setMediumUniforms(gl::Program& p, int steps) const;
    void upload(gl::Texture& t, const float* rgba, size_t texels, int zoffset, int depth);

    Atmosphere atmo_;
    bool gpu_ = false, haveSky_ = false, haveAp_ = false;
    gl::Program skyProg_, viewProg_, apProg_;
    gl::VertexArray vao_;
    gl::Texture transTex_, msTex_, skyTex_, apTex_;
    gl::Framebuffer skyFbo_;
    std::vector<gl::Framebuffer> apFbo_;  // one per slice: no re-attachment at run time
    SkyView lastSky_, lastAp_;
    std::vector<float> cpuSky_, cpuAp_;
    std::vector<uint16_t> half_;
    int apNext_ = 0, apPending_ = 0;
    double skyCpuMs_ = 0.0, apCpuMs_ = 0.0;
};

}  // namespace trike::render
