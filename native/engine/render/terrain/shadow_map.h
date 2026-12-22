// Stable, texel-snapped sun shadow map around a focus point; calls every IShadowCaster of the renderer.
#pragma once
#include "render/renderer.h"

namespace trike::render {

class ShadowMap {
public:
    bool init(int size, float radius, int taps, std::string* log);
    // Renders the map (own FBO). focus is NED; inactive (no pass) while the sun is below the horizon.
    void render(Renderer& r, const Camera& cam, const Vec3f& sunDir, const Vec3& focusNed);
    void deactivate() { active_ = false; }

    bool active() const { return active_; }
    const gl::Texture& texture() const { return tex_; }
    // Camera-relative world -> shadow texture coordinates and depth, all in [0, 1].
    const Mat4& matrix() const { return matrix_; }
    // Camera-relative world -> light clip (GL -1..1), as given to the casters.
    const Mat4& lightViewProj() const { return lightViewProj_; }
    int size() const { return size_; }
    float radius() const { return radius_; }
    int lastDraws() const { return draws_; }
    // For receivers: x = 1/size, y = normal offset [m], z = active, w = PCF taps.
    void params(float out[4]) const;

private:
    gl::Texture tex_;
    gl::Framebuffer fbo_;
    Mat4 matrix_, lightViewProj_;
    int size_ = 0, taps_ = 1, draws_ = 0;
    float radius_ = 100.0f;
    bool active_ = false;
};

}  // namespace trike::render
