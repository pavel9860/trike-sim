#include "render/terrain/shadow_map.h"

#include <cmath>

namespace trike::render {

bool ShadowMap::init(int size, float radius, int taps, std::string* log) {
    size_ = size;
    radius_ = radius;
    taps_ = taps;
    active_ = false;
    if (!tex_.create2D(GL_DEPTH_COMPONENT24, size, size)) {
        if (log) *log += "shadow: depth texture allocation failed\n";
        return false;
    }
    tex_.setCompare(GL_LEQUAL);
    fbo_.create();
    fbo_.attachDepth(tex_);
    const GLenum none = GL_NONE;
    glDrawBuffers(1, &none);
    glReadBuffer(GL_NONE);
    const bool ok = fbo_.complete();
    if (ok) {
        glClearDepthf(1.0f);
        glDepthMask(GL_TRUE);
        glClear(GL_DEPTH_BUFFER_BIT);
    }
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    if (!ok && log) *log += "shadow: FBO incomplete: " + std::to_string(size) + "\n";
    return ok;
}

void ShadowMap::params(float out[4]) const {
    out[0] = size_ > 0 ? 1.0f / float(size_) : 0.0f;
    out[1] = size_ > 0 ? 3.0f * radius_ / float(size_) : 0.0f;
    out[2] = active_ ? 1.0f : 0.0f;
    out[3] = float(taps_);
}

void ShadowMap::render(Renderer& r, const Camera& cam, const Vec3f& sunDir, const Vec3& focusNed) {
    draws_ = 0;
    active_ = false;
    if (sunDir.y < 0.02f || size_ == 0) return;
    // Quantised direction (about 0.2 deg): the map basis only changes now and then as the sun moves.
    const float q = 300.0f;
    Vec3f l = normalize({std::round(sunDir.x * q) / q, std::round(sunDir.y * q) / q, std::round(sunDir.z * q) / q});
    l.y = std::max(l.y, 0.02f);
    l = normalize(l);
    const Vec3f ref = std::fabs(l.y) > 0.99f ? Vec3f{1.0f, 0.0f, 0.0f} : Vec3f{0.0f, 1.0f, 0.0f};
    const Vec3f right = normalize(cross(ref, l)), up = cross(l, right);
    // Focus in absolute render axes (x east, y up, z south), snapped to whole texels across the light.
    const double fx = focusNed.y, fy = -focusNed.z, fz = -focusNed.x;
    const double texel = 2.0 * double(radius_) / double(size_);
    const auto dotD = [](const Vec3f& a, double x, double y, double z) {
        return double(a.x) * x + double(a.y) * y + double(a.z) * z;
    };
    const double a = std::floor(dotD(right, fx, fy, fz) / texel) * texel;
    const double b = std::floor(dotD(up, fx, fy, fz) / texel) * texel;
    const double c = dotD(l, fx, fy, fz);
    const Vec3 camAbs{cam.positionNed().y, -cam.positionNed().z, -cam.positionNed().x};
    const Vec3f centre{float(double(right.x) * a + double(up.x) * b + double(l.x) * c - camAbs.x),
                       float(double(right.y) * a + double(up.y) * b + double(l.y) * c - camAbs.y),
                       float(double(right.z) * a + double(up.z) * b + double(l.z) * c - camAbs.z)};
    const float depth = std::max(4.0f * radius_, 500.0f);
    Mat4 vp;
    const float inv = 1.0f / radius_;
    const Vec3f rows[3] = {right * inv, up * inv, l * (-1.0f / depth)};
    for (int row = 0; row < 3; ++row) {
        vp.at(row, 0) = rows[row].x;
        vp.at(row, 1) = rows[row].y;
        vp.at(row, 2) = rows[row].z;
        vp.at(row, 3) = -dot(rows[row], centre);
    }
    Mat4 bias;
    for (int i = 0; i < 3; ++i) {
        bias.at(i, i) = 0.5f;
        bias.at(i, 3) = 0.5f;
    }
    matrix_ = bias * vp;
    lightViewProj_ = vp;

    gl::StateCache& s = r.state();
    s.invalidate();
    fbo_.bind();
    s.viewport(0, 0, size_, size_);
    s.depth(true, true, gl::DepthFunc::LEqual);
    s.blend(gl::Blend::Off);
    s.cull(gl::Cull::Off);
    glDisable(GL_SCISSOR_TEST);
    glClearDepthf(1.0f);
    glClear(GL_DEPTH_BUFFER_BIT);
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(1.5f, 2.0f);
    const int before = r.stats().drawCalls;
    const ShadowContext ctx{r, s, vp, centre, radius_ * 1.42f};
    for (IShadowCaster* caster : r.shadowCasters()) caster->drawShadow(ctx);
    draws_ = r.stats().drawCalls - before;
    glDisable(GL_POLYGON_OFFSET_FILL);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    s.invalidate();
    active_ = true;
}

}  // namespace trike::render
