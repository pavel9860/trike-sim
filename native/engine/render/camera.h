// Float maths of the render layer and the camera. Render frame: camera-relative metres, x East, y Up, z South.
#pragma once
#include <cmath>

#include "core/math.h"

namespace trike::render {

struct Vec3f {
    float x{0.0f}, y{0.0f}, z{0.0f};
};
constexpr Vec3f operator+(const Vec3f& a, const Vec3f& b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
constexpr Vec3f operator-(const Vec3f& a, const Vec3f& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
constexpr Vec3f operator-(const Vec3f& a) { return {-a.x, -a.y, -a.z}; }
constexpr Vec3f operator*(const Vec3f& a, float s) { return {a.x * s, a.y * s, a.z * s}; }
constexpr Vec3f operator*(float s, const Vec3f& a) { return a * s; }
constexpr Vec3f operator*(const Vec3f& a, const Vec3f& b) { return {a.x * b.x, a.y * b.y, a.z * b.z}; }
constexpr float dot(const Vec3f& a, const Vec3f& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
constexpr Vec3f cross(const Vec3f& a, const Vec3f& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline float length(const Vec3f& a) { return std::sqrt(dot(a, a)); }
inline Vec3f normalize(const Vec3f& a) {
    const float n = length(a);
    return n > 0.0f ? a * (1.0f / n) : a;
}

inline Vec3f toVec3f(const Vec3& v) {
    return {static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z)};
}
inline Vec3f nedToRender(const Vec3& v) {
    return {static_cast<float>(v.y), static_cast<float>(-v.z), static_cast<float>(-v.x)};
}
inline Vec3 renderToNed(const Vec3f& v) {
    return {-static_cast<double>(v.z), static_cast<double>(v.x), -static_cast<double>(v.y)};
}

// Column-major 4x4 matrix (the GL layout).
struct Mat4 {
    float m[16]{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    float at(int row, int col) const { return m[col * 4 + row]; }
    float& at(int row, int col) { return m[col * 4 + row]; }
    Mat4 operator*(const Mat4& o) const;
    Mat4 inverse() const;  // identity if singular
    void transform(const Vec3f& p, float out[4]) const;  // (p, 1) without the divide
    Vec3f transformPoint(const Vec3f& p) const;          // with the perspective divide
    Vec3f transformDir(const Vec3f& d) const;            // upper 3x3 only
};

struct Plane {
    Vec3f n;          // unit, pointing into the volume
    float d{0.0f};
    float distance(const Vec3f& p) const { return dot(n, p) + d; }
};

struct Frustum {
    Plane planes[6];  // left, right, bottom, top, near, far (camera-relative)
    bool sphereVisible(const Vec3f& centre, float radius) const;
    bool aabbVisible(const Vec3f& lo, const Vec3f& hi) const;
};

// Split: standard depth in two ranges, for GPUs without EXT_clip_control (Mali). Near objects (the trike, a few metres
// away) get their own near plane and the front of the depth range; the landscape can then start much further out.
// Unlike the logarithmic mode nothing writes gl_FragDepth, so hidden surfaces are rejected before shading.
enum class DepthMode { Standard, Logarithmic, ReversedZ, Split };

class Camera {
public:
    static constexpr double kLogDepthC = 1.0;  // Outerra log depth: D = log2(C w + 1) / log2(C far + 1)

    void setLens(float fovY, float aspect, float nearPlane, float farPlane);
    void setPose(const Vec3& positionNed, const Quat& qNb);  // body frame x forward, y right, z down
    void setPoseEuler(const Vec3& positionNed, double heading, double pitch, double roll = 0.0);
    void setDepthMode(DepthMode m);

    const Vec3& positionNed() const { return pos_; }
    double altitudeMsl() const { return -pos_.z; }
    Vec3f relative(const Vec3& ned) const { return nedToRender(ned - pos_); }  // subtract in double, then cast
    Vec3f forward() const { return fwd_; }
    Vec3f right() const { return right_; }
    Vec3f up() const { return up_; }
    float fovY() const { return fovY_; }
    float aspect() const { return aspect_; }
    float nearPlane() const { return near_; }
    float farPlane() const { return far_; }
    float tanHalfY() const { return tanY_; }
    float tanHalfX() const { return tanY_ * aspect_; }
    DepthMode depthMode() const { return mode_; }

    const Mat4& view() const { return view_; }  // rotation only: inputs are camera-relative
    const Mat4& proj() const { return proj_; }  // ReversedZ: infinite far, clip z in [0, w]
    const Mat4& viewProj() const { return viewProj_; }
    Frustum frustum() const;  // independent of the depth mode (keeps the far plane)

    float logDepthCoef() const;  // 2 / log2(C far + 1), as used by finalizeClip()
    float depthAt(float viewDistance) const;  // window depth of a point at that distance along the view axis

private:
    void update();
    Vec3 pos_{};
    Vec3f fwd_{0, 0, -1}, right_{1, 0, 0}, up_{0, 1, 0};
    float fovY_ = 1.0f, aspect_ = 1.0f, near_ = 0.2f, far_ = 30000.0f, tanY_ = 0.5463025f;
    DepthMode mode_ = DepthMode::Standard;
    Mat4 view_, proj_, viewProj_;
};

}  // namespace trike::render
