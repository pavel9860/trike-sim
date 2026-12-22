#include "render/camera.h"

namespace trike::render {

Mat4 Mat4::operator*(const Mat4& o) const {
    Mat4 r;
    for (int c = 0; c < 4; ++c)
        for (int row = 0; row < 4; ++row)
            r.at(row, c) = at(row, 0) * o.at(0, c) + at(row, 1) * o.at(1, c) + at(row, 2) * o.at(2, c) +
                           at(row, 3) * o.at(3, c);
    return r;
}

Mat4 Mat4::inverse() const {
    // Gauss-Jordan with partial pivoting in double.
    double a[4][8] = {};
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) a[r][c] = static_cast<double>(at(r, c));
        a[r][4 + r] = 1.0;
    }
    for (int col = 0; col < 4; ++col) {
        int piv = col;
        for (int r = col + 1; r < 4; ++r)
            if (std::fabs(a[r][col]) > std::fabs(a[piv][col])) piv = r;
        if (std::fabs(a[piv][col]) < 1e-30) return Mat4{};
        for (int c = 0; c < 8; ++c) {
            const double t = a[col][c];
            a[col][c] = a[piv][c];
            a[piv][c] = t;
        }
        const double inv = 1.0 / a[col][col];
        for (int c = 0; c < 8; ++c) a[col][c] *= inv;
        for (int r = 0; r < 4; ++r) {
            if (r == col) continue;
            const double f = a[r][col];
            for (int c = 0; c < 8; ++c) a[r][c] -= f * a[col][c];
        }
    }
    Mat4 out;
    for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c) out.at(r, c) = static_cast<float>(a[r][4 + c]);
    return out;
}

void Mat4::transform(const Vec3f& p, float out[4]) const {
    for (int r = 0; r < 4; ++r) out[r] = at(r, 0) * p.x + at(r, 1) * p.y + at(r, 2) * p.z + at(r, 3);
}
Vec3f Mat4::transformPoint(const Vec3f& p) const {
    float c[4];
    transform(p, c);
    const float iw = 1.0f / c[3];
    return {c[0] * iw, c[1] * iw, c[2] * iw};
}
Vec3f Mat4::transformDir(const Vec3f& d) const {
    return {at(0, 0) * d.x + at(0, 1) * d.y + at(0, 2) * d.z, at(1, 0) * d.x + at(1, 1) * d.y + at(1, 2) * d.z,
            at(2, 0) * d.x + at(2, 1) * d.y + at(2, 2) * d.z};
}

bool Frustum::sphereVisible(const Vec3f& c, float radius) const {
    for (const Plane& p : planes)
        if (p.distance(c) < -radius) return false;
    return true;
}
bool Frustum::aabbVisible(const Vec3f& lo, const Vec3f& hi) const {
    for (const Plane& p : planes) {
        const Vec3f v{p.n.x >= 0 ? hi.x : lo.x, p.n.y >= 0 ? hi.y : lo.y, p.n.z >= 0 ? hi.z : lo.z};
        if (p.distance(v) < 0.0f) return false;
    }
    return true;
}

void Camera::setLens(float fovY, float aspect, float nearPlane, float farPlane) {
    fovY_ = fovY;
    aspect_ = aspect;
    near_ = nearPlane;
    far_ = farPlane;
    tanY_ = std::tan(0.5f * fovY);
    update();
}

void Camera::setPose(const Vec3& positionNed, const Quat& qNb) {
    pos_ = positionNed;
    fwd_ = normalize(nedToRender(qNb.rotate({1, 0, 0})));
    right_ = normalize(nedToRender(qNb.rotate({0, 1, 0})));
    up_ = normalize(nedToRender(qNb.rotate({0, 0, -1})));
    update();
}

void Camera::setPoseEuler(const Vec3& positionNed, double heading, double pitch, double roll) {
    setPose(positionNed, Quat::fromEuler(roll, pitch, heading));
}

void Camera::setDepthMode(DepthMode m) {
    mode_ = m;
    update();
}

void Camera::update() {
    view_ = Mat4{};
    const Vec3f rows[3] = {right_, up_, -fwd_};
    for (int r = 0; r < 3; ++r) {
        view_.at(r, 0) = rows[r].x;
        view_.at(r, 1) = rows[r].y;
        view_.at(r, 2) = rows[r].z;
    }
    proj_ = Mat4{};
    proj_.at(0, 0) = 1.0f / (tanY_ * aspect_);
    proj_.at(1, 1) = 1.0f / tanY_;
    proj_.at(3, 2) = -1.0f;
    proj_.at(3, 3) = 0.0f;
    if (mode_ == DepthMode::ReversedZ) {  // z_clip = near, w = distance => depth = near / distance
        proj_.at(2, 2) = 0.0f;
        proj_.at(2, 3) = near_;
    } else {
        proj_.at(2, 2) = -(far_ + near_) / (far_ - near_);
        proj_.at(2, 3) = -2.0f * far_ * near_ / (far_ - near_);
    }
    viewProj_ = proj_ * view_;
}

Frustum Camera::frustum() const {
    Frustum f;
    const float tx = tanHalfX(), ty = tanY_;
    f.planes[0] = {normalize(right_ + fwd_ * tx), 0.0f};
    f.planes[1] = {normalize(-right_ + fwd_ * tx), 0.0f};
    f.planes[2] = {normalize(up_ + fwd_ * ty), 0.0f};
    f.planes[3] = {normalize(-up_ + fwd_ * ty), 0.0f};
    f.planes[4] = {fwd_, -near_};
    f.planes[5] = {-fwd_, far_};
    return f;
}

float Camera::logDepthCoef() const {
    return static_cast<float>(2.0 / std::log2(kLogDepthC * static_cast<double>(far_) + 1.0));
}

float Camera::depthAt(float w) const {
    switch (mode_) {
        case DepthMode::Logarithmic:
            return std::log2(1.0f + static_cast<float>(kLogDepthC) * w) * logDepthCoef() * 0.5f;
        case DepthMode::ReversedZ: return near_ / w;
        default: break;
    }
    return 0.5f * (far_ + near_) / (far_ - near_) - far_ * near_ / ((far_ - near_) * w) + 0.5f;
}

}  // namespace trike::render
