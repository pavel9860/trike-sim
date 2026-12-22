#include "input/tilt.h"

#include <cmath>

namespace trike::input {

Quat quatFromRotationVector(double x, double y, double z, double w, bool hasW) {
    if (!hasW) w = std::sqrt(std::fmax(0.0, 1.0 - x * x - y * y - z * z));
    const double n2 = w * w + x * x + y * y + z * z;
    if (!(n2 > 1e-12) || !std::isfinite(n2)) return {};
    return Quat{w, x, y, z}.normalized();
}

ScreenBasis screenBasis(DisplayRotation r) {
    const Vec3 out{0, 0, 1};
    switch (r) {
        case DisplayRotation::R90: return {{0, -1, 0}, {1, 0, 0}, out};
        case DisplayRotation::R180: return {{-1, 0, 0}, {0, -1, 0}, out};
        case DisplayRotation::R270: return {{0, 1, 0}, {-1, 0, 0}, out};
        case DisplayRotation::R0: break;
    }
    return {{1, 0, 0}, {0, 1, 0}, out};
}

Quat screenToDevice(DisplayRotation r) {
    return Quat::fromAxisAngle({0, 0, 1}, -0.5 * kPi * static_cast<int>(r));
}

Quat relativeScreenRotation(const Quat& qCal, const Quat& qCur, DisplayRotation r) {
    const Quat s = screenToDevice(r);
    return (s.conj() * (qCal.conj() * qCur) * s).normalized();
}

SwingTwist decomposeSwingTwist(const Quat& q) {
    SwingTwist out;
    const double n2 = q.w * q.w + q.z * q.z;
    Quat twist{};
    if (n2 > 1e-20) {
        const double k = (q.w < 0.0 ? -1.0 : 1.0) / std::sqrt(n2);  // twist angle in [-pi, pi]
        twist = {q.w * k, 0.0, 0.0, q.z * k};
        out.wheel = 2.0 * std::atan2(twist.z, twist.w);
    } else {
        out.singular = true;
    }
    Quat s = q * twist.conj();
    if (s.w < 0.0) s = {-s.w, -s.x, -s.y, -s.z};
    const double v = std::hypot(s.x, s.y);
    if (v > 1e-15) {
        const double k = 2.0 * std::atan2(v, s.w) / v;
        out.pitch = s.x * k;
        out.yaw = s.y * k;
    }
    return out;
}

double AxisShape::apply(double angle) const {
    if (!std::isfinite(angle) || !(rangeRad > 0.0)) return 0.0;
    double u = std::fmin(std::fabs(angle) / rangeRad, 1.0);
    if (u <= deadzone) return 0.0;
    u = (u - deadzone) / (1.0 - deadzone);
    const double y = expo * u * u * u + (1.0 - expo) * u;
    return (angle < 0.0) != invert ? -y : y;
}

TiltController::TiltController(const TiltConfig& cfg) : cfg_(cfg) { resetFilters(); }

void TiltController::setConfig(const TiltConfig& cfg) {
    cfg_ = cfg;
    resetFilters();
}

void TiltController::resetFilters() {
    fPitch_ = fYaw_ = fWheel_ = OneEuroFilter(cfg_.filter);
    haveT_ = false;
}

void TiltController::calibrate(const Quat& q) {
    cal_ = q.normalized();
    calibrated_ = true;
    pending_ = false;
    haveRot_ = false;
    resetFilters();
}

TiltOutput TiltController::update(const TiltInput& in) {
    if (pending_ || (calibrated_ && haveRot_ && in.rotation != rot_)) calibrate(in.q);
    TiltOutput o;
    if (!calibrated_) return o;
    rot_ = in.rotation;
    haveRot_ = true;
    o.calibrated = true;
    o.raw = decomposeSwingTwist(relativeScreenRotation(cal_, in.q, rot_));

    double dt = haveT_ ? in.t - lastT_ : 0.0;
    if (haveT_ && dt > cfg_.maxGapS) resetFilters();
    lastT_ = in.t;
    haveT_ = true;
    // Unwrap the twist so that crossing +-180 deg does not sweep the filter through zero.
    const double w = fWheel_.primed() ? fWheel_.value() + wrapPi(o.raw.wheel - fWheel_.value()) : o.raw.wheel;
    o.pitch = fPitch_.filter(o.raw.pitch, dt);
    o.yaw = fYaw_.filter(o.raw.yaw, dt);
    o.wheel = wrapPi(fWheel_.filter(w, dt));
    o.bar.barRoll = cfg_.roll.apply(o.wheel);
    o.bar.barPitch = cfg_.pitch.apply(o.pitch);
    o.bar.steer = cfg_.yaw.apply(-o.yaw);  // back of the phone aimed right is a negative rotation about up
    return o;
}

}  // namespace trike::input
