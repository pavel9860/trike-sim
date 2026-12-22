// Phone orientation as the trike's control bar. All rotations are relative to a calibration pose, so the
// unobservable heading reference of the game rotation vector cancels out.
// Screen frame: x right, y up, z out of the display towards the user.
#pragma once
#include "core/math.h"
#include "input/one_euro.h"

namespace trike::input {

// Matches Android's Surface.ROTATION_0/90/180/270.
enum class DisplayRotation { R0 = 0, R90 = 1, R180 = 2, R270 = 3 };

// Android (game) rotation vector -> device-to-world quaternion. Without w (hasW false) it is reconstructed.
Quat quatFromRotationVector(double x, double y, double z, double w, bool hasW);

// Screen axes expressed in device coordinates.
struct ScreenBasis {
    Vec3 right, up, out;
};
ScreenBasis screenBasis(DisplayRotation r);
Quat screenToDevice(DisplayRotation r);  // rotates screen vectors into device coordinates
// Rotation from the calibration pose to the current pose, expressed in the calibration screen frame.
Quat relativeScreenRotation(const Quat& qCal, const Quat& qCur, DisplayRotation r);

// q = swing(pitch, yaw: rotation vector in the screen plane) * twist(wheel about the out axis) [rad].
struct SwingTwist {
    double pitch{0.0}, yaw{0.0}, wheel{0.0};
    bool singular{false};  // swing of 180 deg: the twist is undefined and reported as zero
};
SwingTwist decomposeSwingTwist(const Quat& q);

// Angle -> command in [-1, 1]: clamp at range, deadzone (fraction of range), cubic expo.
struct AxisShape {
    double rangeRad{0.6};
    double deadzone{0.04};
    double expo{0.3};
    bool invert{false};
    double apply(double angle) const;
};

struct BarCommand {
    double barRoll{0.0};   // [-1, 1]; negative = bar left (wheel turned right) -> aircraft rolls right
    double barPitch{0.0};  // [-1, 1]; positive = bar forward (top of phone towards the user) -> nose up
    double steer{0.0};     // [-1, 1]; positive = nosewheel right
};

struct TiltConfig {
    OneEuroParams filter{};
    AxisShape roll{37.5 * kDeg, 0.04, 0.3, false};
    AxisShape pitch{22.5 * kDeg, 0.04, 0.3, false};
    AxisShape yaw{60.0 * kDeg, 0.04, 0.3, false};
    double maxGapS{0.25};  // longer sample gaps restart the filters
};

struct TiltInput {
    double t{0.0};  // sensor timestamp [s]
    Quat q{};       // device-to-world
    DisplayRotation rotation{DisplayRotation::R0};
};

struct TiltOutput {
    bool calibrated{false};
    SwingTwist raw{};
    double pitch{0.0}, yaw{0.0}, wheel{0.0};  // filtered [rad]
    BarCommand bar{};
};

class TiltController {
public:
    TiltController() : TiltController(TiltConfig{}) {}
    explicit TiltController(const TiltConfig& cfg);
    void calibrate(const Quat& q);  // neutral pose
    void calibrateOnNextSample() { pending_ = true; }
    bool calibrated() const { return calibrated_; }
    // A display rotation change re-calibrates at the current pose.
    TiltOutput update(const TiltInput& in);
    const TiltConfig& config() const { return cfg_; }
    void setConfig(const TiltConfig& cfg);

private:
    void resetFilters();
    TiltConfig cfg_;
    OneEuroFilter fPitch_, fYaw_, fWheel_;
    Quat cal_{};
    DisplayRotation rot_{DisplayRotation::R0};
    double lastT_{0.0};
    bool calibrated_{false}, pending_{false}, haveRot_{false}, haveT_{false};
};

}  // namespace trike::input
