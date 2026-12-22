// The pilot's arms and gloved hands: one skinned mesh per detail level and the two-bone solver that poses it.
// The hands are rigid with the control bar (wing); the sleeves follow by inverse kinematics from shoulders rigid
// with the carriage. When the bar is out of reach the shoulders move towards it instead of the sleeves stretching.
// CPU only (no GL).
#pragma once
#include "render/aircraft/trike_geometry.h"

namespace trike::render::aircraft {

// Relative wing attitude (AircraftPose::wingPitch / wingRoll) reached with the bar at its stops [rad]:
// travel / lever of the pilot model in the flight dynamics.
constexpr float kBarPitchMin = -0.15f, kBarPitchMax = 0.43f, kBarRollMax = 0.275f;

// Bones per arm: upper arm, forearm, hand; left arm first. A vertex stores uv[0] = bone + blend towards bone + 1.
constexpr int kBonesPerArm = 3, kArmBones = 2 * kBonesPerArm;

// Rigid transform in carriage body coordinates.
struct Bone {
    Vec3f x{1, 0, 0}, y{0, 1, 0}, z{0, 0, 1}, t{};
    Vec3f rotate(const Vec3f& v) const { return x * v.x + y * v.y + z * v.z; }
    Vec3f apply(const Vec3f& p) const { return rotate(p) + t; }
};

struct ArmJoints {
    Vec3f shoulder, elbow, wrist;
};

struct ArmPose {
    Bone bone[kArmBones];
    ArmJoints arm[2];  // left, right
    float lean = 0.0f;  // how far the shoulders moved forward to reach [m]
};

ArmPose solveArms(const TrikeDims& d, float wingPitch, float wingRoll);

// Posed position of a mesh vertex (the CPU twin of the skinning vertex shader).
Vec3f skinned(const ArmPose& pose, const Vertex& v);

// detail 0: cockpit view (separate fingers, folds); 1: external near; 2: external far. All parts are in
// Group::Pilot; "glove", "finger", "thumb", "cuff", "sleeve" name them.
Mesh buildPilotArms(const TrikeDims& d, int detail);

}  // namespace trike::render::aircraft
