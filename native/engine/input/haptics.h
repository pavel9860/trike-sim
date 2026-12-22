// Synthesises the amplitude of the phone's vibrator from the airframe vibration: engine (rough idle, take-off
// power), propeller, taxiing, stall buffet and touchdown. Output changes at 25 Hz with a slew limit, which is
// about what a phone actuator and the vibrator service can follow. Deterministic for a given seed.
#pragma once
#include <cstdint>

#include "core/rng.h"

namespace trike::input {

struct HapticInput {
    bool engineRunning{false};
    bool cranking{false};           // starter engaged
    double firingHz{0.0};           // engine firing frequency
    double load{0.0};               // [0, 1] throttle / manifold load
    double roughness{0.0};          // [0, 1] combustion irregularity
    double propVibration{0.0};      // [0, 1] prop imbalance / blade disturbance
    bool onGround{false};
    double groundSpeed{0.0};        // [m/s]
    double surfaceRoughness{0.0};   // [0, 1]
    double stallBuffet{0.0};        // [0, 1]
    double touchdownImpulse{0.0};   // sink rate at touchdown [m/s], non-zero only on the step it happens
};

// Field order lets a command be written as {send, android, durationMs}.
struct HapticOutput {
    bool send{false};       // issue a vibrator command now
    int android{0};         // VibrationEffect amplitude 0..255; 0 = cancel
    int durationMs{0};      // one-shot length, overlapping the next update
    double amplitude{0.0};  // [0, 1]
};

class HapticEnvelope {
public:
    static constexpr double kUpdateHz = 25.0;
    static constexpr double kSlewPerS = 8.0;  // maximum rise of the amplitude
    static constexpr double kDeadband = 0.04;

    explicit HapticEnvelope(uint64_t seed = 1) : rng_(seed) {}
    HapticOutput update(const HapticInput& in, double dt);
    static int toAndroid(double amplitude, double deadband);

private:
    double target(const HapticInput& in);
    Rng rng_;
    double amp_{0.0}, acc_{0.0}, kick_{0.0};
    int last_{0};
};

}  // namespace trike::input
