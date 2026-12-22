#include "input/haptics.h"

#include <cmath>

#include "core/math.h"

namespace trike::input {
namespace {
double unit(double x) { return std::isfinite(x) ? clamp(x, 0.0, 1.0) : 0.0; }
}  // namespace

int HapticEnvelope::toAndroid(double a, double deadband) {
    if (!(a > deadband)) return 0;  // also rejects NaN
    return static_cast<int>(std::lround(1.0 + 254.0 * std::fmin(a, 1.0)));
}

// Perceptual mixing weights, tuned by intent rather than measured [low].
double HapticEnvelope::target(const HapticInput& in) {
    double engine = 0.0;
    const double firing = std::isfinite(in.firingHz) ? std::fmax(in.firingHz, 0.0) : 0.0;
    if (in.engineRunning && firing > 0.0) {
        const double rough = unit(in.roughness);
        const double idle = 1.0 - smoothstep(50.0, 150.0, firing);  // slow firing shakes the whole frame
        engine = 0.07 + 0.12 * idle + 0.55 * rough * (1.0 + idle) + 0.6 * smoothstep(0.7, 1.0, unit(in.load));
        engine *= 1.0 + rough * rng_.uniform(-0.5, 0.5);
    } else if (in.cranking) {
        engine = rng_.uniform(0.25, 0.55);
    }
    const double prop = 0.3 * unit(in.propVibration);
    double ground = 0.0;
    if (in.onGround && std::isfinite(in.groundSpeed))
        ground = 0.6 * unit(in.surfaceRoughness) * unit(std::fabs(in.groundSpeed) / 15.0) * rng_.uniform(0.5, 1.5);
    const double buffet = unit(in.stallBuffet);
    const double stall = buffet > 0.0 ? 0.7 * buffet * rng_.uniform(0.3, 1.0) : 0.0;
    auto mix = [](double a, double b) { return 1.0 - (1.0 - unit(a)) * (1.0 - unit(b)); };
    return mix(mix(mix(engine, prop), mix(ground, stall)), kick_);
}

HapticOutput HapticEnvelope::update(const HapticInput& in, double dt) {
    constexpr double kTick = 1.0 / kUpdateHz;
    if (std::isfinite(in.touchdownImpulse))  // latched: the event lasts one simulation step
        kick_ = std::fmax(kick_, unit(in.touchdownImpulse / 3.0));
    if (dt > 0.0) acc_ = std::fmin(acc_ + dt, 2.0 * kTick);
    HapticOutput out;
    if (acc_ >= kTick - 1e-9) {
        acc_ = std::fmin(acc_ - kTick, kTick);
        amp_ = unit(std::fmin(target(in), amp_ + kSlewPerS * kTick));
        kick_ *= std::exp(-kTick / 0.25);
        if (kick_ < kDeadband) kick_ = 0.0;
        const int a = toAndroid(amp_, kDeadband);
        out.send = a > 0 || last_ > 0;
        last_ = a;
    }
    out.android = last_;
    out.durationMs = last_ > 0 ? 60 : 0;
    out.amplitude = amp_;
    return out;
}

}  // namespace trike::input
