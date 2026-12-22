#include "sim/power/engine_model.h"

#include "core/math.h"

namespace trike {
namespace {
constexpr double kPiIdle = 0.10;  // manifold pressure giving zero indicated torque [atm] [low]

double curve(const std::array<double, kTorquePoints>& x, const std::array<double, kTorquePoints>& y, double at) {
    if (at <= x[0]) return y[0];
    for (size_t i = 1; i < x.size(); ++i)
        if (at <= x[i]) return lerp(y[i - 1], y[i], (at - x[i - 1]) / (x[i] - x[i - 1]));
    return y[x.size() - 1];
}
}  // namespace

EngineSpec engineSpec(EngineType t) {
    EngineSpec s;
    s.type = t;
    if (t == EngineType::Rotax912UL) {
        // Anchors quoted in tests/power: 103 Nm at 4800, 58.0 kW at 5500, 59.6 kW at 5800, 24.0 / 22.6 l/h.
        s.rpm = {800, 1600, 2500, 3500, 4200, 4800, 5500, 5800, 6200, 7000};
        s.torque = {62, 76, 86, 95, 100, 103, 100.7, 98.13, 89, 62};
        s.fuel = {2.6, 5.6, 9.4, 14.2, 17.6, 20.2, 22.6, 24.0, 24.6, 22.0};
    } else {
        // 48 kW at 6500 and 6800, 75 Nm at 6000, 26.5 l/h.
        s.cylinders = 2;
        s.strokes = 2;
        s.displacementM3 = 0.5804e-3;
        s.gearRatio = 2.58;
        s.crankInertia = 0.045;
        s.maxRpm = 6800.0;
        s.idleRpm = 1960.0;
        s.checkRpm = 4000.0;
        s.maxDropRpm = 300.0;
        s.maxDiffRpm = 0.0;
        s.dropA = 0.07;
        s.dropB = 0.075;
        s.fmep0 = 0.7e5;
        s.fmepSlope = 12.0;
        s.rpm = {800, 2000, 3000, 4000, 5000, 5500, 6000, 6500, 6800, 7600};
        s.torque = {30, 41, 47, 56, 68, 73, 75, 70.52, 67.41, 46};
        s.fuel = {2.0, 6.0, 9.5, 14.5, 20.5, 23.5, 25.3, 26.1, 26.5, 25.0};
    }
    return s;
}

double EngineModel::powerFactor(const AirData& air) {
    const double delta = std::fmax(air.p, 0.0) / 101325.0;
    if (delta <= 0.0 || air.T <= 0.0) return 0.0;
    const double tStd = 288.15 * std::pow(delta, 0.190263);
    const double sigma = delta * 288.15 / tStd;
    return std::fmax(sigma - (1.0 - sigma) / 7.55, 0.0) * tStd / air.T;
}

double EngineModel::frictionTorque(double rpm) const {
    const double fmep = spec_.fmep0 + spec_.fmepSlope * std::fmax(rpm, 0.0);
    const double revs = spec_.strokes == 4 ? 4.0 * kPi : 2.0 * kPi;
    return fmep * spec_.displacementM3 / revs;
}

double EngineModel::fullThrottleTorque(double rpm, const AirData& air) const {
    return curve(spec_.rpm, spec_.torque, rpm) * powerFactor(air);
}

double EngineModel::chargeFraction(double rpm, double throttle) const {
    const double th = clamp(throttle, 0.0, 1.0);
    // Plate area (idle stop + opening) against the engine's swallowing demand, which grows with speed.
    const double a = idleArea_ + (1.0 - idleArea_) * th * th * (0.4 + 0.6 * th);
    const double d = std::fmax(rpm, 600.0) / spec_.maxRpm;
    const double x = 2.2 * a / d, x1 = 2.2 / d;
    return (x / std::sqrt(1.0 + x * x)) / (x1 / std::sqrt(1.0 + x1 * x1));
}

double EngineModel::piWotIsa(double rpm) const { return 0.985 - 0.05 * sq(clamp(rpm / spec_.maxRpm, 0.0, 1.3)); }

double EngineModel::brakeTorque(double rpm, double throttle, const AirData& air, double spark, double charge,
                                double* pi) const {
    const double fr = frictionTorque(rpm);
    // Indicated torque at full throttle, chosen so that brake torque follows the published curve times powerFactor.
    const double wot = fullThrottleTorque(rpm, air) + fr;
    const double frac = chargeFraction(rpm, throttle) * clamp(charge, 0.0, 1.2);
    if (pi) {
        // Manifold pressure recovers faster than torque as the plate opens (pumping losses): frac^(5/8) [low].
        const double r = std::sqrt(std::fmax(frac, 0.0));
        const double x = r * std::sqrt(std::sqrt(r));
        *pi = (kPiIdle + (piWotIsa(rpm) - kPiIdle) * x) * air.p / 101325.0;
    }
    return wot * frac * clamp(spark, 0.0, 1.0) - fr;
}

double EngineModel::fuelFlowLph(double rpm, double pi, const AirData& air) const {
    const double delta = std::fmax(air.p, 1.0) / 101325.0;
    const double x = clamp((pi / delta - kPiIdle) / (piWotIsa(rpm) - kPiIdle), 0.0, 1.1);
    const double lean = 1.0 - 0.06 * (1.0 - smoothstep(0.9, 1.0, std::pow(x, 1.6)));  // part-throttle mixture
    // Fuel follows indicated power: invert the manifold-pressure relation of brakeTorque.
    return curve(spec_.rpm, spec_.fuel, rpm) * std::pow(x, 1.6) * lean * powerFactor(air);
}

}  // namespace trike
