#include "sim/power/powerplant.h"

#include "core/math.h"

namespace trike {
namespace {
constexpr double kRadPerRpm = 2.0 * kPi / 60.0;
constexpr double kSparkRpm = 220.0;   // ignition needs this cranking speed
constexpr double kStallRpm = 700.0;   // a running engine dies below this
constexpr double kStarterNm = 75.0;   // stall torque of the starter at the crank [low]
constexpr double kStarterFreeRpm = 850.0;

double lag(double x, double target, double dt, double tau) { return x + (target - x) * (dt / (tau + dt)); }
}  // namespace

PowerplantConfig defaultConfig(EngineType t) {
    PowerplantConfig c;
    c.engine = engineSpec(t);
    const bool four = t == EngineType::Rotax912UL;
    // 912: Warp Drive 1.72 m at the 11 deg setting and static 5100 rpm (P&M Quik), both quoted in tests/power.
    // 582: smaller diameter and its setting are estimates [low]; static 6400 rpm quoted there.
    c.documentedTipPitchDeg = 11.0;
    c.prop = four ? warpDriveProp(1.708, 11.0, 0.760, 36.0) : warpDriveProp(1.625, 11.0, 0.704, 30.8);
    SectionPolar& p = c.prop.polar;
    p.cd0 = four ? 0.0064 : 0.0129;
    p.clMax = four ? 0.80 : 0.876;
    p.stallWidthDeg = four ? 1.5 : 4.05;
    p.stallDelay = four ? 8.0 : 6.8;
    p.liftSlope = four ? 4.8 : 4.855;
    c.staticRpmTarget = four ? 5100.0 : 6400.0;
    if (!four) c.tankL = 50.0;
    return c;
}

namespace {
Powerplant prepared(EngineType t) {
    Powerplant p;
    p.init(defaultConfig(t), 0);
    return p;
}
}  // namespace

void Powerplant::init(EngineType t, uint64_t seed) {
    // Pitch setting and propeller tables take ~0.1 s: too long for a restart of the flight.
    if (t == EngineType::Rotax912UL) {
        static const Powerplant four = prepared(EngineType::Rotax912UL);
        *this = four;
    } else {
        static const Powerplant two = prepared(EngineType::Rotax582);
        *this = two;
    }
    rng_ = Rng(seed);
}

void Powerplant::init(const PowerplantConfig& c, uint64_t seed) {
    engine_.init(c.engine);
    documentedPitch_ = c.documentedTipPitchDeg;
    tankL_ = fuel_ = c.tankL;
    rng_ = Rng(seed);
    const EngineSpec& s = engine_.spec();
    PropSpec ps = c.prop;
    if (c.staticRpmTarget > 0.0) {
        // Ground-adjust the blades: at full throttle the absorbed torque must equal the engine's at the target.
        const double rpm = c.staticRpmTarget;
        const double wp = rpm * kRadPerRpm / s.gearRatio;
        const double want = engine_.fullThrottleTorque(rpm, kIsaSeaLevel) * s.gearRatio;
        double lo = 4.0, hi = 20.0;
        for (int it = 0; it < 20; ++it) {
            ps.tipPitchDeg = 0.5 * (lo + hi);
            prop_.setGeometry(ps);
            if (prop_.solve(wp, 0.0, kIsaSeaLevel.rho).torque > want) hi = ps.tipPitchDeg;
            else lo = ps.tipPitchDeg;
        }
        ps.tipPitchDeg = 0.5 * (lo + hi);
    }
    prop_.init(ps);
    // Idle-stop screw: set for the warm idle speed at ISA sea level.
    double lo = 0.005, hi = 0.4;
    for (int it = 0; it < 30; ++it) {
        engine_.setIdleStop(0.5 * (lo + hi));
        if (netTorque(s.idleRpm, 0.0, 1.0, 0.0, kIsaSeaLevel) > 0.0) hi = engine_.idleStop();
        else lo = engine_.idleStop();
    }
    omega_ = 0.0;
    thr_ = -1.0;
    cycleGain_ = 1.0;
    wander_ = roughness_ = phase_ = 0.0;
    catchTime_ = -1.0;
    running_ = false;
    noiseOn_ = true;
    out_ = PowerOutput{};
    out_.fuelL = fuel_;
}

double Powerplant::sparkFactor(bool a, bool b) const {
    if (a && b) return 1.0;
    if (a) return 1.0 - engine_.spec().dropA;
    if (b) return 1.0 - engine_.spec().dropB;
    return 0.0;
}

// Crankshaft torque surplus of a warm engine driving the prop.
double Powerplant::netTorque(double rpm, double throttle, double spark, double v, const AirData& air) const {
    const double g = engine_.spec().gearRatio;
    return engine_.brakeTorque(rpm, throttle, air, spark, 1.0) - prop_.eval(rpm * kRadPerRpm / g, v, air.rho).torque / g;
}

double Powerplant::steadyRpm(double throttle, int ign, double v, const AirData& air) const {
    const double spark = sparkFactor((ign & 1) != 0, (ign & 2) != 0);
    double lo = kStallRpm, hi = 8000.0;
    for (int it = 0; it < 40; ++it) {
        const double m = 0.5 * (lo + hi);
        if (netTorque(m, throttle, spark, v, air) > 0.0) lo = m; else hi = m;
    }
    return 0.5 * (lo + hi);
}

double Powerplant::throttleForRpm(double rpm, int ign, double v, const AirData& air) const {
    const double spark = sparkFactor((ign & 1) != 0, (ign & 2) != 0);
    double lo = 0.0, hi = 1.0;
    for (int it = 0; it < 40; ++it) {
        const double m = 0.5 * (lo + hi);
        if (netTorque(rpm, m, spark, v, air) > 0.0) hi = m; else lo = m;
    }
    return 0.5 * (lo + hi);
}

void Powerplant::startRunningWarm(double rpm, const AirData& air) {
    omega_ = std::fmax(rpm, 0.0) * kRadPerRpm;
    running_ = true;
    thr_ = -1.0;
    catchTime_ = -1.0;
    cycleGain_ = 1.0;
    wander_ = roughness_ = 0.0;
    const double amb = air.T - 273.15;
    const bool four = engine_.spec().strokes == 4;
    out_.coolantT = four ? amb + 55.0 : amb + 50.0;
    out_.cht = four ? amb + 70.0 : amb + 90.0;
    out_.oilT = four ? amb + 65.0 : out_.coolantT;
    out_.egt = four ? 650.0 : 450.0;
    out_.state = EngineState::Running;
    out_.rpm = omega_ / kRadPerRpm;
}

// Draws the combustion quality of the next firing interval.
void Powerplant::newCycle(double rpm, double frac) {
    ++out_.cycles;
    const EngineSpec& s = engine_.spec();
    const double low = 1.0 - smoothstep(2500.0, 4500.0, rpm);
    double rough = 0.03 + 0.09 * low;
    double sigma = 0.02 + 0.05 * low;
    double missP = 0.0;
    if (s.strokes == 2) {
        // Four-stroking: at light load a two-stroke skips cycles while residual gas is scavenged.
        const double light = (1.0 - smoothstep(0.25, 0.65, frac)) * (1.0 - smoothstep(3000.0, 5200.0, rpm));
        missP = 0.10 * light;
        rough += 0.45 * light;
    }
    // Take-off power: hard combustion shakes the mounts a little.
    rough += 0.10 * smoothstep(0.85, 1.0, frac);
    roughness_ = clamp(rough, 0.0, 1.0);
    if (!noiseOn_) { cycleGain_ = 1.0; return; }
    double g = 1.0 + sigma * clamp(rng_.gauss(), -3.0, 3.0);
    if (missP > 0.0) g *= (rng_.uniform() < missP ? 0.45 : 1.0) / (1.0 - 0.55 * missP);  // mean-preserving
    cycleGain_ = g;
}

void Powerplant::thermal(double dt, double v, const AirData& air, bool firing, double fuelLph) {
    const EngineSpec& s = engine_.spec();
    const bool four = s.strokes == 4;
    const double amb = air.T - 273.15;
    const double rpm = out_.rpm;
    // Heat input follows fuel flow; cooling air follows airspeed plus some slipstream.
    const double heat = clamp(fuelLph / s.fuel[8], 0.0, 1.1);
    const double cool = std::sqrt(30.0 / (15.0 + std::fmax(v, 0.0) + 0.5 * out_.slipstreamDv));
    const double h06 = heat > 0.0 ? std::pow(heat, 0.6) : 0.0;
    double coolant = amb + (four ? 75.0 : 55.0) * h06 * cool;
    if (!four) coolant = std::fmin(coolant, 76.0);  // thermostat / radiator capacity
    const double cht = firing ? coolant + (four ? 22.0 : 55.0) * h06 + 6.0 : amb;
    const double oil = firing ? amb + (four ? 90.0 : 55.0) * h06 * cool + 15.0 * clamp(rpm / s.maxRpm, 0.0, 1.0) : amb;
    double egt = amb;
    if (firing) egt = four ? 560.0 + 280.0 * std::sqrt(heat) : 380.0 + 240.0 * std::sqrt(heat);
    const double vent = rpm > 100.0 ? 1.0 : 3.0;  // soak-back is slow with nothing circulating
    out_.coolantT = lag(out_.coolantT, firing ? coolant : amb, dt, firing ? 45.0 : 250.0 * vent);
    out_.cht = lag(out_.cht, cht, dt, firing ? 30.0 : 200.0 * vent);
    out_.oilT = lag(out_.oilT, oil, dt, firing ? 100.0 : 400.0 * vent);
    out_.egt = lag(out_.egt, egt, dt, firing ? 1.5 : 25.0);
    if (four && rpm > 0.0) {
        const double visc = 1.0 + 0.5 * clamp((80.0 - out_.oilT) / 60.0, -0.4, 1.0);  // thick when cold
        const double raw = 1.05e-3 * rpm * visc;
        out_.oilP = raw / std::sqrt(std::sqrt(1.0 + sq(sq(raw / 4.8))));  // soft relief valve
    } else {
        out_.oilP = 0.0;
    }
}

void Powerplant::substep(double dt, const PowerInput& in, double v, const AirData& air) {
    const EngineSpec& s = engine_.spec();
    const double g = s.gearRatio;
    const double cmd = clamp(in.throttle, 0.0, 1.0);
    thr_ = thr_ < 0.0 ? cmd : lag(thr_, cmd, dt, 0.08);
    double rpm = omega_ / kRadPerRpm;
    const bool ign = in.ignA || in.ignB;
    const bool fuelled = fuel_ > 0.0;

    // Ignition state machine.
    if (!ign || !fuelled || rpm < (in.starter ? kSparkRpm : kStallRpm)) {
        running_ = false;
    }
    if (!running_ && ign && fuelled) {
        if (in.starter && rpm >= kSparkRpm) {
            if (catchTime_ < 0.0) catchTime_ = noiseOn_ ? rng_.uniform(0.15, 0.45) : 0.3;
            catchTime_ -= dt;
            if (catchTime_ <= 0.0) running_ = true;
        } else if (rpm > 900.0) {
            running_ = true;  // restart while windmilling
        }
    }
    if (running_ || !in.starter || !ign) catchTime_ = -1.0;

    // Combustion events.
    const double frac = engine_.chargeFraction(rpm, thr_);
    if (running_) {
        phase_ += dt * rpm * (s.cylinders * 2.0 / s.strokes) / 60.0;
        if (phase_ >= 1.0) {
            phase_ -= std::floor(phase_);
            newCycle(rpm, frac);
        }
    }
    if (noiseOn_) {
        // Slow wander of mixture and timing.
        wander_ += -wander_ * dt / 1.5 + 0.012 * std::sqrt(dt) * clamp(rng_.gauss(), -3.0, 3.0);
    } else {
        wander_ = 0.0;
    }

    // Cold oil raises friction; the choke/primer admits more mixture to compensate in part.
    const double cold = clamp((50.0 - out_.oilT) / 35.0, 0.0, 1.0) * (s.strokes == 4 ? 1.0 : 0.5);
    const double friction = engine_.frictionTorque(rpm) * (1.0 + 0.35 * cold);
    double pi = 0.0;
    double brake = engine_.brakeTorque(rpm, thr_, air, running_ ? sparkFactor(in.ignA, in.ignB) : 0.0,
                                       1.0 + 0.10 * cold * (1.0 - thr_), &pi);
    double combustion = brake + engine_.frictionTorque(rpm);
    combustion *= running_ ? cycleGain_ * (1.0 + wander_) : 0.0;
    double starter = 0.0;
    if (in.starter && !running_) starter = kStarterNm * std::fmax(1.0 - rpm / kStarterFreeRpm, 0.0);
    // Compression makes the engine harder to turn at cranking speed.
    const double compression = (s.strokes == 4 ? 12.0 : 8.0) * (1.0 - smoothstep(600.0, 1200.0, rpm));
    const double resist = friction + (running_ ? 0.0 : compression);

    const double wp = omega_ / g;
    const PropLoads pl = prop_.eval(wp, v, air.rho);
    const double jp = prop_.spec().inertia, je = s.crankInertia;
    const double j = je + jp / (g * g);
    const double drive = combustion + starter - pl.torque / g;
    double next = omega_ + dt * (drive - (omega_ > 0.0 ? resist : 0.0)) / j;
    if (omega_ <= 0.0) next = drive > resist ? dt * (drive - resist) / j : 0.0;  // static friction
    next = std::fmax(next, 0.0);
    const double accelProp = (next - omega_) / (g * dt);
    omega_ = next;
    rpm = omega_ / kRadPerRpm;

    const double wpNew = omega_ / g;
    const PropLoads now = prop_.eval(wpNew, v, air.rho);
    out_.rpm = rpm;
    out_.propRpm = rpm / g;
    out_.thrust = now.thrust;
    out_.propAeroTorque = now.torque;
    // The crank turns against the propeller (single-stage spur reduction).
    out_.propTorque = -s.spin * (now.torque + (jp - g * je) * accelProp);
    out_.angMomX = s.spin * (jp - g * je) * wpNew;
    out_.torque = running_ ? combustion - friction : (omega_ > 0.0 ? -resist : 0.0);
    out_.powerKw = out_.torque * omega_ / 1000.0;
    out_.load = running_ ? clamp(frac, 0.0, 1.0) : 0.0;
    out_.mapInHg = (omega_ > 0.0 ? pi : air.p / 101325.0) * 29.921;
    out_.fuelFlowLph = running_ ? engine_.fuelFlowLph(rpm, pi, air) : 0.0;
    fuel_ = std::fmax(fuel_ - out_.fuelFlowLph * dt / 3600.0, 0.0);
    out_.fuelL = fuel_;
    out_.state = running_ ? EngineState::Running
                          : (in.starter && omega_ > 0.0 ? EngineState::Cranking : EngineState::Off);
}

const PowerOutput& Powerplant::step(double dt, const PowerInput& in, double v, const AirData& air) {
    if (!(dt > 0.0)) return out_;
    v = v > 0.0 ? std::fmin(v, 150.0) : 0.0;
    // Long frames are split so that rotor and governor dynamics stay stable.
    const int n = dt > 1.0 / 180.0 ? static_cast<int>(std::ceil(std::fmin(dt, 0.25) * 240.0)) : 1;
    const double h = std::fmin(dt, 0.25) / n;
    for (int i = 0; i < n; ++i) substep(h, in, v, air);

    const double area = prop_.area();
    const double w2 = v * v + 2.0 * out_.thrust / (std::fmax(air.rho, 0.05) * area);
    out_.slipstreamDv = std::sqrt(std::fmax(w2, 0.0)) - v;
    thermal(dt, v, air, running_, out_.fuelFlowLph);

    const EngineSpec& s = engine_.spec();
    const double rpm = out_.rpm;
    out_.firingHz = rpm * (s.cylinders * 2.0 / s.strokes) / 60.0;
    out_.bladePassHz = prop_.spec().blades * out_.propRpm / 60.0;
    out_.engineVibHz = rpm / 60.0;
    out_.propVibHz = out_.propRpm / 60.0;
    out_.roughness = running_ ? roughness_ : (rpm > 0.0 ? 0.5 : 0.0);
    // Mount resonance near idle, a bump at take-off power, nearly smooth in between.
    double vib = 0.0;
    if (rpm > 0.0) {
        const double z = (rpm - s.idleRpm) / (0.55 * s.idleRpm);
        const double res = (s.strokes == 2 ? 0.55 : 0.40) * std::exp(-z * z);
        const double takeoff = 0.30 * smoothstep(0.82, 1.0, out_.load) * smoothstep(0.80, 0.90, rpm / s.maxRpm);
        vib = 0.05 + res + takeoff + 0.35 * out_.roughness + (running_ ? 0.0 : 0.25);
        vib *= smoothstep(0.0, 300.0, rpm);
    }
    out_.vibration = clamp(vib, 0.0, 1.0);
    return out_;
}

}  // namespace trike
