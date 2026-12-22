// Weight-shift trike flight dynamics: wing and carriage as two rigid bodies sharing the hang point, with relative
// pitch and roll. RK4 at the caller's step (240 Hz); no allocation in step(); deterministic.
#pragma once
#include <cstdint>

#include "sim/env/environment.h"
#include "sim/fdm/spec.h"
#include "sim/fdm/wing.h"
#include "sim/power/powerplant.h"
#include "world/terrain.h"

namespace trike {

enum : uint32_t {
    kEvTouchdown = 1u << 0,
    kEvLiftoff = 1u << 1,
    kEvHardLanding = 1u << 2,
    kEvCrash = 1u << 3,
    kEvDitch = 1u << 4,
    kEvVne = 1u << 5,
    kEvOverstress = 1u << 6,
    kEvStall = 1u << 7,
    kEvTumbleRisk = 1u << 8,
    kEvPropStrike = 1u << 9,
    kEvWingStrike = 1u << 10,
};

struct ControlInput {
    double throttle{0.0};  // 0..1
    double barPitch{0.0};  // -1 bar fully in (fast) .. +1 fully forward (slow); 0 = trimmed position
    double barRoll{0.0};   // -1 bar fully left (roll right) .. +1
    double steer{0.0};     // nosewheel, +1 = turn right
    double brake{0.0};     // 0..1
    double trim{0.5};      // bungee: 0 fast .. 1 slow
    bool ignA{true}, ignB{true};
    bool starter{false};
    bool handsOff{false};       // bar released in pitch and roll
    bool handsOffPitch{false};  // bar released in pitch only
};

struct Telemetry {
    double ias{0}, tas{0};   // [m/s]; ias lags like the instrument
    double gs{0};            // true ground speed [m/s]
    double vs{0};            // variometer, up positive, lagged [m/s]
    double altitude{0};      // altimeter (ISA pressure altitude) [m]
    double agl{0};           // lowest wheel above the surface [m]
    double alpha{0}, beta{0};  // wing incidence and sideslip [rad]
    double cl{0};
    double nz{1};            // load factor along the wing normal
    double thrust{0};        // [N]
    double barForcePitch{0}, barForceRoll{0};  // [N], + = pushing forward / right
    double wheelLoad[3]{};   // nose, left, right [N]
    double touchdownSink{0};  // vertical speed of the last touchdown, down positive [m/s]
    double stallFraction{0};
    bool onGround{false}, crashed{false}, stallWarning{false};
    uint32_t events{0};         // raised during the last step
    uint32_t eventsLatched{0};  // accumulated since clearEvents()
    PowerOutput power{};
};

// Kinematic state for rendering and control. posNed / velNed refer to the hang point.
struct AircraftState {
    Vec3 posNed, velNed;
    Quat q_nb;          // carriage attitude
    Vec3 omegaBody;     // carriage rates, carriage frame
    Quat qWing;
    Vec3 omegaWing;     // wing frame
    double wingPitchRel{0};  // carriage pitch relative to the wing [rad]
    double wingRollRel{0};   // carriage roll relative to the wing [rad]
};

class Aircraft {
public:
    // Complete integrator state (all doubles: comparable bytewise).
    struct X {
        Vec3 pH, vH;  // hang point, NED
        Quat qw;      // wing -> NED
        Vec3 ww;      // wing rates, wing frame
        double pr{0}, rr{0}, prd{0}, rrd{0};  // carriage relative to wing: pitch then roll
        double bristle[3][2]{};               // tyre deflection (long, lat) [m]
    };

    // Stands the aircraft on its wheels at (posNed.x, posNed.y), engine stopped. The terrain must outlive it.
    void init(const AircraftSpec& spec, const Vec3& posNed, double heading, const ITerrain& terrain, uint64_t seed);
    // Level flight at the trimmed speed for `trim` with the hang point at posNed; rpm > 0 starts the engine warm.
    void initInFlight(const AircraftSpec& spec, const Vec3& posNed, double heading, double trim, const ITerrain& terrain,
                      uint64_t seed, double rpm = 0.0);

    void step(double dt, const ControlInput& in, const EnvSample& env);
    void step(double dt, const ControlInput& in, Environment& env);

    const AircraftSpec& spec() const { return spec_; }
    const AircraftState& state() const { return state_; }
    const Telemetry& telemetry() const { return tel_; }
    const WingModel& wing() const { return wing_; }
    Powerplant& powerplant() { return power_; }
    const Powerplant& powerplant() const { return power_; }
    // Relative pitch (static geometry, no drag) at which the trimmed wing flies; reference of barPitch = 0.
    double barNeutralPitch() const { return trimLookup(neutral_); }
    void clearEvents() { tel_.eventsLatched = tel_.events = 0; }

    const X& rawState() const { return x_; }
    void setRawState(const X& x);
    void setGravity(double g) { g_ = g; }
    double massTotal() const { return spec_.massTotal(); }
    double totalEnergy() const;       // kinetic + gravitational [J]
    Vec3 linearMomentum() const;      // NED [kg m/s]
    Vec3 angularMomentumCg() const;   // about the combined CG, NED [kg m^2/s]

private:
    struct Ground {  // local tangent plane under one contact point
        Vec3 p0, n;
        double rough{0}, muRoll{0.05}, muGrip{0.6};
        bool water{false};
    };
    // Loads held constant over one step.
    struct Frozen {
        Vec3 wingF, wingM;      // wing frame
        Vec3 bodyF, bodyM;      // carriage frame, force applied at its CG
        Vec3 thrust;            // carriage frame, applied at thrustPoint
        double rotor{0};        // prop + crank angular momentum about carriage x
        double prTarget{0}, rrTarget{0}, bungee{0}, steer{0}, brake{0};
        bool holdPitch{true}, holdRoll{true}, contact{false};
        Ground ground[3];
    };
    struct D { Vec3 aH, wwd; double prdd, rrdd; };  // accelerations

    static constexpr int kTrimPoints = 9;
    void reset(const AircraftSpec& spec, const ITerrain& terrain, uint64_t seed);
    void trimTable();
    double trimAlpha(double trim, double& dragOffset) const;
    double trimLookup(const double (&table)[kTrimPoints]) const;
    double trimDrag() const { return trimLookup(offset_); }  // wing-drag tilt of the hands-off carriage [rad]
    Ground groundAt(double n, double e) const;
    void derivative(const X& x, const Frozen& f, D& d) const;
    void integrate(double dt, const Frozen& f);
    void updateTyres(double dt, const Frozen& f);
    void contacts(double dt, const Frozen& f, const Vec3 preVel[3]);
    void wheelKinematics(const X& x, Vec3 pos[3], Vec3 vel[3]) const;
    void publish();
    void raise(uint32_t ev) { tel_.events |= ev; tel_.eventsLatched |= ev; }
    void crash(uint32_t why) { raise(why | kEvCrash); tel_.crashed = true; }

    AircraftSpec spec_{};
    const ITerrain* terrain_{nullptr};
    WingModel wing_;
    Powerplant power_;
    X x_{};
    AircraftState state_{};
    Telemetry tel_{};
    double neutral_[kTrimPoints]{}, offset_[kTrimPoints]{};
    double trim_{0.5}, g_{kG0};
    double prCmd_{0}, rrCmd_{0};  // slewed pilot targets
    double tasRate_{0};  // airspeed rate felt by the pilot
    double airTime_{1e9}, sinceTouchdown_{1e9};
    bool everGround_{false}, wheelDown_[3]{};
};

}  // namespace trike
