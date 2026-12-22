// Scripted pilot for the host runner and the integration tests: a full circuit (start-up, take-off, climb to 1000 ft,
// 360 deg turn, pattern, landing, stop) or a steady cruise. It flies through ControlInput only, like a player.
#pragma once
#include <cmath>
#include <cstdint>

#include "app/game.h"
#include "sim/env/atmosphere.h"
#include "sim/fdm/aircraft.h"
#include "world/world.h"

namespace trike::host {

class CircuitAutopilot final : public app::IControlSource {
public:
    enum Phase { kStart, kTakeoff, kClimb, kTurn360, kCrosswind, kDownwind, kBase, kFinal, kFlare, kRollout, kStopped, kCruise, kPhaseCount };

    static constexpr double kMph = 0.44704;             // [m/s]
    static constexpr double kPatternH = 1000.0 * kFt;   // above the field [m]

    explicit CircuitAutopilot(Phase first = kStart) : first_(first) { restart(); }

    void restart() {
        const Phase f = first_;
        const double bank = cruiseBank_;
        *this = CircuitAutopilot(f, 0);
        cruiseBank_ = bank;
    }
    void setCruise(double bankRad) { cruiseBank_ = bankRad; }

    static const char* phaseName(int p) {
        static constexpr const char* kNames[kPhaseCount] = {"start", "take-off", "climb", "turn360", "crosswind", "downwind",
                                                            "base", "final", "flare", "rollout", "stopped", "cruise"};
        return p >= 0 && p < kPhaseCount ? kNames[p] : "?";
    }

    int phase() const { return phase_; }
    double heightAboveField() const { return h_; }  // wheels above the field elevation [m]
    double alongRunway() const { return along_; }   // from the runway centre in take-off direction [m]
    double crossRunway() const { return cross_; }   // right of the centreline [m]
    bool touchedDown() const { return touchedDown_; }
    double touchdownAlong() const { return tdAlong_; }
    double touchdownCross() const { return tdCross_; }
    double touchdownSink() const { return tdSink_; }

    void control(const Aircraft& a, const World& w, uint64_t, ControlInput* io) override {
        constexpr double dt = 1.0 / Game::kStepsPerSecond;
        observe(a, w);
        const Telemetry& t = a.telemetry();
        ControlInput c;
        c.trim = 0.5;
        phaseTime_ += dt;
        switch (phase_) {
            case kStart: start(t, c); break;
            case kTakeoff: takeoff(a, c, dt); break;
            case kClimb:
                track(a, c, dt, 0.0, 0.0);
                speed(a, c, dt, 58.0 * kMph);
                c.throttle = 1.0;
                if (h_ > kPatternH + 15.0) next(kTurn360);
                break;
            case kTurn360: {
                turned_ += wrapPi(course_ - lastCourse_);
                bankHold(a, c, -25.0 * kDeg);
                level(a, c, dt, kPatternH + 15.0, 60.0 * kMph);
                if (std::fabs(turned_) > 2.0 * kPi - 25.0 * kDeg) next(kCrosswind);
                break;
            }
            case kCrosswind:  // left-hand pattern
                heading(a, c, -90.0 * kDeg);
                level(a, c, dt, kPatternH, 60.0 * kMph);
                if (cross_ < -kPatternOffset + 120.0) next(kDownwind);
                break;
            case kDownwind:
                track(a, c, dt, kPi, -kPatternOffset);
                level(a, c, dt, kPatternH * 0.55, 60.0 * kMph);
                if (along_ < -kBaseAlong) next(kBase);
                break;
            case kBase:
                heading(a, c, 90.0 * kDeg);
                descend(a, c, dt, 55.0 * kMph);
                if (cross_ > -190.0) next(kFinal);
                break;
            case kFinal:
                track(a, c, dt, 0.0, 0.0);
                descend(a, c, dt, 55.0 * kMph);
                if (t.agl < kFlareAgl) next(kFlare);
                break;
            case kFlare: flare(a, c, dt); break;
            case kRollout:
                steerGround(a, c);
                c.throttle = 0.0;
                c.barPitch = 0.0;
                c.brake = clamp((phaseTime_ - 0.5) / 2.0, 0.0, 0.6);
                if (t.gs < 0.2) next(kStopped);
                break;
            case kStopped: c.brake = 1.0; break;
            case kCruise:
                bankHold(a, c, cruiseBank_);
                if (cruiseH_ < -1e8) cruiseH_ = h_;
                level(a, c, dt, cruiseH_, 60.0 * kMph);
                break;
            default: break;
        }
        lastCourse_ = course_;
        throttle_ += clamp(c.throttle - throttle_, -0.6 * dt, 0.6 * dt);  // a hand moves the lever
        c.throttle = throttle_;
        *io = c;
    }

private:
    static constexpr double kPatternOffset = 620.0;  // downwind leg [m]
    static constexpr double kBaseAlong = 1650.0;      // base turn [m before the runway centre]
    static constexpr double kFlareAgl = 6.0;
    static constexpr double kAim = -200.0;           // aiming point along the runway [m]

    CircuitAutopilot(Phase first, int) : first_(first), phase_(first) {}

    void next(Phase p) {
        phase_ = p;
        phaseTime_ = 0.0;
        turned_ = 0.0;
        integ_ = 0.0;
    }

    void observe(const Aircraft& a, const World& w) {
        const Airfield& af = w.airfield();
        const AircraftState& s = a.state();
        const double cn = std::cos(af.takeoffHeading), ce = std::sin(af.takeoffHeading);
        const double dn = s.posNed.x - af.n, de = s.posNed.y - af.e;
        along_ = dn * cn + de * ce;
        cross_ = -dn * ce + de * cn;
        // Lowest wheel above the ground, referred to the field elevation.
        h_ = a.telemetry().agl + w.terrain().height(s.posNed.x, s.posNed.y) - af.elevation;
        runway_ = af.takeoffHeading;
        const double gs = std::hypot(s.velNed.x, s.velNed.y);
        const double nose = s.q_nb.toEuler().z;
        course_ = gs > 3.0 ? std::atan2(s.velNed.y, s.velNed.x) : nose;
        rel_ = wrapPi(course_ - runway_);
        nose_ = wrapPi(nose - runway_);
        if (first_ == kCruise) return;
        if (phase_ >= kFinal && phase_ != kStopped && !touchedDown_ && a.telemetry().onGround) {
            touchedDown_ = true;
            tdAlong_ = along_;
            tdCross_ = cross_;
            tdSink_ = a.telemetry().touchdownSink;
        }
    }

    // ---- control laws ----
    static void bankHold(const Aircraft& a, ControlInput& c, double bank) {
        const double phi = a.state().qWing.toEuler().x;
        c.barRoll = clamp(-2.0 * (bank - phi) + 0.6 * a.state().omegaWing.x, -1.0, 1.0);
    }
    // Course relative to the runway direction.
    void heading(const Aircraft& a, ControlInput& c, double rel) const {
        bankHold(a, c, clamp(1.1 * wrapPi(rel - rel_), -25.0 * kDeg, 25.0 * kDeg));
    }
    // Line parallel to the runway at lateral offset `cross`, flown in direction 0 or pi; the course absorbs the drift.
    void track(const Aircraft& a, ControlInput& c, double, double rel, double cross) const {
        const double err = (cross - cross_) * (std::fabs(rel) < 1.0 ? 1.0 : -1.0);  // to the right of the course
        const double want = clamp(0.008 * err, -35.0 * kDeg, 35.0 * kDeg);
        bankHold(a, c, clamp(1.4 * wrapPi(rel + want - rel_), -25.0 * kDeg, 25.0 * kDeg));
    }

    // Bar position that trims the wing at this airspeed (static 1-g balance), refreshed a few times per second.
    double trimBar(const Aircraft& a, double ias) {
        if (std::fabs(ias - ffIas_) < 0.05) return ff_;
        ffIas_ = ias;
        const AircraftSpec& sp = a.spec();
        const double rho = isa(-a.state().posNed.z).rho, tas = ias * std::sqrt(isa_const::kRho0 / rho);
        const double need = sp.massTotal() * kG0;
        double lo = -4.0 * kDeg, hi = a.wing().alphaStallPos();
        for (int i = 0; i < 24; ++i) {
            const double m = 0.5 * (lo + hi);
            WingOut wo;
            a.wing().eval(Vec3{std::cos(m), 0.0, std::sin(m)} * tas, {}, rho, 1e4, wo);
            (std::sin(m) * wo.F.x - std::cos(m) * wo.F.z < need ? lo : hi) = m;
        }
        const Vec3 cg = sp.carriage.cg;
        const double bar = (a.barNeutralPitch() - (std::atan2(-cg.x, cg.z) - 0.5 * (lo + hi))) * sp.pilot.barLever;
        ff_ = clamp(bar > 0.0 ? bar / sp.pilot.pitchTravelFwd : bar / sp.pilot.pitchTravelAft, -1.0, 1.0);
        return ff_;
    }

    void speed(const Aircraft& a, ControlInput& c, double dt, double ias) {
        const double v = a.telemetry().ias;
        if (cmd_ < 0.0) cmd_ = iasPrev_ = v;
        cmd_ += clamp(ias - cmd_, -0.9 * dt, 0.9 * dt);
        iasRate_ += ((v - iasPrev_) / dt - iasRate_) * (dt / 0.5);
        iasPrev_ = v;
        const double e = v - cmd_;
        integ_ = clamp(integ_ + e * dt, -60.0, 60.0);
        const double th = a.state().qWing.toEuler().y, lim = th > 25.0 * kDeg ? 25.0 * kDeg - th : (th < -25.0 * kDeg ? -25.0 * kDeg - th : 0.0);
        c.barPitch = clamp(trimBar(a, cmd_) + 0.04 * e + 0.01 * integ_ + 0.10 * iasRate_ + 3.0 * lim, -1.0, 1.0);
    }

    // Speed with the bar, height with power.
    void level(const Aircraft& a, ControlInput& c, double dt, double h, double ias) {
        speed(a, c, dt, ias);
        climbRate(a, c, dt, clamp(0.15 * (h - h_), -2.5, 2.5));
    }
    void climbRate(const Aircraft& a, ControlInput& c, double dt, double vs) {
        const double e = vs + a.state().velNed.z;
        power_ = clamp(power_ + 0.06 * e * dt, 0.0, 1.0);
        c.throttle = clamp(power_ + 0.10 * e, 0.0, 1.0);
    }
    // Shallow powered approach, 1:14, along the remaining pattern to the aiming point.
    void descend(const Aircraft& a, ControlInput& c, double dt, double ias) {
        speed(a, c, dt, ias);
        const double toGo = std::fmax(0.0, kAim - along_) + (phase_ == kBase ? std::fabs(cross_) : 0.0);
        const double gs = std::fmax(8.0, a.telemetry().gs), slope = 1.0 / 14.0;
        climbRate(a, c, dt, clamp(-gs * slope + 0.25 * (toGo * slope - h_), -4.5, 1.0));
    }

    void start(const Telemetry& t, ControlInput& c) {
        c.brake = 1.0;
        c.starter = t.power.rpm < 1000.0;  // released once the engine pulls by itself
        c.throttle = 0.12;
        if (t.power.rpm > 1200.0 && phaseTime_ > 6.0) next(kTakeoff);
    }

    void takeoff(const Aircraft& a, ControlInput& c, double dt) {
        const Telemetry& t = a.telemetry();
        c.throttle = 1.0;
        if (t.onGround) {
            steerGround(a, c);
            c.barPitch = t.ias < 14.0 ? 0.0 : clamp((t.ias - 14.0) / 6.0, 0.0, 1.0) * 0.55;
        } else {
            track(a, c, dt, 0.0, 0.0);
            speed(a, c, dt, 55.0 * kMph);
            if (h_ > 20.0) next(kClimb);
        }
    }

    void steerGround(const Aircraft& a, ControlInput& c) const {
        const double want = clamp(-0.03 * cross_, -12.0 * kDeg, 12.0 * kDeg);
        const double rate = a.state().omegaBody.z, v = std::fmax(3.0, a.telemetry().gs);
        c.steer = clamp((1.8 * wrapPi(want - nose_) - 0.5 * rate) * 8.0 / v, -1.0, 1.0);
        bankHold(a, c, 0.0);
    }

    // Sink rate proportional to height, power off, wings level.
    void flare(const Aircraft& a, ControlInput& c, double dt) {
        const Telemetry& t = a.telemetry();
        if (t.onGround) {
            next(kRollout);
            return;
        }
        track(a, c, dt, 0.0, 0.0);
        const double sink = a.state().velNed.z, want = 0.35 + 0.42 * std::fmax(0.0, t.agl);
        const double e = sink - want;
        integ_ = clamp(integ_ + e * dt, -1.0, 3.0);
        if (phaseTime_ <= dt * 1.5) flareBar_ = trimBar(a, std::fmax(t.ias, 18.0));
        flareBar_ = trimBar(a, clamp(t.ias, 17.0, 30.0));
        c.barPitch = clamp(flareBar_ + 0.18 * e + 0.12 * integ_, -0.6, 1.0);
        c.throttle = 0.0;
    }

    Phase first_{kStart};
    Phase phase_{kStart};
    double phaseTime_{0}, h_{0}, along_{0}, cross_{0}, runway_{0}, course_{0}, lastCourse_{0}, rel_{0}, nose_{0}, turned_{0};
    double cmd_{-1}, iasPrev_{0}, iasRate_{0}, integ_{0}, power_{0.6}, throttle_{0}, ff_{0}, ffIas_{-1}, flareBar_{0};
    double cruiseBank_{0}, cruiseH_{-1e9};
    bool touchedDown_{false};
    double tdAlong_{0}, tdCross_{0}, tdSink_{0};
};

}  // namespace trike::host
