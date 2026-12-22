// Every physical parameter of the aircraft in one place. SI units; positions are metres from the hang point in the
// frame of the body that carries them (x forward, y right, z down). Values marked [low] are engineering estimates
// tuned so that the model reproduces the P&M Quik GT450 operator's figures quoted in tests/fdm.
#pragma once
#include "core/math.h"
#include "sim/power/engine_model.h"

namespace trike {

struct WingSpec {
    double area{13.0};              // [m^2] [low]
    double span{9.3};               // [m] [low]
    double sweep{28.0 * kDeg};      // mid-chord sweep [low]
    double kappa{1.0};              // section lift-slope efficiency in the DATCOM formula
    double alpha0{-2.0 * kDeg};     // section zero-lift angle [low]
    double washout{8.0 * kDeg};     // geometric twist at the tip (nose down) [low]
    double washoutExp{1.5};         // twist distribution |eta|^exp [low]
    double alphaStall{30.0 * kDeg}; // section stall, local incidence [low]
    double alphaStallNeg{-13.0 * kDeg};
    double stallWidth{9.0 * kDeg};  // half width of the attached / separated blend [low]
    double tipStallDelay{10.0 * kDeg};  // extra stall incidence at the tip over the root (spanwise washout flow) [low]
    double clSeparated{1.4};        // lift scale of the separated sail, cl = clSeparated * sin 2a [low]
    double cdHighAlpha{2.0};        // extra drag per rad^2 above 21 deg (sail flutter, partial separation) [low]
    double cd0{0.0125};              // wing profile + rigging drag [low]
    double oswald{0.95};            // span efficiency [low]
    double staticMargin{0.095};     // (x_hang - x_ac) / mean chord [low]
    double cm0{0.0348};             // whole-wing zero-lift pitching moment (reflex + washout) [low]
    double clBeta{-0.06};           // dihedral effect of sweep net of anhedral [1/rad] [low]
    double cnBeta{0.090};           // weathercock [1/rad] [low]
    double cyBeta{-0.12};           // sail side force [1/rad] [low]
    double billow{0.095};           // roll moment coefficient per radian of carriage roll (sail shift) [low]
    double rollRelief{0.60};        // fraction of rigid-wing roll damping left after the sail twists [low]
    double yawRelief{-0.11};         // yaw-rate roll moment kept; slightly negative: the faster tip washes out more [low]
    double cmq{-2.0};               // chordwise pitch damping the strips cannot resolve [low]
};

struct BodySpec {
    double mass{0.0};  // [kg]
    Vec3 cg;           // [m]
    Vec3 inertia;      // principal moments about the CG [kg m^2]
};

// The pilot's arms: a position servo between wing and carriage with limited force (weight shift: internal only).
struct PilotSpec {
    double barLever{1.2};          // bar displacement per radian of relative pitch / roll [m] [low]
    double pitchTravelFwd{0.53};   // bar travel forward of neutral [m] [low]
    double pitchTravelAft{0.14};   // bar travel aft of neutral [m] [low]
    double noseHighReflex{1.5};    // pilot model: reflex gain and limit once the nose is high (the wing going
    double noseHighReflexMax{0.3}; // light in a climb, the pilot actively eases the bar as speed bleeds) [low]
    double noseHighFrom{25.0 * kDeg}, noseHighFull{35.0 * kDeg};  // wing pitch over which that blends in
    double reachFwd{-0.43};        // arms fully extended: smallest relative pitch the pilot can push to, at any
                                   // trim setting [rad] (the frame and the arms fix it, not the trim) [low]
    double rollTravel{0.33};       // [m] [low]
    double maxForce{450.0};        // pitch push / pull [N] [low]
    double maxRollForce{550.0};    // two arms sideways [N] [low]
    double stiffPitch{20000.0}, dampPitch{1800.0};  // [Nm/rad], [Nm s/rad]
    double stiffRoll{6000.0}, dampRoll{1000.0};
    double barRate{0.9};           // fastest commanded joint rate [rad/s]
    double speedReflex{0.0};       // normal flight: off (with 0.22 it pumped the bar-held phugoid, zeta 0.02) [rad per rad]
    double speedReflexMax{0.0};    // and its limit [rad]
    double trimArm{0.072};         // fully wound trim: nose-up moment on the wing per newton of all-up weight [m] [low]
    double jointDamping{250.0};     // hang-bracket friction, viscous [Nm s/rad] [low]
    double stopK{20000.0}, stopC{900.0};  // mechanical stops
    double pitchStopLo{-0.75}, pitchStopHi{0.35};  // relative pitch [rad]
    double rollStop{0.60};                         // relative roll [rad]

    // Arm moments on the carriage for a joint coordinate q with rate qd, limited by the pilot's strength [Nm].
    double servoPitch(double q, double qd, double target) const {
        const double m = maxForce * barLever;
        return clamp(-stiffPitch * (q - target) - dampPitch * qd, -m, m);
    }
    double servoRoll(double q, double qd, double target) const {
        const double m = maxRollForce * barLever;
        return clamp(-stiffRoll * (q - target) - dampRoll * qd, -m, m);
    }
};

struct Leg {
    Vec3 r;            // bottom of the tyre, carriage frame [m]
    double k{30000.0}; // suspension + tyre [N/m]
    double c{2500.0};  // [N s/m]
    bool braked{false};
    double corner{10.0};  // cornering force per unit load and slip angle [1/rad] [low]
};

struct GearSpec {
    Leg leg[3]{{{1.30, 0.0, 2.35}, 20000.0, 1700.0, false, 5.0},  // nose: small tyre, compliant fork
               {{-0.40, -0.85, 2.35}, 32000.0, 2700.0, true, 10.0},  // left main
               {{-0.40, 0.85, 2.35}, 32000.0, 2700.0, true, 10.0}};  // right main
    double travel{0.34};            // compression at which the structure fails [m] [low]
    double tyreC{3000.0};           // bristle damping at rest [N s/m]
    double relaxation{0.25};        // tyre relaxation length [m] [low]; bristle stiffness = corner * load / this
    double maxSteer{28.0 * kDeg};   // nosewheel at walking pace
    double steerAccel{3.0};         // lateral acceleration of full steering at speed (rollover margin) [m/s^2] [low]
    double brakeMu{0.55};           // full-brake tyre force / load on dry grass is capped by the surface grip
};

struct AircraftSpec {
    EngineType engine{EngineType::Rotax912UL};
    WingSpec wing{};
    BodySpec wingBody{55.0, {-0.05, 0.0, -0.10}, {330.0, 50.0, 370.0}};  // [low]
    BodySpec carriage{};
    PilotSpec pilot{};
    GearSpec gear{};
    Vec3 cdA{0.54, 1.0, 1.2};          // carriage + occupants drag area per body axis [m^2] [low]
    double thrustDeduction{0.13};      // pusher behind the pod: installation loss on the free-prop thrust [low]
    double torqueTrim{0.95};        // share of the engine torque reaction taken out by the rigged engine / pod offset [low]
    Vec3 thrustPoint{-0.80, 0.0, 1.25};  // pusher hub [m]; line close to the combined CG [low]
    double vne{110.0 * 0.44704};       // [m/s IAS] (GT450 OM 4.1)
    double nzLimitPos{4.0}, nzLimitNeg{-1.5}, nzUltimate{6.0};

    double massTotal() const { return wingBody.mass + carriage.mass; }
};

// Quik GT450-class machine at the given all-up mass [kg].
AircraftSpec quikGT450Loaded(EngineType engine, double totalMass);

}  // namespace trike
