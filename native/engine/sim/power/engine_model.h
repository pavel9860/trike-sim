// Mean-value model of the Rotax 912 UL (flat four, four-stroke) and 582 (inline twin, two-stroke): full-throttle
// torque curve, carburettor throttle, friction, altitude/temperature correction, fuel flow.
#pragma once
#include <array>

namespace trike {

enum class EngineType : int { Rotax912UL, Rotax582 };

// Ambient air at the engine / propeller.
struct AirData {
    double rho{1.225};    // [kg/m^3]
    double T{288.15};     // [K]
    double p{101325.0};   // [Pa]
};
inline constexpr AirData kIsaSeaLevel{101325.0 / (287.05287 * 288.15), 288.15, 101325.0};

constexpr int kTorquePoints = 10;

struct EngineSpec {
    EngineType type{EngineType::Rotax912UL};
    int cylinders{4};
    int strokes{4};
    double displacementM3{1.2112e-3};
    double gearRatio{50.0 / 22.0};
    double spin{-1.0};          // sign of prop rotation about body +x
    double crankInertia{0.075}; // [kg m^2] [low]
    double maxRpm{5800.0};
    double idleRpm{1600.0};     // warm idle-stop setting
    double checkRpm{4000.0};    // ignition check
    double maxDropRpm{300.0};
    double maxDiffRpm{120.0};
    double dropA{0.06}, dropB{0.07};  // indicated-torque loss running on one circuit only [low]
    double fmep0{1.0e5}, fmepSlope{20.0};  // friction mean effective pressure [Pa], [Pa/rpm] [low]
    std::array<double, kTorquePoints> rpm{};
    std::array<double, kTorquePoints> torque{};  // full throttle, ISA sea level [Nm]
    std::array<double, kTorquePoints> fuel{};    // full throttle, ISA sea level [l/h]
};

EngineSpec engineSpec(EngineType t);

class EngineModel {
public:
    void init(EngineType t) { init(engineSpec(t)); }
    void init(const EngineSpec& s) { spec_ = s; }
    const EngineSpec& spec() const { return spec_; }
    // Idle-stop opening of the throttle plate as a fraction of full flow area.
    void setIdleStop(double a) { idleArea_ = a; }
    double idleStop() const { return idleArea_; }

    double fullThrottleTorque(double rpm, const AirData& air) const;
    double frictionTorque(double rpm) const;
    // Fraction of full-throttle indicated torque admitted at this throttle and speed.
    double chargeFraction(double rpm, double throttle) const;
    // Brake torque [Nm] (negative when friction dominates). spark scales combustion (one ignition circuit),
    // charge scales admitted mixture. pi receives the manifold pressure [atm].
    double brakeTorque(double rpm, double throttle, const AirData& air, double spark, double charge,
                       double* pi = nullptr) const;
    double fuelFlowLph(double rpm, double pi, const AirData& air) const;
    double piWotIsa(double rpm) const;
    // Power factor relative to ISA sea level (Gagg-Farrar for pressure, T_std/T for temperature).
    static double powerFactor(const AirData& air);

private:
    EngineSpec spec_{};
    double idleArea_{0.06};
};

}  // namespace trike
