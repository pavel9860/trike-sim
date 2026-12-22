// Powerplant: Rotax engine, reduction gearbox, three-blade propeller, electric starter, ignition, fuel and thermal
// state. Deterministic (seeded PCG32), no allocation after construction, one step costs well under 1 us.
#pragma once
#include <cstdint>

#include "core/rng.h"
#include "sim/power/engine_model.h"
#include "sim/power/propeller.h"

namespace trike {

enum class EngineState : uint32_t { Off, Cranking, Running };

struct PowerInput {
    double throttle{0.0};  // 0 idle stop .. 1 full
    bool ignA{false};
    bool ignB{false};
    bool starter{false};
};

struct PowerOutput {
    double rpm{0};             // crankshaft
    double propRpm{0};
    double thrust{0};          // [N] along body +x, negative = drag
    double torque{0};          // engine brake torque at the crank [Nm]
    double propTorque{0};      // reaction on the airframe about body +x [Nm] (aerodynamic + rotor acceleration)
    double propAeroTorque{0};  // aerodynamic torque at the prop shaft [Nm], negative = windmilling
    double angMomX{0};         // spin angular momentum of prop and crank about body +x [kg m^2/s]
    double slipstreamDv{0};    // far-wake velocity increment behind the disc [m/s]
    double powerKw{0};         // brake power
    double load{0};            // 0..1 admitted charge while firing (sound)
    double roughness{0};       // 0..1 irregular combustion (sound, haptics)
    double vibration{0};       // 0..1 overall airframe vibration amplitude (haptics)
    double engineVibHz{0};     // once per crank revolution
    double propVibHz{0};       // once per prop revolution
    double firingHz{0};
    double bladePassHz{0};
    double cht{15}, egt{15}, oilT{15}, coolantT{15};  // [deg C]
    double oilP{0};            // [bar], 0 for the 582 (no pressure oil system)
    double mapInHg{0};
    double fuelFlowLph{0};
    double fuelL{0};
    EngineState state{EngineState::Off};
    uint32_t cycles{0};        // firing events so far (wraps)
};

struct PowerplantConfig {
    EngineSpec engine{};
    PropSpec prop{};
    double documentedTipPitchDeg{11.0};
    double staticRpmTarget{0.0};  // > 0: solve the ground-adjustable pitch for this full-throttle static rpm
    double tankL{65.0};           // [low]
};

PowerplantConfig defaultConfig(EngineType t);

class Powerplant {
public:
    // Call init() before use (it builds the propeller table, tens of milliseconds).
    void init(EngineType t, uint64_t seed);  // default configuration; its tables are built once per process
    void init(const PowerplantConfig& c, uint64_t seed);

    // Advance by dt [s] at axial airspeed v [m/s].
    const PowerOutput& step(double dt, const PowerInput& in, double v, const AirData& air);
    const PowerOutput& output() const { return out_; }

    void startRunningWarm(double rpm, const AirData& air);
    void setFuel(double litres) { fuel_ = litres < 0.0 ? 0.0 : (litres > tankL_ ? tankL_ : litres); out_.fuelL = fuel_; }
    double tankL() const { return tankL_; }
    void setCosmeticNoise(bool on) { noiseOn_ = on; }

    // Noise-free warm equilibrium. ign: bit 0 = circuit A, bit 1 = circuit B.
    double steadyRpm(double throttle, int ign, double v, const AirData& air) const;
    double throttleForRpm(double rpm, int ign, double v, const AirData& air) const;

    const EngineModel& engine() const { return engine_; }
    const Propeller& prop() const { return prop_; }
    double documentedTipPitchDeg() const { return documentedPitch_; }

private:
    double sparkFactor(bool a, bool b) const;
    double netTorque(double rpm, double throttle, double spark, double v, const AirData& air) const;
    void substep(double dt, const PowerInput& in, double v, const AirData& air);
    void newCycle(double rpm, double frac);
    void thermal(double dt, double v, const AirData& air, bool firing, double fuelLph);

    EngineModel engine_;
    Propeller prop_;
    Rng rng_{1};
    PowerOutput out_{};
    double documentedPitch_{11.0};
    double tankL_{65.0}, fuel_{65.0};
    double omega_{0};          // crank [rad/s]
    double thr_{-1};           // carburettor lag state, < 0 = take the next input
    double cycleGain_{1.0}, wander_{0.0}, roughness_{0.0};
    double phase_{0};          // fraction of the current firing interval
    double catchTime_{-1};     // countdown until the cranking engine fires
    bool running_{false};
    bool noiseOn_{true};
};

}  // namespace trike
