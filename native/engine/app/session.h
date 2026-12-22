// One flight: world, weather and aircraft advanced in fixed 240 Hz steps. Deterministic for the same configuration
// and control inputs; no GL, no clocks.
#pragma once
#include <string>

#include "app/game.h"
#include "sim/env/environment.h"
#include "sim/fdm/aircraft.h"
#include "world/world.h"

namespace trike::app {

// Control input on the 16-bit grid of the input log, so that a live flight and its replay use the same numbers.
struct PackedInput {
    static constexpr int kAxes = 6;  // throttle, barPitch, barRoll, steer, brake, trim
    int16_t axis[kAxes]{};
    uint8_t flags{0};  // ignA, ignB, starter, handsOff, handsOffPitch
    bool operator==(const PackedInput& o) const;
};
PackedInput pack(const ControlInput& c);
ControlInput unpack(const PackedInput& p);

class Session {
public:
    static constexpr double kDt = 1.0 / Game::kStepsPerSecond;

    // Loads the world from the cache or generates it, then resets the flight.
    bool start(const GameConfig& cfg, std::string* err);
    // Changes engine, weather or time without touching the world, then resets the flight.
    void reconfigure(const GameConfig& cfg);
    void reset();  // start position; the step counter keeps running
    void step(const ControlInput& in);

    bool started() const { return started_; }
    bool worldFromCache() const { return fromCache_; }
    const GameConfig& config() const { return cfg_; }
    const World& world() const { return world_; }
    Environment& env() { return env_; }
    const EnvSample& air() const { return air_; }
    const Aircraft& aircraft() const { return ac_; }
    const AircraftState& previous() const { return prev_; }  // state before the last step
    uint64_t steps() const { return steps_; }
    uint32_t events() const { return events_; }              // all events since the last reset
    double throttleAtStart() const { return throttle0_; }    // flight condition of an air start

private:
    GameConfig cfg_{};
    World world_;
    Environment env_;
    Aircraft ac_;
    AircraftState prev_{};
    EnvSample air_{};
    uint64_t steps_{0};
    uint32_t events_{0};
    double throttle0_{0.0};
    bool started_{false}, fromCache_{false};
};

}  // namespace trike::app
