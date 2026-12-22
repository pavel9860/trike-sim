// The atmosphere as the aircraft meets it: ISA column anchored at the home field, mean wind (with obstacle wakes),
// thermals and ridge lift, Dryden turbulence. sample() is allocation free; one instance per thread.
#pragma once
#include <cstdint>
#include <vector>

#include "core/math.h"
#include "sim/env/atmosphere.h"
#include "sim/env/dryden.h"
#include "sim/env/flow.h"
#include "sim/env/thermals.h"
#include "sim/env/wind.h"
#include "world/terrain.h"

namespace trike {

struct EnvConfig {
    uint64_t seed{1};
    double windSpeed10m{4.0};               // [m/s]
    double windFromRad{270.0 * kDeg};
    double veerRad{0.0};
    double freeWindSpeed{-1.0};             // above the boundary layer; negative = none
    double freeWindFromRad{0.0};
    double turbulenceScale{1.0};            // 0 = smooth air
    double wingspan{9.3};                   // [m], for gust rotation rates
    double zi{1401.0};                      // convective boundary-layer depth [m]
    double wStar{2.0};                      // convective velocity scale [m/s]; 0 = no thermals
    double thermalAreaHalfSize{10000.0};    // [m]
    double surfaceTempK{293.15};            // at field elevation
    double dewPointK{283.15};
    double qnhPa{101325.0};
};

struct EnvSample {
    AtmosphereState atm;
    double agl{0.0};        // height above ground [m]
    Vec3 windNed;           // total air velocity = meanWindNed + turbNed + {0, 0, -updraft}
    Vec3 meanWindNed;
    Vec3 turbNed;
    double updraft{0.0};    // thermals and terrain, up positive [m/s]
    Vec3 gustRatesBody;     // p, q, r of the air [rad/s]
};

class Environment {
public:
    // The terrain must outlive the environment.
    void init(const EnvConfig& cfg, const ITerrain& terrain);
    // Advances turbulence and thermals by dt and returns the air at posNed.
    EnvSample sample(const Vec3& posNed, double airspeed, const Quat& qnb, double dt);
    // Mean wind including obstacle wakes (no turbulence).
    Vec3 meanWind(const Vec3& posNed) const;
    // Optional wake-producing obstacles (allocates; not for use during a step). Survives init().
    void setObstacles(const std::vector<Obstacle>& obstacles) { wakes_.set(obstacles); }

    const EnvConfig& config() const { return cfg_; }
    double fieldElevation() const { return field_; }
    bool hasCumulus() const { return cumulus_; }
    double cloudBase() const { return field_ + lcl_; }  // MSL [m]
    const std::vector<Thermal>& thermals() const { return thermals_.thermals(); }
    const std::vector<CumulusCloud>& clouds() const { return thermals_.clouds(); }
    // Rebuilds clouds() for the current time (call at frame or lower rate).
    void updateRenderLists() { thermals_.updateLists(lcl_, cumulus_, field_, time_); }

private:
    EnvConfig cfg_{};
    const ITerrain* terrain_{nullptr};
    MeanWind wind_;
    TerrainFlow flow_;
    ObstacleWakes wakes_;
    ThermalField thermals_;
    DrydenTurbulence turb_;
    double field_{0}, qfe_{101325.0}, dT_{0}, lcl_{0}, w20_{0}, time_{0};
    bool cumulus_{false};
};

}  // namespace trike
