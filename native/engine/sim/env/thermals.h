// Convective thermals after Allen (2006), "Updraft Model for Development of Autonomous Soaring Uninhabited Air
// Vehicles" (mean updraft eq. 11, outer radius eq. 12, r1/r2 and peak eq. 13, environment sink), with a life
// cycle, drift with the wind and a periodic square area. Constants are from memory [low]; the worked example in
// the test suite confirms eqs. 11-13.
#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>

#include "core/math.h"
#include "world/terrain.h"

namespace trike {

namespace allen {
double meanUpdraft(double z, double zi, double wStar);  // [m/s], zero above zi/1.1
double radius2(double z, double zi);                    // outer radius [m], >= 10
double r1OverR2(double r2);
double peakFactor(double r1, double r2);                // peak / mean updraft of the revolved trapezoid
// Vertical velocity (up positive) at distance r from one thermal. rGain and wGain scale radius and strength,
// wEnv is the (negative) environment velocity the profile merges into.
double updraft(double r, double z, double zi, double wStar, double rGain, double wGain, double wEnv);
}  // namespace allen

struct Thermal {
    double n{0}, e{0};  // position in the frame drifting with the wind; world = (n, e) + drift * t (periodic)
    double tBirth{0}, lifetime{1};
    double rGain{1}, wGain{1};
    uint32_t generation{0};
    bool active{false};
    double envelope(double t) const;  // strength 0..1 over the life cycle
};

struct CumulusCloud {
    Vec3 posNed;  // centre of the cloud base
    double baseMsl{0}, topMsl{0}, radius{0};
    double age{0}, lifetime{1};  // [s]
    double strength{1};          // 0..1 life-cycle envelope
};

class ThermalField {
public:
    static constexpr double kLifeMin = 600.0;   // [s] [low]
    static constexpr double kLifeMax = 1800.0;  // [s] [low]
    static constexpr double kTick = 10.0;       // life-cycle update interval [s]

    struct Config {
        uint64_t seed{1};
        double zi{1401.0}, wStar{2.0};
        double halfSize{10000.0};         // the field repeats with period 2 * halfSize
        double driftN{0.0}, driftE{0.0};  // [m/s]
    };

    void init(const Config& c, const ITerrain& terrain);
    // Moves the life cycle to absolute time t (rounded down to kTick). Cheap when the tick has not changed.
    void advance(double t, const ITerrain& terrain);
    double time() const { return time_; }

    // Vertical velocity (up positive) at height z above ground, at time(), or at t in [time(), time() + kTick].
    double updraft(double n, double e, double z) const { return updraftAt(n, e, z, time_); }
    double updraftAt(double n, double e, double z, double t) const;
    double environmentSink(double z) const { return sinkAt(z, time_); }

    const std::vector<Thermal>& thermals() const { return th_; }
    size_t activeCount() const;

    // Rebuilds the cloud list: one per live thermal when cumulus forms at lclAgl above groundMsl.
    void updateLists(double lclAgl, bool cumulus, double groundMsl) { updateLists(lclAgl, cumulus, groundMsl, time_); }
    void updateLists(double lclAgl, bool cumulus, double groundMsl, double t);
    const std::vector<CumulusCloud>& clouds() const { return clouds_; }

private:
    struct Sums {
        double flux{0}, area{0};  // sum of envelope * rGain^2 (times wGain for flux)
    };
    void spawn(int i, double tBirth, bool first, const ITerrain& terrain);
    Sums sums(double t) const;
    double sinkAt(double z, double t) const;
    double wrap(double x) const;
    int cellOf(double n, double e) const;
    void link(int i);
    void unlink(int i);

    Config c_{};
    double time_{0.0};
    Sums now_{}, next_{};
    std::vector<Thermal> th_;
    std::vector<CumulusCloud> clouds_;
    std::vector<int> head_, nextIn_, cell_;  // periodic spatial hash in the drifting frame
    int gridN_{1};
};

}  // namespace trike
