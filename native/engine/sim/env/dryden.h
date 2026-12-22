// Dryden continuous turbulence, MIL-F-8785C: low-altitude model below 1000 ft (wind axes), medium/high model
// above 2000 ft (body axes), blended between. The shaping filters are discretised exactly (state transition and
// noise covariance in closed form), so the statistics do not depend on the time step.
#pragma once
#include "core/math.h"
#include "core/rng.h"

namespace trike {

struct DrydenScales {
    double Lu{0}, Lv{0}, Lw{0};  // scale lengths [m]
    double su{0}, sv{0}, sw{0};  // RMS intensities [m/s]
};

struct GustOutput {
    Vec3 velNed;     // air velocity disturbance [m/s]
    Vec3 ratesBody;  // air-mass angular rates p, q, r [rad/s]
};

class DrydenTurbulence {
public:
    // State of a lateral/vertical channel: second-order Dryden filter plus the span lag used for q or r.
    struct Chan {
        double x1{0}, x2{0}, f{0};
    };

    // hFt = height above ground in feet (floored at 10 ft), w20 = wind speed at 20 ft [m/s].
    static DrydenScales lowAltitude(double hFt, double w20);
    // Medium/high altitude RMS intensity [m/s]; the severity column is chosen by w20 (15/30/45 kt).
    static double highAltitudeSigma(double hFt, double w20);
    // RMS roll rate of the air for vertical intensity sw, scale length L and wingspan b.
    static double sigmaP(double sw, double L, double b);
    // Variance of d/dxi y / (1 + k d/dxi) for the unit-variance lateral Dryden process y.
    static double rateVariance(double k) { return (3.0 + 2.0 * k) / (2.0 * k * sq(1.0 + k)); }

    static void stationaryChan(Chan& c, double k, Rng& rng);
    // Advances by delta = distance / scale length; y has unit variance, r has variance rateVariance(k).
    static void stepChan(Chan& c, double delta, double k, Rng& rng, double& y, double& r);

    void reset(uint64_t seed, double wingspan);
    // airspeed [m/s] (floored at 1 m/s so the field keeps evolving), h = height above ground [m].
    GustOutput step(double airspeed, double h, double w20, double windFromRad, const Quat& qnb, double dt);

private:
    struct Bank {
        double u{0}, p{0};
        Chan v, w;
    };
    // Unit-variance velocity components and unscaled rates of one bank.
    void stepBank(Bank& b, double V, double dt, const DrydenScales& s, Vec3& unit, Vec3& rates);

    Rng rng_{};
    Bank low_{}, high_{};
    double span_{10.0};
    bool primed_{false};
};

}  // namespace trike
