// Flexible wing as 16 swept, twisted strips with a 360-degree section polar, induced drag with ground effect,
// sideslip derivatives. Forces and moments are about the hang point in the wing frame.
#pragma once
#include "sim/fdm/spec.h"

namespace trike {

struct WingOut {
    Vec3 F;             // [N]
    Vec3 M;             // about the hang point [Nm]
    double stalled{0};  // area fraction of separated strips, 0..1
};

class WingModel {
public:
    static constexpr int kStrips = 16;

    void init(const WingSpec& s);
    // vel = velocity of the hang point relative to the air, omega = wing rates relative to the air (wing frame),
    // h = hang-point height above ground [m].
    void eval(const Vec3& vel, const Vec3& omega, double rho, double h, WingOut& out) const;
    // Section coefficients at incidence a [rad] in (-pi, pi]; phi = induced-drag ground-effect factor.
    // stallDelay raises the positive stall incidence of a strip (washed-out tips keep flying longer).
    void section(double a, double slope, double phi, double& cl, double& cd, double& cm, double stallDelay = 0.0) const;

    double liftSlope3D() const { return slope_; }
    double alphaStallPos() const { return alphaMax_; }  // body incidence of maximum lift [rad]
    double area() const { return spec_.area; }
    double chord() const { return chord_; }
    const WingSpec& spec() const { return spec_; }

    // McCormick's induced-drag factor (16h/b)^2 / (1 + (16h/b)^2).
    static double groundEffectPhi(double hOverB) {
        const double k = sq(16.0 * (hOverB > 0.0 ? hOverB : 0.0));
        return k / (1.0 + k);
    }
    // USAF DATCOM 4.1.3.2 lift-curve slope (subsonic, incompressible).
    static double helmboldSlope(double aspect, double sweepHalf, double kappa) {
        const double t = std::tan(sweepHalf);
        return 2.0 * kPi * aspect / (2.0 + std::sqrt(sq(aspect / kappa) * (1.0 + t * t) + 4.0));
    }

private:
    struct Strip { double x, y, area, chord, cosT, sinT, twist, delay; };
    WingSpec spec_{};
    Strip strip_[kStrips]{};
    double slope_{4.0}, chord_{1.4}, cm0Section_{0.0}, alphaMax_{0.45}, induced_{0.06};
};

}  // namespace trike
