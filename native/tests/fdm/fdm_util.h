// Shared helpers for the FDM tests: still-air ISA samples, a simple pilot model (IAS / bank hold) and runners.
#pragma once
#include <cmath>
#include <cstdio>

#include "core/math.h"
#include "sim/env/atmosphere.h"
#include "sim/env/environment.h"
#include "sim/fdm/aircraft.h"
#include "world/terrain.h"

namespace fdmtest {
using namespace trike;

constexpr double kDt = 1.0 / 240.0;
constexpr double kMph = 0.44704;
constexpr double kFpm = kFt / 60.0;

inline EnvSample stillAir(double hMsl) {
    EnvSample e{};
    e.atm = isa(hMsl);
    e.agl = hMsl;
    return e;
}

inline double wingRoll(const Aircraft& a) { return a.state().qWing.toEuler().x; }
inline double wingPitch(const Aircraft& a) { return a.state().qWing.toEuler().y; }

// Bar position (-1..1) that trims the wing at `ias` in 1-g level flight (static: carriage hangs under the hang point).
inline double barForIas(const Aircraft& a, double ias, double hMsl) {
    const AircraftSpec& sp = a.spec();
    const double rho = isa(hMsl).rho, tas = ias * std::sqrt(isa_const::kRho0 / rho);
    const double need = sp.massTotal() * kG0;
    double lo = -4.0 * kDeg, hi = a.wing().alphaStallPos();
    for (int it = 0; it < 40; ++it) {
        const double m = 0.5 * (lo + hi);
        WingOut wo;
        a.wing().eval(Vec3{std::cos(m), 0.0, std::sin(m)} * tas, {}, rho, 1e4, wo);
        const double lift = std::sin(m) * wo.F.x - std::cos(m) * wo.F.z;
        if (lift < need) lo = m; else hi = m;
    }
    const double al = 0.5 * (lo + hi);
    const Vec3 cg = sp.carriage.cg;
    const double pr = std::atan2(-cg.x, cg.z) - al;
    const double bx = (a.barNeutralPitch() - pr) * sp.pilot.barLever;
    return clamp(bx > 0 ? bx / sp.pilot.pitchTravelFwd : bx / sp.pilot.pitchTravelAft, -1.0, 1.0);
}

// Pilot model: IAS hold through bar pitch (trim feed-forward + PI + speed-rate damping, target slewed at 2 mph/s,
// wing pitch attitude kept within +-25 deg), bank hold through bar roll (PD).
struct Pilot {
    double iasTarget{25.0}, bankTarget{0.0};
    double kp{0.04}, ki{0.01}, kd{0.10}, kb{2.0}, kpRate{0.6}, kTheta{3.0}, thetaMax{25.0 * kDeg}, slew{2.0 * 0.44704};
    double integ{0.0}, iasPrev{-1.0}, iasRate{0.0}, cmd{-1.0};
    bool holdIas{true}, holdBank{true};
    void apply(const Aircraft& a, ControlInput& c, double dt) {
        const Telemetry& t = a.telemetry();
        if (holdIas) {
            if (iasPrev < 0) { iasPrev = t.ias; cmd = t.ias; }
            cmd += clamp(iasTarget - cmd, -slew * dt, slew * dt);
            iasRate += ((t.ias - iasPrev) / dt - iasRate) * (dt / 0.5);
            iasPrev = t.ias;
            const double e = t.ias - cmd;
            integ = clamp(integ + e * dt, -60.0, 60.0);
            const double ff = barForIas(a, cmd, -a.state().posNed.z);
            const double th = wingPitch(a);
            const double lim = th > thetaMax ? -(th - thetaMax) : (th < -thetaMax ? -(th + thetaMax) : 0.0);
            c.barPitch = clamp(ff + kp * e + ki * integ + kd * iasRate + kTheta * lim, -1.0, 1.0);
        }
        if (holdBank) {
            const double phi = wingRoll(a);
            const double p = a.state().omegaWing.x;
            c.barRoll = clamp(-kb * (bankTarget - phi) + kpRate * p, -1.0, 1.0);
        }
    }
};

struct Sim {
    Aircraft a;
    FlatTerrain terrain;
    ControlInput c{};
    Pilot pilot;
    bool usePilot{false};
    explicit Sim(double groundH = 0.0, Surface s = Surface::Grass) : terrain(groundH, s) {}
    void step() {
        if (usePilot) pilot.apply(a, c, kDt);
        a.step(kDt, c, stillAir(-a.state().posNed.z));
    }
    void run(double seconds) { for (int k = 0; k < static_cast<int>(seconds / kDt + 0.5); ++k) step(); }
};

}  // namespace fdmtest
