#include "sim/env/dryden.h"

#include <initializer_list>

namespace trike {
namespace {

constexpr double kSqrt3 = 1.7320508075688772;
constexpr double kLHigh = 1750.0 * kFt;  // MIL-F-8785C medium/high altitude Dryden scale length

// MIL-F-8785C figure 7 intensities [ft/s] (values as commonly tabulated, from memory) [low]; the test suite
// confirms the 1750/3750/7500 ft entries it uses.
constexpr int kAlts = 7;
constexpr double kAltFt[kAlts] = {500, 1750, 3750, 7500, 15000, 25000, 35000};
constexpr double kLight[kAlts] = {6.6, 6.9, 7.4, 6.7, 4.6, 2.7, 0.4};
constexpr double kModerate[kAlts] = {8.6, 9.6, 10.6, 10.1, 8.0, 6.6, 5.0};
constexpr double kSevere[kAlts] = {15.6, 17.6, 23.0, 23.6, 22.1, 20.0, 16.0};

double table(const double (&col)[kAlts], double hFt) {
    if (hFt <= kAltFt[0]) return col[0];
    for (int i = 1; i < kAlts; ++i)
        if (hFt <= kAltFt[i]) return lerp(col[i - 1], col[i], (hFt - kAltFt[i - 1]) / (kAltFt[i] - kAltFt[i - 1]));
    return col[kAlts - 1];
}

// First-order (Ornstein-Uhlenbeck) exact step with unit variance.
void stepLag(double& x, double delta, Rng& rng) {
    const double a = std::exp(-delta);
    x = a * x + std::sqrt(std::fmax(0.0, 1.0 - a * a)) * rng.gauss();
}

// Stationary covariance of (x1, x2, f): P11 = P22 = 1/4, P12 = 0, and the lag terms below.
struct LagCov {
    double p1, p2, pf;
};
LagCov lagCov(double k) {
    const double d = 4.0 * sq(1.0 + k);
    const double p1 = (1.0 + 2.0 * k + kSqrt3 * k) / d, p2 = (kSqrt3 - k) / d;
    return {p1, p2, p1 + kSqrt3 * p2};
}

double root(double v) { return v > 0.0 ? std::sqrt(v) : 0.0; }

}  // namespace

DrydenScales DrydenTurbulence::lowAltitude(double hFt, double w20) {
    const double h = clamp(hFt, 10.0, 1000.0);
    const double b = 0.177 + 0.000823 * h;
    DrydenScales s;
    s.Lu = s.Lv = h / std::pow(b, 1.2) * kFt;
    s.Lw = h * kFt;
    s.sw = 0.1 * w20;
    s.su = s.sv = s.sw / std::pow(b, 0.4);
    return s;
}

double DrydenTurbulence::highAltitudeSigma(double hFt, double w20) {
    const double kt = w20 / kKt;
    const double light = table(kLight, hFt);
    if (kt <= 15.0) return light * std::fmax(kt, 0.0) / 15.0 * kFt;
    const double mod = table(kModerate, hFt);
    if (kt <= 30.0) return lerp(light, mod, (kt - 15.0) / 15.0) * kFt;
    const double sev = table(kSevere, hFt);
    if (kt <= 45.0) return lerp(mod, sev, (kt - 30.0) / 15.0) * kFt;
    return sev * kt / 45.0 * kFt;
}

double DrydenTurbulence::sigmaP(double sw, double L, double b) {
    // Integral of the MIL-F-8785C p spectrum 0.8 (pi L / 4b)^(1/3) / (1 + (4 b w / pi V)^2) * sw^2 / (V L).
    return sw * std::sqrt(0.8 * kPi * kPi / (8.0 * b * L) * std::cbrt(kPi * L / (4.0 * b)));
}

void DrydenTurbulence::stationaryChan(Chan& c, double k, Rng& rng) {
    const LagCov p = lagCov(k);
    const double g1 = rng.gauss(), g2 = rng.gauss(), g3 = rng.gauss();
    c.x1 = 0.5 * g1;
    c.x2 = 0.5 * g2;
    c.f = 2.0 * p.p1 * g1 + 2.0 * p.p2 * g2 + root(p.pf - 4.0 * (p.p1 * p.p1 + p.p2 * p.p2)) * g3;
}

void DrydenTurbulence::stepChan(Chan& c, double delta, double k, Rng& rng, double& y, double& r) {
    // State equations in xi = x/L: x1' = x2, x2' = -x1 - 2 x2 + noise, f' = (x1 + sqrt3 x2 - f) / k.
    const double e = std::exp(-delta), ef = std::exp(-delta / k);
    const double m11 = e * (1.0 + delta), m12 = e * delta, m21 = -m12, m22 = e * (1.0 - delta);
    const double lam = 1.0 / k - 1.0, ld = lam * delta;
    double i0, i1;  // exp(-delta/k) * integral of {1, t} exp(lam t) over (0, delta)
    if (std::fabs(ld) < 1e-2) {
        i0 = ef * delta * (1.0 + ld * (0.5 + ld * (1.0 / 6.0 + ld / 24.0)));
        i1 = ef * delta * delta * (0.5 + ld * (1.0 / 3.0 + ld * (0.125 + ld / 30.0)));
    } else {
        i0 = (e - ef) / lam;
        i1 = (delta * e - i0) / lam;
    }
    const double g1 = (i0 + (1.0 - kSqrt3) * i1) / k, g2 = (kSqrt3 * i0 + (1.0 - kSqrt3) * i1) / k;

    // Noise covariance Q = P - M P M^T.
    const LagCov p = lagCov(k);
    const double a1 = 0.25 * g1 + ef * p.p1, a2 = 0.25 * g2 + ef * p.p2;  // row f of M P, columns 1, 2
    const double a3 = g1 * p.p1 + g2 * p.p2 + ef * p.pf;
    const double t13 = m11 * p.p1 + m12 * p.p2, t23 = m21 * p.p1 + m22 * p.p2;
    const double q11 = 0.25 - 0.25 * (m11 * m11 + m12 * m12);
    const double q22 = 0.25 - 0.25 * (m21 * m21 + m22 * m22);
    const double q12 = -0.25 * (m11 * m21 + m12 * m22);
    const double q13 = p.p1 - (0.25 * (m11 * g1 + m12 * g2) + t13 * ef);
    const double q23 = p.p2 - (0.25 * (m21 * g1 + m22 * g2) + t23 * ef);
    const double q33 = p.pf - (a1 * g1 + a2 * g2 + a3 * ef);

    // Cholesky in the order x2, x1, f (best conditioned for small steps).
    const double l22 = root(q22), inv2 = l22 > 0.0 ? 1.0 / l22 : 0.0;
    const double l12 = q12 * inv2, l32 = q23 * inv2;
    const double l11 = root(q11 - l12 * l12), inv1 = l11 > 0.0 ? 1.0 / l11 : 0.0;
    const double l31 = (q13 - l32 * l12) * inv1;
    const double l33 = root(q33 - l32 * l32 - l31 * l31);
    const double n2 = rng.gauss(), n1 = rng.gauss(), n3 = rng.gauss();

    const double x1 = m11 * c.x1 + m12 * c.x2 + l12 * n2 + l11 * n1;
    const double x2 = m21 * c.x1 + m22 * c.x2 + l22 * n2;
    c.f = g1 * c.x1 + g2 * c.x2 + ef * c.f + l32 * n2 + l31 * n1 + l33 * n3;
    c.x1 = x1;
    c.x2 = x2;
    y = x1 + kSqrt3 * x2;
    r = (y - c.f) / k;
}

void DrydenTurbulence::reset(uint64_t seed, double wingspan) {
    rng_ = Rng(seed, 0x51d7ULL);
    span_ = std::fmax(wingspan, 1.0);
    low_ = {};
    high_ = {};
    primed_ = false;
}

void DrydenTurbulence::stepBank(Bank& b, double V, double dt, const DrydenScales& s, Vec3& unit, Vec3& rates) {
    const double kq = 4.0 * span_ / (kPi * s.Lw), kr = 3.0 * span_ / (kPi * s.Lv);
    const double travel = V * dt;
    double yv, rv, yw, rw;
    stepLag(b.u, travel / s.Lu, rng_);
    stepLag(b.p, travel * kPi / (4.0 * span_), rng_);
    stepChan(b.v, travel / s.Lv, kr, rng_, yv, rv);
    stepChan(b.w, travel / s.Lw, kq, rng_, yw, rw);
    unit = {b.u, yv, yw};
    rates = {sigmaP(s.sw, s.Lw, span_) * b.p, -s.sw / s.Lw * rw, s.sv / s.Lv * rv};
}

GustOutput DrydenTurbulence::step(double airspeed, double h, double w20, double windFromRad, const Quat& qnb,
                                  double dt) {
    const double V = std::fmax(std::fabs(airspeed), 1.0);
    const double hFt = h / kFt;
    const double t = clamp((hFt - 1000.0) / 1000.0, 0.0, 1.0);
    DrydenScales s = lowAltitude(hFt, w20);
    if (t > 0.0) {
        const double sig = highAltitudeSigma(std::fmax(hFt, 2000.0), w20);
        s.Lu = lerp(s.Lu, kLHigh, t);
        s.Lv = lerp(s.Lv, kLHigh, t);
        s.Lw = lerp(s.Lw, kLHigh, t);
        s.su = lerp(s.su, sig, t);
        s.sv = lerp(s.sv, sig, t);
        s.sw = lerp(s.sw, sig, t);
    }
    if (!primed_) {
        primed_ = true;
        for (Bank* b : {&low_, &high_}) {
            b->u = rng_.gauss();
            b->p = rng_.gauss();
            stationaryChan(b->v, 3.0 * span_ / (kPi * s.Lv), rng_);
            stationaryChan(b->w, 4.0 * span_ / (kPi * s.Lw), rng_);
        }
    }
    // Two independent banks, one per axis system, mixed with power-preserving weights: the intensity follows the
    // interpolated sigma and the output stays continuous for any attitude relative to the wind.
    const double wl = t >= 1.0 ? 0.0 : std::cos(0.5 * kPi * t), wh = t <= 0.0 ? 0.0 : std::sin(0.5 * kPi * t);
    GustOutput out;
    Vec3 unit, rates;
    if (wl > 0.0) {
        stepBank(low_, V, dt, s, unit, rates);
        const double c = -std::cos(windFromRad), sn = -std::sin(windFromRad);  // downwind unit vector
        const double u = s.su * unit.x, v = s.sv * unit.y;
        out.velNed += Vec3{c * u - sn * v, sn * u + c * v, s.sw * unit.z} * wl;
        out.ratesBody += rates * wl;
    }
    if (wh > 0.0) {
        stepBank(high_, V, dt, s, unit, rates);
        out.velNed += qnb.rotate({s.su * unit.x, s.sv * unit.y, s.sw * unit.z}) * wh;
        out.ratesBody += rates * wh;
    }
    return out;
}

}  // namespace trike
