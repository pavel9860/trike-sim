#include "sim/power/propeller.h"

#include "core/math.h"

namespace trike {
namespace {

struct Coef { double cl, cd; };

Coef section(const PropSpec& s, double alpha, double tc, double cOverR) {
    const SectionPolar& p = s.polar;
    alpha = wrapPi(alpha);
    if (s.legacy) {
        // 2 pi lift slope hard-clipped, parabolic drag: no post-stall drag, no stall delay.
        const double cl = clamp(2.0 * kPi * (alpha + 2.0 * kDeg), -1.0, 1.2);
        return {cl, 0.008 + 0.006 * cl * cl};
    }
    const double a0 = (p.alpha0Deg + p.alpha0PerTc * (tc - 0.09)) * kDeg;
    const double ae = alpha - a0;
    const double lin = p.liftSlope * ae;
    // Smooth clip of the attached lift at +clMax / -0.8 clMax.
    const double lim = lin >= 0.0 ? p.clMax : 0.8 * p.clMax;
    const double q = lin / lim, q2 = q * q;
    const double clAtt = lin / std::sqrt(std::sqrt(1.0 + q2 * q2));
    const double sa = std::sin(alpha), ca = std::cos(alpha);
    const double clFp = p.flatPlateCl * 2.0 * sa * ca, cdFp = p.cd0 + p.cd90 * sa * sa;
    const double aStall = lim / p.liftSlope + 3.0 * kDeg;
    const double w = 1.0 / (1.0 + std::exp(-(std::fabs(ae) - aStall) / (p.stallWidthDeg * kDeg)));
    double cl = lerp(clAtt, clFp, w);
    const double dc = clAtt - p.clDesign;
    const double thick = tc > 0.12 ? 0.25 * (tc - 0.12) : 0.0;
    const double cd = lerp(p.cd0 + thick + p.cdRise * dc * dc, cdFp, w);
    // Rotational augmentation: part of the difference between potential and 2-D lift is recovered inboard.
    if (ae > 0.0 && ae < 0.6) {
        const double pot = p.liftSlope * ae;
        if (pot > cl) cl += clamp(p.stallDelay * cOverR * cOverR, 0.0, 1.0) * (pot - cl);
    }
    return {cl, cd};
}

double interp(const std::array<double, kPropStations>& x, const std::array<double, kPropStations>& y, int n, double at) {
    if (at <= x[0]) return y[0];
    for (int i = 1; i < n; ++i) {
        const auto k = static_cast<size_t>(i);
        if (at <= x[k]) return lerp(y[k - 1], y[k], (at - x[k - 1]) / (x[k] - x[k - 1]));
    }
    return y[static_cast<size_t>(n - 1)];
}

}  // namespace

PropSpec nacaTr640Prop(double beta75Deg) {
    PropSpec s;
    s.radius = 1.524;
    s.nGeom = 10;
    s.x = {0.20, 0.30, 0.45, 0.60, 0.70, 0.75, 0.80, 0.90, 0.95, 1.00};
    s.chordR = {0.143, 0.170, 0.197, 0.195, 0.180, 0.169, 0.155, 0.117, 0.088, 0.037};
    s.tc = {0.30, 0.20, 0.12, 0.098, 0.088, 0.082, 0.077, 0.069, 0.065, 0.065};
    // Constant geometric pitch with a design angle of kDesign at 0.75R.
    constexpr double kDesign = 29.9;
    const double k = 0.75 * std::tan(kDesign * kDeg);
    const double tipDesign = std::atan(k) / kDeg;
    for (int i = 0; i < s.nGeom; ++i) {
        const auto j = static_cast<size_t>(i);
        s.twistDeg[j] = std::atan(k / s.x[j]) / kDeg - tipDesign;
    }
    s.tipPitchDeg = beta75Deg - (kDesign - tipDesign);
    return s;
}

PropSpec warpDriveProp(double diameter, double tipPitchDeg, double chordScale, double twistDesignDeg) {
    PropSpec s = nacaTr640Prop(15.0);
    s.radius = 0.5 * diameter;
    s.tipPitchDeg = tipPitchDeg;
    // Same validated blade family, slimmer, with the blunt tip of the carbon blade. Chord, twist and section values
    // are fitted so that static rpm, the rpm rise with airspeed and the documented pitch agree [low].
    const double k = 0.75 * std::tan(twistDesignDeg * kDeg);
    for (int i = 0; i < s.nGeom; ++i) {
        const auto j = static_cast<size_t>(i);
        s.chordR[j] *= chordScale;
        s.twistDeg[j] = std::atan(k / s.x[j]) / kDeg - std::atan(k) / kDeg;
    }
    s.chordR[static_cast<size_t>(s.nGeom - 1)] *= 2.0;
    s.polar.liftSlope = 4.8;
    s.polar.alpha0Deg = -2.0;
    return s;
}

void setLegacyPolar(PropSpec& s) { s.legacy = true; }

void Propeller::geometry() {
    const double x0 = spec_.hubRatio, dx = (1.0 - x0) / kElements;
    for (int i = 0; i < kElements; ++i) {
        const double x = x0 + (i + 0.5) * dx;
        Element& e = el_[static_cast<size_t>(i)];
        e.r = x * spec_.radius;
        e.dr = dx * spec_.radius;
        e.theta = (spec_.tipPitchDeg + interp(spec_.x, spec_.twistDeg, spec_.nGeom, x)) * kDeg;
        e.chord = interp(spec_.x, spec_.chordR, spec_.nGeom, x) * spec_.radius;
        e.tc = interp(spec_.x, spec_.tc, spec_.nGeom, x);
    }
}

PropLoads Propeller::solve(double omega, double v, double rho) const {
    PropLoads out;
    omega = std::fmax(omega, 0.0);
    v = std::fmax(v, 0.0);
    const double B = spec_.blades, R = spec_.radius, hub = spec_.hubRatio * R;
    for (const Element& e : el_) {
        const double u = omega * e.r;
        const double s = std::sqrt(u * u + v * v);
        if (s <= 0.0) continue;
        const double cp = u / s, sp = v / s;  // cos/sin of the geometric inflow angle
        const double sigma = B * e.chord / (2.0 * kPi * e.r);
        const double cOverR = e.chord / e.r;
        Coef c{};
        double cn = 0, ct = 0, F = 1, snp = 0, csp = 0;
        auto residual = [&](double phi) {
            snp = std::sin(phi);
            csp = std::cos(phi);
            c = section(spec_, e.theta - phi, e.tc, cOverR);
            cn = c.cl * csp - c.cd * snp;
            ct = c.cl * snp + c.cd * csp;
            const double ft = B * (R - e.r) / (2.0 * e.r * snp);
            const double fh = B * (e.r - hub) / (2.0 * hub * snp);
            F = (2.0 / kPi) * std::acos(std::exp(-ft)) * (2.0 / kPi) * std::acos(std::exp(-fh));
            F = std::fmax(F, 0.02);
            return cp * snp * snp - sp * snp * csp - sigma * (cn * cp + ct * sp) / (4.0 * F);
        };
        double lo = 1e-6, hi = 0.5 * kPi;
        for (int it = 0; it < 36; ++it) {
            const double m = 0.5 * (lo + hi);
            if (residual(m) < 0.0) lo = m; else hi = m;
        }
        const double phi = 0.5 * (lo + hi);
        residual(phi);
        const double kt = sigma * ct / (4.0 * F * snp), kn = sigma * cn / (4.0 * F * snp);
        double den = cp * (csp + kt) + sp * (snp - kn);
        den = std::fmax(den, 0.05);
        const double W = s / den;
        const double qc = 0.5 * rho * W * W * B * e.chord * e.dr;
        out.thrust += qc * cn;
        out.torque += qc * ct * e.r;
    }
    return out;
}

void Propeller::init(const PropSpec& s) {
    setGeometry(s);
    const double R = spec_.radius;
    for (int i = 0; i <= kTable; ++i) {
        const double psi = 0.5 * kPi * i / kTable;
        const double w = std::cos(psi) / (0.75 * R), v = std::sin(psi);  // unit reference speed
        const PropLoads l = solve(i == kTable ? 0.0 : w, v, 1.0);
        ct_[static_cast<size_t>(i)] = l.thrust;
        cq_[static_cast<size_t>(i)] = l.torque;
    }
}

PropLoads Propeller::eval(double omega, double v, double rho) const {
    const double u = 0.75 * spec_.radius * std::fmax(omega, 0.0);
    v = std::fmax(v, 0.0);
    const double s2 = u * u + v * v;
    if (!(s2 > 0.0)) return {};
    const double f = std::atan2(v, u) * (kTable / (0.5 * kPi));
    int i = static_cast<int>(f);
    i = i < 0 ? 0 : (i >= kTable ? kTable - 1 : i);
    const double t = clamp(f - i, 0.0, 1.0);
    const auto k = static_cast<size_t>(i);
    const double q = rho * s2;
    return {q * lerp(ct_[k], ct_[k + 1], t), q * lerp(cq_[k], cq_[k + 1], t)};
}

}  // namespace trike
