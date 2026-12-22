#include "sim/fdm/wing.h"

namespace trike {

void WingModel::section(double a, double slope, double phi, double& cl, double& cd, double& cm,
                        double stallDelay) const {
    const double w = spec_.stallWidth;
    double sep = 0.0;
    const double as = spec_.alphaStall + stallDelay;
    if (a > as - w) sep = smoothstep(as - w, as + w, a);
    else if (a < spec_.alphaStallNeg + w) sep = smoothstep(-spec_.alphaStallNeg - w, -spec_.alphaStallNeg + w, -a);
    const double s = std::sin(a), c = std::cos(a);
    const double clA = slope * (a - spec_.alpha0);
    cl = (1.0 - sep) * clA + sep * (2.0 * spec_.clSeparated * s * c);  // separated sail: flat-topped, not a stalled rigid plate
    cd = spec_.cd0 + (1.0 - sep) * phi * induced_ * clA * clA + sep * 1.8 * s * s + spec_.cdHighAlpha * sq(std::fmax(0.0, std::fmin(a, as) - 21.0 * kDeg));
    cm = (1.0 - sep) * cm0Section_ - sep * s * (0.12 + 0.25 * (1.0 - c));  // centre of pressure moves aft with incidence
}

void WingModel::init(const WingSpec& s) {
    spec_ = s;
    const double aspect = s.span * s.span / s.area;
    slope_ = helmboldSlope(aspect, s.sweep, s.kappa);
    induced_ = 1.0 / (kPi * s.oswald * aspect);
    chord_ = s.area / s.span;
    // Cosine-free uniform strips with a linear taper (root chord 1.3, tip 0.7 of the mean).
    const double half = 0.5 * s.span, dy = s.span / kStrips, tanL = std::tan(s.sweep);
    double aSum = 0, ya = 0, twA = 0, twXa = 0;
    for (int i = 0; i < kStrips; ++i) {
        Strip& p = strip_[i];
        // Mirrored pairs are built from the same magnitude so symmetric flight is exactly symmetric.
        const int j = i < kStrips / 2 ? i : kStrips - 1 - i;
        const double ay = half - (j + 0.5) * dy;
        const double eta = ay / half;
        p.y = i < kStrips / 2 ? -ay : ay;
        p.chord = chord_ * (1.3 - 0.6 * eta);
        p.area = p.chord * dy;
        p.twist = -s.washout * std::pow(eta, s.washoutExp);
        p.cosT = std::cos(p.twist);
        p.sinT = std::sin(p.twist);
        p.x = -ay * tanL;
        p.delay = s.tipStallDelay * eta;
        aSum += p.area;
        ya += p.area * ay;
        twA += p.area * p.twist;
    }
    const double yBar = ya / aSum, twBar = twA / aSum;
    for (Strip& p : strip_) {
        p.area *= s.area / aSum;
        // Place the root so that the aerodynamic centre lies staticMargin chords behind the hang point.
        p.x += yBar * tanL - s.staticMargin * chord_;
        twXa += p.area * (p.twist - twBar) * p.x;
    }
    // Zero-lift moment contributed by the washout; the section reflex makes up the remainder of cm0.
    cm0Section_ = s.cm0 - slope_ * twXa / (s.area * chord_);
    double best = -1.0;
    for (int k = 0; k <= 160; ++k) {
        const double a = (10.0 + 0.2 * k) * kDeg;
        WingOut o;
        eval({std::cos(a), 0.0, std::sin(a)}, {}, 2.0, 1e4, o);
        const double lift = std::sin(a) * o.F.x - std::cos(a) * o.F.z;
        if (lift > best) { best = lift; alphaMax_ = a; }
    }
}

void WingModel::eval(const Vec3& vel, const Vec3& omega, double rho, double h, WingOut& out) const {
    out = WingOut{};
    const double phi = h < 3.0 * spec_.span ? groundEffectPhi(h / spec_.span) : 1.0;
    const double lift = 1.0 + 0.04 * (1.0 - phi);  // small lift increment in ground effect [low]
    const double slope = slope_ * lift;
    // The sail twists under load, relieving the lift asymmetry of roll and yaw rate. Both reliefs act on stability-axis
    // rates, so that a steady level turn (no roll about the velocity) produces no spurious body-axis roll damping.
    const double vxz = std::sqrt(vel.x * vel.x + vel.z * vel.z);
    const double ca = vxz > 1e-3 ? vel.x / vxz : 1.0, sa = vxz > 1e-3 ? vel.z / vxz : 0.0;
    const double ps = spec_.rollRelief * (omega.x * ca + omega.z * sa);
    const double rs = spec_.yawRelief * (omega.z * ca - omega.x * sa);
    const double pe = ps * ca - rs * sa, re = ps * sa + rs * ca;

    double fx = 0, fz = 0, mx = 0, my = 0, mz = 0, stalled = 0;
    for (const Strip& p : strip_) {
        // Local velocity v + omega x r (chordwise-normal plane only; spanwise flow is ignored).
        const double u = vel.x - re * p.y;
        const double w = vel.z + pe * p.y - omega.y * p.x;
        const double v2 = u * u + w * w;
        if (v2 < 1e-6) continue;
        // Local incidence including twist: rotate (u, w) by the twist angle before atan2.
        const double a = std::atan2(w * p.cosT + u * p.sinT, u * p.cosT - w * p.sinT);
        double cl, cd, cm;
        section(a, slope, phi, cl, cd, cm, p.delay);
        const double qS = 0.5 * rho * v2 * p.area;
        const double k = qS / std::sqrt(v2);
        const double sx = k * (cl * w - cd * u);
        const double sz = k * (-cl * u - cd * w);
        fx += sx;
        fz += sz;
        mx += p.y * sz;
        my += -p.x * sz + qS * p.chord * cm;
        mz += -p.y * sx;
        if (a > spec_.alphaStall + p.delay || a < spec_.alphaStallNeg) stalled += p.area;
    }
    // Sideslip: dynamic pressure times the lateral velocity ratio.
    const double v = std::sqrt(dot(vel, vel));
    const double qSv = 0.5 * rho * spec_.area * v * vel.y;  // = q S beta
    my += 0.25 * rho * v * spec_.area * chord_ * chord_ * spec_.cmq * omega.y;
    out.F = {fx, qSv * spec_.cyBeta, fz};
    out.M = {mx + qSv * spec_.span * spec_.clBeta, my, mz + qSv * spec_.span * spec_.cnBeta};
    out.stalled = stalled / spec_.area;
}

}  // namespace trike
