// Equations of motion of the two bodies by Kane's method, expressed in the wing frame. Generalised speeds:
// hang-point velocity, wing rates, relative pitch rate, relative roll rate (8). Joint forces do not appear; the
// pilot, trim bungee, friction and stops act on the two relative coordinates only, so they cannot change the
// system's momentum.
#include "sim/fdm/aircraft.h"

namespace trike {
namespace {

constexpr int kN = 8;

// Symmetric positive definite solve (Cholesky), in place; only the lower triangle of a is read.
void solve(double a[kN][kN], double b[kN]) {
    double inv[kN];
    for (int j = 0; j < kN; ++j) {
        double d = a[j][j];
        for (int k = 0; k < j; ++k) d -= a[j][k] * a[j][k];
        inv[j] = 1.0 / std::sqrt(d);
        for (int i = j + 1; i < kN; ++i) {
            double s = a[i][j];
            for (int k = 0; k < j; ++k) s -= a[i][k] * a[j][k];
            a[i][j] = s * inv[j];
        }
    }
    for (int i = 0; i < kN; ++i) {
        for (int k = 0; k < i; ++k) b[i] -= a[i][k] * b[k];
        b[i] *= inv[i];
    }
    for (int i = kN - 1; i >= 0; --i) {
        for (int k = i + 1; k < kN; ++k) b[i] -= a[k][i] * b[k];
        b[i] *= inv[i];
    }
}

constexpr Vec3 hadamard(const Vec3& a, const Vec3& b) { return {a.x * b.x, a.y * b.y, a.z * b.z}; }

double stopTorque(double q, double qd, double lo, double hi, double k, double c) {
    if (q > hi) return -k * (q - hi) - c * qd;
    if (q < lo) return -k * (q - lo) - c * qd;
    return 0.0;
}

}  // namespace

void Aircraft::derivative(const X& x, const Frozen& f, D& out) const {
    const Mat3 Rw = x.qw.toMat3(), RwT = Rw.transpose();
    const double cp = std::cos(x.pr), sp = std::sin(x.pr), cr = std::cos(x.rr), sr = std::sin(x.rr);
    const Mat3 C{{cp, sp * sr, sp * cr, 0.0, cr, -sr, -sp, cp * sr, cp * cr}};  // carriage -> wing: Ry(pr) Rx(rr)
    const Mat3 CT = C.transpose();
    const Vec3 a1{0.0, 1.0, 0.0}, a2{cp, 0.0, -sp};
    const double mw = spec_.wingBody.mass, mc = spec_.carriage.mass;
    const Vec3 rw = spec_.wingBody.cg, rc = C * spec_.carriage.cg;
    const Vec3 Iwd = spec_.wingBody.inertia, Icd = spec_.carriage.inertia;
    Mat3 Ic{};  // C diag(I) C^T
    {
        const Mat3 CI{{C.m[0] * Icd.x, C.m[1] * Icd.y, C.m[2] * Icd.z, C.m[3] * Icd.x, C.m[4] * Icd.y,
                       C.m[5] * Icd.z, C.m[6] * Icd.x, C.m[7] * Icd.y, C.m[8] * Icd.z}};
        Ic = CI * CT;
    }

    // Partial velocities of both mass centres and partial rates of both bodies.
    const Vec3 ex{1, 0, 0}, ey{0, 1, 0}, ez{0, 0, 1}, o{};
    const Vec3 vw[kN] = {ex, ey, ez, cross(ex, rw), cross(ey, rw), cross(ez, rw), o, o};
    const Vec3 vc[kN] = {ex, ey, ez, cross(ex, rc), cross(ey, rc), cross(ez, rc), cross(a1, rc), cross(a2, rc)};
    const Vec3 ww[kN] = {o, o, o, ex, ey, ez, o, o};
    const Vec3 wc[kN] = {o, o, o, ex, ey, ez, a1, a2};

    double M[kN][kN];
    for (int k = 0; k < kN; ++k) {
        const Vec3 pw = vw[k] * mw, pc = vc[k] * mc, hw = hadamard(Iwd, ww[k]), hc = Ic * wc[k];
        for (int j = k; j < kN; ++j) M[j][k] = dot(vw[j], pw) + dot(vc[j], pc) + dot(ww[j], hw) + dot(wc[j], hc);
    }

    // Bias accelerations (all generalised accelerations zero).
    const Vec3 Ww = x.ww;
    const Vec3 Wc = Ww + a1 * x.prd + a2 * x.rrd;
    const Vec3 Wcd = cross(Ww, a1) * x.prd + cross(Ww + a1 * x.prd, a2) * x.rrd;
    const Vec3 aw = cross(Ww, cross(Ww, rw));
    const Vec3 ac = cross(Wcd, rc) + cross(Wc, cross(Wc, rc));

    const Vec3 g = RwT * Vec3{0.0, 0.0, g_};
    const Vec3 Fw = (g - aw) * mw;
    const Vec3 Fc = (g - ac) * mc;
    const Vec3 Tw = -cross(Ww, hadamard(Iwd, Ww));
    const Vec3 rotor = C * Vec3{f.rotor, 0.0, 0.0};
    const Vec3 Tc = -(Ic * Wcd) - cross(Wc, Ic * Wc + rotor) + C * f.bodyM;

    double b[kN];
    for (int k = 0; k < kN; ++k) b[k] = dot(vw[k], Fw) + dot(vc[k], Fc) + dot(ww[k], Tw) + dot(wc[k], Tc);

    // A force F at point p (wing frame, from the hang point) on the carriage.
    Vec3 cF{}, cM{};
    const auto carriageForce = [&](const Vec3& p, const Vec3& F) { cF += F; cM += cross(p, F); };
    carriageForce(rc, C * f.bodyF);
    carriageForce(C * spec_.thrustPoint, C * f.thrust);

    if (f.contact) {
        const Vec3 vH = RwT * x.vH;
        const double cs = std::cos(f.steer), ss = std::sin(f.steer);
        for (int i = 0; i < 3; ++i) {
            const Leg& leg = spec_.gear.leg[i];
            const Ground& gr = f.ground[i];
            const Vec3 p = C * leg.r;
            const Vec3 pos = x.pH + Rw * p;
            const double depth = dot(gr.n, gr.p0 - pos) + gr.rough;
            if (depth <= 0.0 || gr.water) continue;
            const Vec3 vel = Rw * (vH + cross(Wc, p));
            const double vn = dot(vel, gr.n);
            const double fn = leg.k * depth - leg.c * vn * clamp(depth * 40.0, 0.0, 1.0);
            if (fn <= 0.0) continue;
            // Tyre axes in the ground plane.
            const Vec3 head = Rw * (C * (i == 0 ? Vec3{cs, ss, 0.0} : Vec3{1.0, 0.0, 0.0}));
            const Vec3 el = normalize(head - gr.n * dot(head, gr.n));
            const Vec3 et = cross(el, gr.n) * -1.0;  // to the right
            const double u = dot(vel, el), v = dot(vel, et);
            const GearSpec& gs = spec_.gear;
            const double kt = leg.corner * leg.k * depth / gs.relaxation;  // cornering force grows with load
            const double damp = gs.tyreC / (1.0 + 2.0 * std::fabs(u)) * clamp(depth * 40.0, 0.0, 1.0);
            const double roll = gr.muRoll * fn * clamp(u * 8.0, -1.0, 1.0);
            double fl = -roll, ft = -kt * x.bristle[i][1] - damp * v;
            const double brake = leg.braked ? f.brake : 0.0;
            if (brake > 0.0) {
                const double lim = fn * std::fmin(gs.brakeMu, gr.muGrip) * brake;
                fl += clamp(-kt * x.bristle[i][0] - gs.tyreC * u * clamp(depth * 40.0, 0.0, 1.0), -lim, lim);
            }
            const double lim = gr.muGrip * fn;
            ft = clamp(ft, -lim, lim);
            carriageForce(p, RwT * (gr.n * fn + el * fl + et * ft));
        }
    }

    // External loads through the partial velocities of their points of application.
    for (int k = 0; k < 3; ++k) b[k] += (&cF.x)[k];
    b[3] += cM.x; b[4] += cM.y; b[5] += cM.z;
    b[6] += dot(cM, a1);
    b[7] += dot(cM, a2);
    b[0] += f.wingF.x; b[1] += f.wingF.y; b[2] += f.wingF.z;
    b[3] += f.wingM.x; b[4] += f.wingM.y; b[5] += f.wingM.z;

    // Internal joint moments (positive on the carriage, equal and opposite on the wing).
    const PilotSpec& ps = spec_.pilot;
    double tp = -ps.jointDamping * x.prd + stopTorque(x.pr, x.prd, ps.pitchStopLo, ps.pitchStopHi, ps.stopK, ps.stopC);
    double tr = -ps.jointDamping * x.rrd + stopTorque(x.rr, x.rrd, -ps.rollStop, ps.rollStop, ps.stopK, ps.stopC);
    if (f.holdPitch) tp += ps.servoPitch(x.pr, x.prd, f.prTarget);
    if (f.holdRoll) tr += ps.servoRoll(x.rr, x.rrd, f.rrTarget);
    tp -= f.bungee;
    b[6] += tp;
    b[7] += tr;

    solve(M, b);
    out.aH = Rw * Vec3{b[0], b[1], b[2]};
    out.wwd = {b[3], b[4], b[5]};
    out.prdd = b[6];
    out.rrdd = b[7];
}

void Aircraft::integrate(double dt, const Frozen& f) {
    // Classical RK4.
    const auto advance = [](const X& x, const X& rate, const D& d, double h, X& y) {
        y.pH = x.pH + rate.vH * h;
        y.vH = x.vH + d.aH * h;
        const Quat qd = rate.qw * Quat{0.0, rate.ww.x, rate.ww.y, rate.ww.z};
        y.qw = {x.qw.w + 0.5 * h * qd.w, x.qw.x + 0.5 * h * qd.x, x.qw.y + 0.5 * h * qd.y, x.qw.z + 0.5 * h * qd.z};
        y.ww = x.ww + d.wwd * h;
        y.pr = x.pr + rate.prd * h;
        y.rr = x.rr + rate.rrd * h;
        y.prd = x.prd + d.prdd * h;
        y.rrd = x.rrd + d.rrdd * h;
    };
    D k1, k2, k3, k4;
    X y2 = x_, y3 = x_, y4 = x_;
    derivative(x_, f, k1);
    advance(x_, x_, k1, 0.5 * dt, y2);
    derivative(y2, f, k2);
    advance(x_, y2, k2, 0.5 * dt, y3);
    derivative(y3, f, k3);
    advance(x_, y3, k3, dt, y4);
    derivative(y4, f, k4);

    const double h = dt / 6.0;
    const Quat q1 = x_.qw * Quat{0.0, x_.ww.x, x_.ww.y, x_.ww.z};
    const Quat q2 = y2.qw * Quat{0.0, y2.ww.x, y2.ww.y, y2.ww.z};
    const Quat q3 = y3.qw * Quat{0.0, y3.ww.x, y3.ww.y, y3.ww.z};
    const Quat q4 = y4.qw * Quat{0.0, y4.ww.x, y4.ww.y, y4.ww.z};
    x_.pH += (x_.vH + (y2.vH + y3.vH) * 2.0 + y4.vH) * h;
    x_.vH += (k1.aH + (k2.aH + k3.aH) * 2.0 + k4.aH) * h;
    x_.qw.w += 0.5 * h * (q1.w + 2.0 * (q2.w + q3.w) + q4.w);
    x_.qw.x += 0.5 * h * (q1.x + 2.0 * (q2.x + q3.x) + q4.x);
    x_.qw.y += 0.5 * h * (q1.y + 2.0 * (q2.y + q3.y) + q4.y);
    x_.qw.z += 0.5 * h * (q1.z + 2.0 * (q2.z + q3.z) + q4.z);
    x_.qw = x_.qw.normalized();
    x_.pr += h * (x_.prd + 2.0 * (y2.prd + y3.prd) + y4.prd);
    x_.rr += h * (x_.rrd + 2.0 * (y2.rrd + y3.rrd) + y4.rrd);
    x_.ww += (k1.wwd + (k2.wwd + k3.wwd) * 2.0 + k4.wwd) * h;
    x_.prd += h * (k1.prdd + 2.0 * (k2.prdd + k3.prdd) + k4.prdd);
    x_.rrd += h * (k1.rrdd + 2.0 * (k2.rrdd + k3.rrdd) + k4.rrdd);
}

}  // namespace trike
