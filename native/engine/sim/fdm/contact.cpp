// Ground: tangent planes and surface properties under the wheels, deterministic roughness, tyre bristle states,
// touchdown / strike / ditching events.
#include <cstdint>

#include "sim/fdm/aircraft.h"

namespace trike {
namespace {

struct SurfaceData { double roll, grip, rough; };
// Indexed by Surface: rolling resistance, tyre grip, roughness amplitude [m]. [low]
constexpr SurfaceData kSurface[kSurfaceCount] = {
    {0.30, 0.20, 0.0},    // water
    {0.150, 0.50, 0.012}, // sand
    {0.050, 0.55, 0.008}, // grass
    {0.090, 0.55, 0.025}, // crop
    {0.040, 0.60, 0.010}, // dirt
    {0.015, 0.80, 0.0},   // asphalt
    {0.200, 0.50, 0.060}, // forest
    {0.060, 0.70, 0.050}, // rock
    {0.020, 0.75, 0.003}, // urban
    {0.070, 0.25, 0.010}, // snow
};

double lattice(int64_t i, int64_t j) {
    uint64_t h = static_cast<uint64_t>(i) * 0x9E3779B97F4A7C15ULL ^ static_cast<uint64_t>(j) * 0xC2B2AE3D27D4EB4FULL;
    h ^= h >> 29;
    h *= 0xBF58476D1CE4E5B9ULL;
    return static_cast<double>(h >> 40) * (2.0 / 16777216.0) - 1.0;
}

// Value noise with a 1.5 m lattice, in [-1, 1].
double bumps(double n, double e) {
    const double a = n / 1.5, b = e / 1.5;
    const double fa = std::floor(a), fb = std::floor(b);
    const int64_t i = static_cast<int64_t>(fa), j = static_cast<int64_t>(fb);
    const double u = smoothstep(0.0, 1.0, a - fa), v = smoothstep(0.0, 1.0, b - fb);
    return lerp(lerp(lattice(i, j), lattice(i + 1, j), u), lerp(lattice(i, j + 1), lattice(i + 1, j + 1), u), v);
}

constexpr double kStrikeSpeed = 3.0;  // structural contact faster than this wrecks the aircraft [m/s] [low]

}  // namespace

Aircraft::Ground Aircraft::groundAt(double n, double e) const {
    const TerrainSample s = terrain_->sample(n, e);
    Ground g;
    const double water = terrain_->waterLevel();
    g.water = s.surface == Surface::Water || water > s.h;
    const double h = g.water && water > s.h ? water : s.h;
    g.p0 = {n, e, -h};
    g.n = g.water ? Vec3{0.0, 0.0, -1.0} : s.normal;
    const SurfaceData& d = kSurface[static_cast<int>(s.surface)];
    g.muRoll = d.roll;
    g.muGrip = d.grip;
    g.rough = d.rough * bumps(n, e);
    return g;
}

void Aircraft::wheelKinematics(const X& x, Vec3 pos[3], Vec3 vel[3]) const {
    const Quat qrel = Quat{std::cos(0.5 * x.pr), 0.0, std::sin(0.5 * x.pr), 0.0} *
                      Quat{std::cos(0.5 * x.rr), std::sin(0.5 * x.rr), 0.0, 0.0};
    const Vec3 a2{std::cos(x.pr), 0.0, -std::sin(x.pr)};
    const Vec3 Wc = x.ww + Vec3{0.0, x.prd, 0.0} + a2 * x.rrd;
    for (int i = 0; i < 3; ++i) {
        const Vec3 p = qrel.rotate(spec_.gear.leg[i].r);
        pos[i] = x.pH + x.qw.rotate(p);
        vel[i] = x.vH + x.qw.rotate(cross(Wc, p));
    }
}

void Aircraft::updateTyres(double dt, const Frozen& f) {
    Vec3 pos[3], vel[3];
    wheelKinematics(x_, pos, vel);
    const Quat qc = x_.qw * Quat::fromAxisAngle({0, 1, 0}, x_.pr) * Quat::fromAxisAngle({1, 0, 0}, x_.rr);
    for (int i = 0; i < 3; ++i) {
        const Ground& g = f.ground[i];
        const double depth = dot(g.n, g.p0 - pos[i]) + g.rough;
        if (depth <= 0.0 || g.water) {
            x_.bristle[i][0] = x_.bristle[i][1] = 0.0;
            continue;
        }
        const Vec3 head = qc.rotate(i == 0 ? Vec3{std::cos(f.steer), std::sin(f.steer), 0.0} : Vec3{1, 0, 0});
        const Vec3 el = normalize(head - g.n * dot(head, g.n));
        const Vec3 et = cross(g.n, el);
        const double u = dot(vel[i], el), v = dot(vel[i], et);
        const double relax = 1.0 + std::fabs(u) * dt / spec_.gear.relaxation;
        // Friction limit expressed as a deflection limit (stick -> slip).
        const double perMu = spec_.gear.relaxation / spec_.gear.leg[i].corner;  // deflection per unit friction
        const double lim = g.muGrip * perMu;
        const double blim = std::fmin(g.muGrip, spec_.gear.brakeMu) * f.brake * perMu;
        x_.bristle[i][0] = f.brake > 0.0 && spec_.gear.leg[i].braked
                               ? clamp(x_.bristle[i][0] + u * dt, -blim, blim) : 0.0;
        x_.bristle[i][1] = clamp((x_.bristle[i][1] + v * dt) / relax, -lim, lim);
    }
}

void Aircraft::contacts(double dt, const Frozen& f, const Vec3 preVel[3]) {
    Vec3 pos[3], vel[3];
    wheelKinematics(x_, pos, vel);
    const Vec3 upW = x_.qw.rotate({0, 0, -1});
    bool any = false;
    double sink = -1.0;
    const double vl = 0.9 * std::pow(spec_.massTotal() / spec_.wing.area, 0.25);  // CAP 482 S474 limit descent
    for (int i = 0; i < 3; ++i) {
        const Ground& g = f.ground[i];
        const double depth = dot(g.n, g.p0 - pos[i]) + g.rough;
        const bool down = depth > 0.0;
        double load = 0.0;
        if (down) {
            if (g.water) { crash(kEvDitch); return; }
            any = true;
            load = std::fmax(spec_.gear.leg[i].k * depth - spec_.gear.leg[i].c * dot(vel[i], g.n), 0.0);
            if (!wheelDown_[i]) sink = std::fmax(sink, -dot(preVel[i], g.n));
            if (depth > spec_.gear.travel) crash(0);
        }
        wheelDown_[i] = down;
        tel_.wheelLoad[i] = load;
    }

    // Structure that must never touch: wing tips, nose and keel ends, then carriage nose and propeller arc.
    struct Point { Vec3 r; uint32_t ev; bool wing; };
    const double tipX = -0.5 * spec_.wing.span * std::tan(spec_.wing.sweep) + 0.9;
    const Point pts[] = {
        {{tipX, -0.5 * spec_.wing.span, 0.15}, kEvWingStrike, true},
        {{tipX, 0.5 * spec_.wing.span, 0.15}, kEvWingStrike, true},
        {{1.3, 0.0, 0.0}, kEvWingStrike, true},
        {{-1.6, 0.0, 0.0}, kEvWingStrike, true},
        {{1.7, 0.0, 1.9}, 0u, false},
        {{spec_.thrustPoint.x, 0.0, spec_.thrustPoint.z + 0.86}, kEvPropStrike, false},
        {{0.2, -0.45, 1.6}, 0u, false},
        {{0.2, 0.45, 1.6}, 0u, false},
    };
    const Quat qrel = Quat::fromAxisAngle({0, 1, 0}, x_.pr) * Quat::fromAxisAngle({1, 0, 0}, x_.rr);
    const Quat qc = x_.qw * qrel;
    const Ground g = groundAt(x_.pH.x, x_.pH.y);
    for (const Point& p : pts) {
        const Vec3 pw = p.wing ? p.r : qrel.rotate(p.r);
        const Vec3 at = x_.pH + x_.qw.rotate(pw);
        const Vec3 pn = g.p0 - at;
        // Height of the plane through the hang point's ground sample, re-sampled only near contact.
        if (dot(g.n, pn) < -1.0) continue;
        const Ground local = groundAt(at.x, at.y);
        const double depth = dot(local.n, local.p0 - at);
        if (depth <= 0.0) continue;
        if (local.water) { crash(kEvDitch); return; }
        raise(p.ev);
        const Vec3 wc = p.wing ? x_.ww : x_.ww + Vec3{0.0, x_.prd, 0.0} + Vec3{x_.rrd, 0.0, 0.0};
        const Vec3 v = x_.vH + x_.qw.rotate(cross(wc, pw));
        if (-dot(v, local.n) > kStrikeSpeed || norm(v) > 6.0 || depth > 0.4) crash(p.ev);
        any = true;
    }

    // Overturned on the ground.
    if (any && (qc.rotate({0, 0, -1}).z > -0.35 || upW.z > -0.25)) crash(0);

    sinceTouchdown_ += dt;
    if (sink >= 0.0) {
        if (airTime_ > 0.15) {
            raise(kEvTouchdown);
            tel_.touchdownSink = sink;
            sinceTouchdown_ = 0.0;
        } else if (sinceTouchdown_ < 0.3) {
            tel_.touchdownSink = std::fmax(tel_.touchdownSink, sink);
        }
        // Severity applies to every wheel arrival, including the second half of a bounce.
        if (sink > 1.55 * vl) crash(0);
        else if (sink > vl) raise(kEvHardLanding);
    }
    if (any) {
        airTime_ = 0.0;
        everGround_ = true;
    } else {
        const bool was = airTime_ < 0.25;
        airTime_ += dt;
        if (was && airTime_ >= 0.25 && everGround_) raise(kEvLiftoff);
    }
}

}  // namespace trike
