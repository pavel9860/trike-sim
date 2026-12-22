#include "sim/fdm/aircraft.h"

#include "sim/env/atmosphere.h"

namespace trike {
namespace {
constexpr double kContactCheckAgl = 9.0;  // hang-point height below which ground contact is evaluated [m]
constexpr double kIasTau = 0.15, kVsTau = 0.3;  // instrument lags [s] [low]
}  // namespace

AircraftSpec quikGT450Loaded(EngineType engine, double totalMass) {
    AircraftSpec s;
    s.engine = engine;
    const double mc = totalMass - s.wingBody.mass;
    // Radii of gyration of a trike carriage with occupants about its CG: 0.55 / 0.62 / 0.45 m [low].
    s.carriage = {mc, {0.0, 0.0, 1.42}, {0.30 * mc, 0.38 * mc, 0.20 * mc}};
    return s;
}

void Aircraft::reset(const AircraftSpec& spec, const ITerrain& terrain, uint64_t seed) {
    spec_ = spec;
    terrain_ = &terrain;
    wing_.init(spec_.wing);
    power_.init(spec_.engine, seed);
    x_ = X{};
    tel_ = Telemetry{};
    state_ = AircraftState{};
    g_ = kG0;
    trim_ = 0.5;
    trimTable();
    airTime_ = 1e9;
    tasRate_ = 0.0;
    sinceTouchdown_ = 1e9;
    everGround_ = false;
    for (bool& w : wheelDown_) w = false;
}

// Incidence at which the free wing (hands off) balances about the hang point in 1-g level flight.
double Aircraft::trimAlpha(double trim, double& dragOffset) const {
    const double need = spec_.massTotal() * kG0;
    const double tau = trim * spec_.pilot.trimArm * need;
    double lo = 0.0, hi = wing_.alphaStallPos() - 3.0 * kDeg;
    WingOut o;
    double scale = 1.0;
    for (int it = 0; it < 40; ++it) {
        const double a = 0.5 * (lo + hi);
        const Vec3 dir{std::cos(a), 0.0, std::sin(a)};
        wing_.eval(dir * 25.0, {}, 1.225, 1e4, o);
        const double lift = std::sin(a) * o.F.x - std::cos(a) * o.F.z;
        scale = lift > 1.0 ? need / lift : need;
        if (o.M.y * scale + tau > 0.0) lo = a; else hi = a;
    }
    const double a = 0.5 * (lo + hi);
    // Wing drag tilts the hang-point force, and with it the free-hanging carriage.
    dragOffset = std::atan2(-o.F.x, -o.F.z) + a;
    return a;
}

void Aircraft::trimTable() {
    const Vec3 cg = spec_.carriage.cg;
    const double hang = std::atan2(-cg.x, cg.z);
    for (int i = 0; i < kTrimPoints; ++i)
        neutral_[i] = hang - trimAlpha(static_cast<double>(i) / (kTrimPoints - 1), offset_[i]);
}

double Aircraft::trimLookup(const double (&table)[kTrimPoints]) const {
    const double f = clamp(trim_, 0.0, 1.0) * (kTrimPoints - 1);
    const int i = static_cast<int>(f) < kTrimPoints - 1 ? static_cast<int>(f) : kTrimPoints - 2;
    return lerp(table[i], table[i + 1], f - i);
}

void Aircraft::initInFlight(const AircraftSpec& spec, const Vec3& posNed, double heading, double trim,
                            const ITerrain& terrain, uint64_t seed, double rpm) {
    reset(spec, terrain, seed);
    trim_ = trim;
    double drag = 0.0;
    const double a = trimAlpha(trim, drag);
    const AtmosphereState atm = isa(-posNed.z);
    WingOut o;
    wing_.eval({std::cos(a), 0.0, std::sin(a)}, {}, atm.rho, 1e4, o);
    const double lift = std::sin(a) * o.F.x - std::cos(a) * o.F.z;  // at 1 m/s
    const double v = std::sqrt(spec_.massTotal() * kG0 / lift);
    x_.pH = posNed;
    x_.qw = Quat::fromEuler(0.0, a, heading);
    x_.vH = {v * std::cos(heading), v * std::sin(heading), 0.0};
    x_.pr = barNeutralPitch() + drag;
    prCmd_ = x_.pr;
    rrCmd_ = 0.0;
    if (rpm > 0.0) power_.startRunningWarm(rpm, AirData{atm.rho, atm.T, atm.p});
    tel_.ias = casFromTas(v, atm);
    tel_.tas = tel_.gs = v;
    tel_.alpha = a;
    tel_.altitude = pressureAltitude(atm.p);
    tel_.power = power_.output();
    publish();
    tel_.agl = -posNed.z - terrain.height(posNed.x, posNed.y) - spec_.gear.leg[1].r.z;
}

void Aircraft::init(const AircraftSpec& spec, const Vec3& posNed, double heading, const ITerrain& terrain,
                    uint64_t seed) {
    reset(spec, terrain, seed);
    const double pr = barNeutralPitch() + trimDrag();
    prCmd_ = pr;
    rrCmd_ = 0.0;
    const TerrainSample s = terrain.sample(posNed.x, posNed.y);
    // Carriage level along the heading; the wing sits at -pr above it.
    x_.pr = pr;
    x_.qw = Quat::fromEuler(0.0, -pr, heading);
    x_.pH = {posNed.x, posNed.y, -s.h - spec_.gear.leg[1].r.z + 0.055};

    // Settle on the gear with heavy artificial damping, brakes on, in vacuum.
    Frozen f;
    f.contact = true;
    f.prTarget = pr;
    f.brake = 1.0;
    f.bungee = trim_ * spec_.pilot.trimArm * spec_.massTotal() * kG0;
    const double dt = 1.0 / 240.0;
    for (int k = 0; k < 1200; ++k) {
        if (k % 24 == 0) {
            Vec3 p[3], v[3];
            wheelKinematics(x_, p, v);
            for (int i = 0; i < 3; ++i) f.ground[i] = groundAt(p[i].x, p[i].y);
        }
        integrate(dt, f);
        updateTyres(dt, f);
        if (k < 960) {
            x_.vH *= 0.97;
            x_.ww *= 0.97;
            x_.prd *= 0.97;
            x_.rrd *= 0.97;
        }
    }
    x_.vH = {};
    x_.ww = {};
    x_.prd = x_.rrd = 0.0;
    Vec3 p[3], v[3];
    wheelKinematics(x_, p, v);
    double low = 1e9;
    for (int i = 0; i < 3; ++i) {
        const Ground g = groundAt(p[i].x, p[i].y);
        const double depth = dot(g.n, g.p0 - p[i]) + g.rough;
        wheelDown_[i] = depth > 0.0;
        tel_.wheelLoad[i] = std::fmax(spec_.gear.leg[i].k * depth, 0.0);
        low = std::fmin(low, -depth);
    }
    airTime_ = 0.0;
    everGround_ = true;
    tel_.onGround = true;
    tel_.agl = low;
    tel_.altitude = -x_.pH.z;
    tel_.power = power_.output();
    publish();
}

void Aircraft::setRawState(const X& x) {
    x_ = x;
    prCmd_ = x.pr;
    rrCmd_ = x.rr;
    publish();
}

void Aircraft::publish() {
    const Quat qrel = Quat::fromAxisAngle({0, 1, 0}, x_.pr) * Quat::fromAxisAngle({1, 0, 0}, x_.rr);
    state_.posNed = x_.pH;
    state_.velNed = x_.vH;
    state_.qWing = x_.qw;
    state_.omegaWing = x_.ww;
    state_.q_nb = (x_.qw * qrel).normalized();
    state_.omegaBody = qrel.rotateInv(x_.ww + Vec3{0.0, x_.prd, 0.0} +
                                      Vec3{std::cos(x_.pr), 0.0, -std::sin(x_.pr)} * x_.rrd);
    state_.wingPitchRel = x_.pr;
    state_.wingRollRel = x_.rr;
}

void Aircraft::step(double dt, const ControlInput& in, Environment& env) {
    if (tel_.crashed) {
        tel_.events = 0;
        return;
    }
    const EnvSample s = env.sample(x_.pH, tel_.tas, x_.qw, dt);
    step(dt, in, s);
}

void Aircraft::step(double dt, const ControlInput& in, const EnvSample& env) {
    tel_.events = 0;
    if (tel_.crashed) return;
    trim_ = clamp(in.trim, 0.0, 1.0);
    const PilotSpec& ps = spec_.pilot;
    Frozen f;

    // Pilot targets.
    const double bar = clamp(in.barPitch, -1.0, 1.0);
    const double bx = bar * (bar > 0.0 ? ps.pitchTravelFwd : ps.pitchTravelAft);
    // Speed reflex: airspeed bleeding off eases the bar in, building up eases it out. Transient only.
    // With the nose high it is deliberate and much stronger.
    const double wingPitch = std::asin(clamp(-x_.qw.rotate({1.0, 0.0, 0.0}).z, -1.0, 1.0));
    const double noseHigh = smoothstep(ps.noseHighFrom, ps.noseHighFull, wingPitch);
    const double gain = ps.speedReflex + noseHigh * (ps.noseHighReflex - ps.speedReflex);
    const double limit = ps.speedReflexMax + noseHigh * (ps.noseHighReflexMax - ps.speedReflexMax);
    const double reflex = airTime_ > 0.25 ? clamp(-gain * tasRate_ / kG0, -limit, limit) : 0.0;
    const double prWant = barNeutralPitch() + trimDrag() - bx / ps.barLever + reflex;
    const double rrWant = clamp(in.barRoll, -1.0, 1.0) * ps.rollTravel / ps.barLever;
    prCmd_ += clamp(std::fmax(prWant, ps.reachFwd) - prCmd_, -ps.barRate * dt, ps.barRate * dt);
    rrCmd_ += clamp(rrWant - rrCmd_, -ps.barRate * dt, ps.barRate * dt);
    f.holdPitch = !(in.handsOff || in.handsOffPitch);
    f.holdRoll = !in.handsOff;
    f.prTarget = f.holdPitch ? prCmd_ : x_.pr;
    f.rrTarget = f.holdRoll ? rrCmd_ : x_.rr;
    if (!f.holdPitch) prCmd_ = x_.pr;
    if (!f.holdRoll) rrCmd_ = x_.rr;
    f.bungee = trim_ * ps.trimArm * spec_.massTotal() * kG0;

    // Air.
    const double ground = terrain_->height(x_.pH.x, x_.pH.y);
    const double height = -x_.pH.z - ground;
    const double rho = env.atm.rho;
    const Quat qrel = Quat::fromAxisAngle({0, 1, 0}, x_.pr) * Quat::fromAxisAngle({1, 0, 0}, x_.rr);
    const Vec3 vAirW = x_.qw.rotateInv(x_.vH - env.windNed);
    // Gust rates are given in the frame passed to Environment::sample (the wing).
    const Vec3 rates = x_.ww - env.gustRatesBody;
    const double tas = norm(vAirW);
    WingOut wo;
    if (rho > 0.0) {
        wing_.eval(vAirW, rates, rho, height, wo);
        // Sail billow: shifting the weight loads one side of the sail more and rolls the wing that way.
        wo.M.x -= 0.5 * rho * vAirW.x * std::fabs(vAirW.x) * spec_.wing.area * spec_.wing.span * spec_.wing.billow *
                  clamp(x_.rr, -0.35, 0.35);
        f.wingF = wo.F;
        f.wingM = wo.M;

        const Vec3 wc = qrel.rotateInv(x_.ww + Vec3{0.0, x_.prd, 0.0});
        const Vec3 vc = qrel.rotateInv(vAirW) + cross(wc, spec_.carriage.cg);
        const double vm = norm(vc);
        f.bodyF = Vec3{vc.x * spec_.cdA.x, vc.y * spec_.cdA.y, vc.z * spec_.cdA.z} * (-0.5 * rho * vm);

        const PowerInput pi{in.throttle, in.ignA, in.ignB, in.starter};
        const PowerOutput& po = power_.step(dt, pi, std::fmax(vc.x, 0.0), AirData{rho, env.atm.T, env.atm.p});
        f.thrust = {po.thrust * (po.thrust > 0.0 ? 1.0 - spec_.thrustDeduction : 1.0), 0.0, 0.0};
        f.bodyM = {po.propTorque * (1.0 - spec_.torqueTrim), 0.0, 0.0};
        f.rotor = po.angMomX;
        tel_.power = po;
    } else {
        tel_.power = power_.output();
        f.rotor = tel_.power.angMomX;
    }

    // Ground planes under the wheels.
    f.brake = clamp(in.brake, 0.0, 1.0);
    f.contact = height < kContactCheckAgl;
    Vec3 pos[3], vel[3];
    wheelKinematics(x_, pos, vel);
    if (f.contact) {
        // Full nosewheel deflection at walking pace; at speed only as much as a cornering limit allows.
        const double wheelbase = spec_.gear.leg[0].r.x - spec_.gear.leg[1].r.x;
        const double v2 = std::fmax(sq(x_.vH.x) + sq(x_.vH.y), 1.0);
        f.steer = clamp(in.steer, -1.0, 1.0) * std::fmin(spec_.gear.maxSteer, spec_.gear.steerAccel * wheelbase / v2);
        for (int i = 0; i < 3; ++i) f.ground[i] = groundAt(pos[i].x, pos[i].y);
    }

    const Vec3 v0 = x_.vH;
    integrate(dt, f);
    if (f.contact) {
        updateTyres(dt, f);
        contacts(dt, f, vel);
    } else {
        const bool was = airTime_ < 0.25;
        airTime_ += dt;
        if (was && airTime_ >= 0.25 && everGround_) raise(kEvLiftoff);
        for (int i = 0; i < 3; ++i) {
            x_.bristle[i][0] = x_.bristle[i][1] = 0.0;
            tel_.wheelLoad[i] = 0.0;
            wheelDown_[i] = false;
        }
    }
    publish();

    // Instruments and flight events.
    const bool airborne = airTime_ >= 0.25;
    tel_.onGround = !airborne;
    wheelKinematics(x_, pos, vel);
    double agl = 1e9;
    for (int i = 0; i < 3; ++i) {
        const double h = f.contact && height < 4.0
                             ? dot(f.ground[i].n, pos[i] - f.ground[i].p0) - f.ground[i].rough
                             : -pos[i].z - ground;
        agl = std::fmin(agl, h);
    }
    tel_.agl = agl;
    tel_.tas = tas;
    // Low-passed inertial airspeed rate (gusts excluded: the pilot feels the path, not the air).
    const double vRate = tas > 3.0 ? dot(x_.vH - v0, x_.qw.rotate(vAirW)) / (tas * dt) : 0.0;
    tasRate_ += (vRate - tasRate_) * (dt / (0.6 + dt));
    const double cas = rho > 0.0 ? casFromTas(tas, env.atm) : 0.0;
    tel_.ias += (cas - tel_.ias) * (dt / (kIasTau + dt));
    tel_.vs += (-x_.vH.z - tel_.vs) * (dt / (kVsTau + dt));
    tel_.gs = std::sqrt(sq(x_.vH.x) + sq(x_.vH.y));
    tel_.altitude = env.atm.p > 0.0 ? pressureAltitude(env.atm.p) : -x_.pH.z;
    tel_.alpha = tas > 1.0 ? std::atan2(vAirW.z, vAirW.x) : 0.0;
    tel_.beta = tas > 1.0 ? std::asin(clamp(vAirW.y / tas, -1.0, 1.0)) : 0.0;
    const double qS = 0.5 * rho * tas * tas * spec_.wing.area;
    tel_.cl = qS > 1.0 ? (std::sin(tel_.alpha) * wo.F.x - std::cos(tel_.alpha) * wo.F.z) / qS : 0.0;
    // Load factor from the hang-point acceleration (includes ground reaction).
    const Vec3 spec = (x_.vH - v0) / dt - Vec3{0.0, 0.0, g_};
    tel_.nz = dot(spec, x_.qw.rotate({0, 0, -1})) / kG0;
    tel_.thrust = f.thrust.x;
    tel_.stallFraction = wo.stalled;
    tel_.barForcePitch = f.holdPitch ? -ps.servoPitch(x_.pr, x_.prd, f.prTarget) / ps.barLever : 0.0;
    tel_.barForceRoll = f.holdRoll ? ps.servoRoll(x_.rr, x_.rrd, f.rrTarget) / ps.barLever : 0.0;

    const bool flying = airborne && tas > 3.0 && rho > 0.0;
    const double aStall = wing_.alphaStallPos();
    tel_.stallWarning = flying && tel_.alpha > aStall - 11.0 * kDeg;
    if (flying) {
        if (tel_.alpha > aStall - 8.0 * kDeg || tel_.alpha < spec_.wing.alphaStallNeg) raise(kEvStall);
        if (tel_.ias > spec_.vne) raise(kEvVne);
        // Gratton & Newman (2003): a fast nose-down rotation with the wing unloaded precedes a tumble.
        if (x_.ww.y < -35.0 * kDeg && tel_.nz < 0.6) raise(kEvTumbleRisk);
        if (tel_.nz > spec_.nzLimitPos || tel_.nz < spec_.nzLimitNeg) raise(kEvOverstress);
        if (tel_.nz > spec_.nzUltimate) crash(kEvOverstress);
    }
}

double Aircraft::totalEnergy() const {
    const Quat qrel = Quat::fromAxisAngle({0, 1, 0}, x_.pr) * Quat::fromAxisAngle({1, 0, 0}, x_.rr);
    const Quat qc = x_.qw * qrel;
    const Vec3 wc = x_.ww + Vec3{0.0, x_.prd, 0.0} + Vec3{std::cos(x_.pr), 0.0, -std::sin(x_.pr)} * x_.rrd;
    const Vec3 rw = x_.qw.rotate(spec_.wingBody.cg), rc = qc.rotate(spec_.carriage.cg);
    const Vec3 vw = x_.vH + cross(x_.qw.rotate(x_.ww), rw), vc = x_.vH + cross(x_.qw.rotate(wc), rc);
    const Vec3 Ww = x_.ww, Wc = qrel.rotateInv(wc);
    const Vec3 Iw = spec_.wingBody.inertia, Ic = spec_.carriage.inertia;
    const double mw = spec_.wingBody.mass, mc = spec_.carriage.mass;
    const double ke = 0.5 * (mw * dot(vw, vw) + mc * dot(vc, vc) + Iw.x * Ww.x * Ww.x + Iw.y * Ww.y * Ww.y +
                             Iw.z * Ww.z * Ww.z + Ic.x * Wc.x * Wc.x + Ic.y * Wc.y * Wc.y + Ic.z * Wc.z * Wc.z);
    const double pe = -g_ * (mw * (x_.pH.z + rw.z) + mc * (x_.pH.z + rc.z));
    return ke + pe;
}

Vec3 Aircraft::linearMomentum() const {
    const Quat qc = x_.qw * Quat::fromAxisAngle({0, 1, 0}, x_.pr) * Quat::fromAxisAngle({1, 0, 0}, x_.rr);
    const Vec3 wc = x_.ww + Vec3{0.0, x_.prd, 0.0} + Vec3{std::cos(x_.pr), 0.0, -std::sin(x_.pr)} * x_.rrd;
    const Vec3 vw = x_.vH + cross(x_.qw.rotate(x_.ww), x_.qw.rotate(spec_.wingBody.cg));
    const Vec3 vc = x_.vH + cross(x_.qw.rotate(wc), qc.rotate(spec_.carriage.cg));
    return vw * spec_.wingBody.mass + vc * spec_.carriage.mass;
}

Vec3 Aircraft::angularMomentumCg() const {
    const Quat qrel = Quat::fromAxisAngle({0, 1, 0}, x_.pr) * Quat::fromAxisAngle({1, 0, 0}, x_.rr);
    const Quat qc = x_.qw * qrel;
    const Vec3 wc = x_.ww + Vec3{0.0, x_.prd, 0.0} + Vec3{std::cos(x_.pr), 0.0, -std::sin(x_.pr)} * x_.rrd;
    const Vec3 rw = x_.qw.rotate(spec_.wingBody.cg), rc = qc.rotate(spec_.carriage.cg);
    const Vec3 vw = x_.vH + cross(x_.qw.rotate(x_.ww), rw), vc = x_.vH + cross(x_.qw.rotate(wc), rc);
    const double mw = spec_.wingBody.mass, mc = spec_.carriage.mass;
    const Vec3 r = (rw * mw + rc * mc) / (mw + mc), v = (vw * mw + vc * mc) / (mw + mc);
    const Vec3 Ww = x_.ww, Wc = qrel.rotateInv(wc);
    const Vec3 Iw = spec_.wingBody.inertia, Ic = spec_.carriage.inertia;
    return cross(rw - r, (vw - v) * mw) + cross(rc - r, (vc - v) * mc) +
           x_.qw.rotate({Iw.x * Ww.x, Iw.y * Ww.y, Iw.z * Ww.z}) +
           qc.rotate({Ic.x * Wc.x + power_.output().angMomX, Ic.y * Wc.y, Ic.z * Wc.z});
}

}  // namespace trike
