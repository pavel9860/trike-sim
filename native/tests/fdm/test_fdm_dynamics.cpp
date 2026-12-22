// FDM dynamics: conservation laws of the two-body equations, determinism, gear rest, timing (docs/physics/fdm.md §8).
#include <chrono>
#include <cstring>

#include "doctest/doctest.h"
#include "fdm_util.h"

using namespace fdmtest;

namespace {
AircraftSpec conservativeSpec() {
    AircraftSpec s = quikGT450Loaded(EngineType::Rotax912UL, 360.0);
    s.pilot.jointDamping = 0.0;
    s.pilot.stopC = 0.0;
    s.pilot.pitchStopLo = -100.0;
    s.pilot.pitchStopHi = 100.0;
    s.pilot.rollStop = 100.0;
    return s;
}
EnvSample vacuum() {
    EnvSample e{};
    e.atm.rho = 0.0; e.atm.p = 0.0; e.atm.T = 216.65;
    return e;
}
void tumbleStart(Aircraft& a, FlatTerrain& t) {
    a.initInFlight(conservativeSpec(), {0, 0, -3000}, 0.3, 0.0, t, 7);
    Aircraft::X x = a.rawState();
    x.ww = {0.9, -0.6, 1.3};
    x.prd = 0.4; x.rrd = -0.35;
    x.vH = {20.0, -3.0, 5.0};
    a.setRawState(x);
}
}  // namespace

TEST_CASE("fdm: energy is conserved in vacuum with engine off (gravity on, free tumbling)") {
    FlatTerrain t(-1.0e6);
    Aircraft a;
    tumbleStart(a, t);
    ControlInput c{};
    c.handsOff = true; c.trim = 0.0; c.ignA = c.ignB = false;
    const double e0 = a.totalEnergy();
    double maxDrift = 0.0, keMax = 0.0;
    for (int k = 0; k < 60 * 240; ++k) {
        a.step(kDt, c, vacuum());
        maxDrift = std::fmax(maxDrift, std::fabs(a.totalEnergy() - e0));
        const Vec3 v = a.linearMomentum() / a.massTotal();
        keMax = std::fmax(keMax, 0.5 * a.massTotal() * dot(v, v));
    }
    const double rel = maxDrift / keMax;
    std::printf("[energy] 60 s vacuum tumble: max |dE| = %.3e J, KE scale %.3e J, relative %.2e\n", maxDrift, keMax, rel);
    CHECK(rel < 1e-6);
    CHECK_FALSE(a.telemetry().crashed);
}

TEST_CASE("fdm: linear and angular momentum are conserved in free tumbling (no gravity, no air)") {
    FlatTerrain t(-1.0e6);
    Aircraft a;
    tumbleStart(a, t);
    a.setGravity(0.0);
    ControlInput c{};
    c.handsOff = true; c.trim = 0.0; c.ignA = c.ignB = false;
    const Vec3 p0 = a.linearMomentum(), h0 = a.angularMomentumCg();
    const double e0 = a.totalEnergy();
    double dp = 0, dh = 0, de = 0, relMax = 0;
    for (int k = 0; k < 60 * 240; ++k) {
        a.step(kDt, c, vacuum());
        dp = std::fmax(dp, norm(a.linearMomentum() - p0));
        dh = std::fmax(dh, norm(a.angularMomentumCg() - h0));
        de = std::fmax(de, std::fabs(a.totalEnergy() - e0));
        relMax = std::fmax(relMax, std::fabs(a.state().wingPitchRel));
    }
    std::printf("[momentum] |p0|=%.1f max|dp|=%.2e ; |H0|=%.2f max|dH|=%.2e (rel %.2e) ; dE/E=%.2e ; max|pivot pitch|=%.1f deg\n",
                norm(p0), dp, norm(h0), dh, dh / norm(h0), de / e0, relMax / kDeg);
    CHECK(dp / norm(p0) < 1e-8);
    CHECK(dh / norm(h0) < 1e-6);
    CHECK(de / e0 < 1e-6);
    CHECK(relMax > 0.05);  // the pivot really articulates during the test
}

TEST_CASE("fdm: deterministic, bit-identical with turbulence and engine noise") {
    FlatTerrain t(0.0);
    EnvConfig cfg{};
    cfg.seed = 42; cfg.windSpeed10m = 6.0; cfg.windFromRad = 0.5; cfg.turbulenceScale = 1.0; cfg.wingspan = 9.3;
    Environment e1, e2;
    e1.init(cfg, t);
    e2.init(cfg, t);
    AircraftSpec s = quikGT450Loaded(EngineType::Rotax912UL, 400.0);
    Aircraft a, b;
    a.initInFlight(s, {0, 0, -400}, 0.2, 0.5, t, 99, 4800);
    b.initInFlight(s, {0, 0, -400}, 0.2, 0.5, t, 99, 4800);
    ControlInput c{};
    c.throttle = 0.7;
    for (int k = 0; k < 240 * 30; ++k) {
        c.barRoll = 0.3 * std::sin(k * 0.01);
        c.barPitch = 0.2 * std::sin(k * 0.007);
        a.step(kDt, c, e1);
        b.step(kDt, c, e2);
    }
    const Aircraft::X& xa = a.rawState();
    const Aircraft::X& xb = b.rawState();
    CHECK(std::memcmp(&xa, &xb, sizeof(Aircraft::X)) == 0);
    CHECK(std::memcmp(&a.telemetry().power.rpm, &b.telemetry().power.rpm, sizeof(double)) == 0);
    Aircraft d;
    Environment e3;
    cfg.seed = 43;
    e3.init(cfg, t);
    d.initInFlight(s, {0, 0, -400}, 0.2, 0.5, t, 99, 4800);
    for (int k = 0; k < 240 * 30; ++k) {
        c.barRoll = 0.3 * std::sin(k * 0.01);
        c.barPitch = 0.2 * std::sin(k * 0.007);
        d.step(kDt, c, e3);
    }
    CHECK(std::memcmp(&xa, &d.rawState(), sizeof(Aircraft::X)) != 0);
}

TEST_CASE("fdm: gear at rest settles without jitter or ground penetration") {
    for (double m : {270.0, 450.0}) {
        Sim s;
        s.a.init(quikGT450Loaded(EngineType::Rotax912UL, m), {10, 20, 0}, 0.7, s.terrain, 3);
        s.c.brake = 1.0; s.c.ignA = s.c.ignB = false;
        const Vec3 p0 = s.a.state().posNed;
        double vmax = 0, comp = 0, compMin = 1;
        for (int k = 0; k < 30 * 240; ++k) {
            s.step();
            vmax = std::fmax(vmax, norm(s.a.state().velNed));
            for (int i = 0; i < 3; ++i) comp = std::fmax(comp, s.a.telemetry().wheelLoad[i]);
        }
        const Vec3 p1 = s.a.state().posNed;
        double load = 0;
        for (int i = 0; i < 3; ++i) { load += s.a.telemetry().wheelLoad[i]; compMin = std::fmin(compMin, s.a.telemetry().wheelLoad[i]); }
        std::printf("[gear rest] m=%.0f: max |v| %.2e m/s, drift %.2e m, loads N/L/R = %.0f/%.0f/%.0f N (sum/W = %.4f)\n", m, vmax,
                    norm(p1 - p0), s.a.telemetry().wheelLoad[0], s.a.telemetry().wheelLoad[1], s.a.telemetry().wheelLoad[2],
                    load / (m * kG0));
        CHECK(vmax < 1e-3);
        CHECK(norm(p1 - p0) < 1e-3);
        CHECK(load / (m * kG0) == doctest::Approx(1.0).epsilon(0.01));
        CHECK(compMin > 0.0);
        CHECK(s.a.telemetry().onGround);
        CHECK(s.a.telemetry().eventsLatched == 0u);
        CHECK(s.a.telemetry().agl < 0.06);
    }
}

TEST_CASE("fdm: quaternion stays unit and timing per step (host)") {
    Sim s;
    s.a.initInFlight(quikGT450Loaded(EngineType::Rotax912UL, 400.0), {0, 0, -600}, 0.0, 0.5, s.terrain, 5, 4800);
    s.c.throttle = 0.7;
    const int n = 240 * 60;
    const auto t0 = std::chrono::steady_clock::now();
    for (int k = 0; k < n; ++k) {
        s.c.barRoll = 0.5 * std::sin(k * 0.003);
        s.step();
    }
    const auto t1 = std::chrono::steady_clock::now();
    const double us = std::chrono::duration<double, std::micro>(t1 - t0).count() / n;
    const Quat q = s.a.state().qWing;
    std::printf("[timing] %.2f us per 240 Hz step (RK4, 16 strips, gear, powerplant, pilot)\n", us);
    CHECK(std::fabs(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z - 1.0) < 1e-12);
    CHECK(us < 200.0);
}
