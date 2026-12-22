// Take-off / landing performance at MTOW on short dry grass (GT450 OM 3.8) and crosswind landing roll (OM 4.1).
#include "doctest/doctest.h"
#include "fdm_util.h"

using namespace fdmtest;

namespace {
void startEngine(Aircraft& a, double rpm) {
    const AtmosphereState at = isa(0.0);
    a.powerplant().startRunningWarm(rpm, AirData{at.rho, at.T, at.p});
}

struct LandingResult {
    double from15{-1}, roll{-1}, tdIas{0}, tdSink{0}, maxDev{0}, maxHdg{0};
    bool crashed{false}, stopped{false};
};

// Idle glide approach on the extended centreline (y = 0) at vApp, flare by sink-rate law below 3 m, full brakes and
// nosewheel steering on the runway heading after touchdown. crossKt: wind from the left (towards +E).
LandingResult land(double vAppMph, double crossKt) {
    AircraftSpec sp = quikGT450Loaded(EngineType::Rotax912UL, 450.0);
    sp.gear.leg[1].braked = sp.gear.leg[2].braked = true;  // OM 3.8 912 figures: two main-wheel brakes
    Sim s;
    s.a.initInFlight(sp, {-700, 0, -50}, 0.0, 0.5, s.terrain, 7, 2000);
    s.usePilot = true;
    s.pilot.iasTarget = vAppMph * kMph;
    LandingResult r;
    double x15 = 0, xTd = 0, yTd = 0;
    bool got15 = false;
    int phase = 0;
    for (int k = 0; k < 240 * 150; ++k) {
        const Telemetry& t = s.a.telemetry();
        const AircraftState& st = s.a.state();
        EnvSample e = stillAir(-st.posNed.z);
        e.windNed = {0.0, crossKt * kKt, 0.0};
        if (phase == 0) {  // track the centreline with bank
            s.pilot.bankTarget = clamp(-0.01 * st.posNed.y - 0.08 * st.velNed.y, -0.25, 0.25);
            if (t.agl < 3.0) phase = 1;
        }
        if (phase == 1) {
            s.pilot.holdIas = false;
            const double vsd = -(0.3 + 0.4 * t.agl);
            s.c.barPitch = clamp(barForIas(s.a, t.ias, -st.posNed.z) + 0.4 * (vsd - t.vs), -1.0, 1.0);
            s.pilot.bankTarget = 0.0;
            if (t.events & kEvTouchdown) {
                phase = 2;
                xTd = st.posNed.x;
                yTd = st.posNed.y;
                r.tdIas = t.ias;
                r.tdSink = t.touchdownSink;
            }
        }
        if (phase == 2) {
            s.usePilot = false;
            s.c.barPitch = 0.0;
            s.c.barRoll = clamp(2.0 * wingRoll(s.a), -1.0, 1.0);
            s.c.brake = 1.0;
            const double hdg = st.q_nb.toEuler().z;
            s.c.steer = clamp(-2.0 * hdg - 0.5 * st.omegaBody.z, -1.0, 1.0);
            r.maxDev = std::fmax(r.maxDev, std::fabs(st.posNed.y - yTd));
            r.maxHdg = std::fmax(r.maxHdg, std::fabs(hdg));
        }
        if (s.usePilot) s.pilot.apply(s.a, s.c, kDt);
        s.a.step(kDt, s.c, e);
        if (!got15 && s.a.telemetry().agl < 15.0) { got15 = true; x15 = s.a.state().posNed.x; }
        if (s.a.telemetry().crashed) { r.crashed = true; break; }
        if (phase == 2 && s.a.telemetry().gs < 0.2) {
            r.stopped = true;
            r.from15 = s.a.state().posNed.x - x15;
            r.roll = s.a.state().posNed.x - xTd;
            break;
        }
    }
    return r;
}
}  // namespace

TEST_CASE("fdm (g): take-off distance to 15 m at MTOW, short dry grass, ISA SL") {
    // OM 3.8: 281 m to 15 m incl. a 1.3 safety factor -> 216 m measured. Technique: full power, bar neutral to 40 mph
    // (OM 2.12 take-off trim ~65 mph, rotate, lift off in ground effect), then accelerate to the 60 mph climb.
    Sim s;
    s.a.init(quikGT450Loaded(EngineType::Rotax912UL, 450.0), {0, 0, 0}, 0.0, s.terrain, 5);
    startEngine(s.a, 1800);
    s.c.trim = 0.5;
    s.c.throttle = 1.0;
    int phase = 0;
    double xLo = -1, x15 = -1, vLo = 0;
    for (int k = 0; k < 240 * 60 && x15 < 0; ++k) {
        const Telemetry& t = s.a.telemetry();
        if (phase == 0 && t.ias > 40.0 * kMph) phase = 1;
        if (phase == 1) {
            s.c.barPitch = 0.9;
            if (!t.onGround && t.agl > 0.3) {
                phase = 2;
                s.usePilot = true;
                s.pilot.iasTarget = t.ias;
            }
        }
        if (phase == 2) s.pilot.iasTarget = std::fmin(60.0 * kMph, s.pilot.iasTarget + 1.5 * kMph * kDt);
        s.step();
        if (xLo < 0 && (s.a.telemetry().events & kEvLiftoff)) { xLo = s.a.state().posNed.x; vLo = s.a.telemetry().ias; }
        if (s.a.telemetry().agl > 15.0) x15 = s.a.state().posNed.x;
        REQUIRE_FALSE(s.a.telemetry().crashed);
    }
    std::printf("[takeoff] ground roll %.0f m (lift-off %.1f mph), to 15 m %.0f m (POH 216 m unfactored)\n", xLo, vLo / kMph, x15);
    CHECK(x15 == doctest::Approx(216.0).epsilon(0.20));
}

TEST_CASE("fdm (g): landing distance from 15 m at MTOW, short dry grass") {
    // OM 3.8: 224 m from 15 m (two main-wheel brakes). OM 2.12 approach trim 55 mph solo / 60 mph dual.
    const LandingResult a = land(55.0, 0.0);
    const LandingResult b = land(60.0, 0.0);
    std::printf("[landing] 55 mph approach: from 15 m %.0f m, ground roll %.0f m, touchdown %.1f mph sink %.2f m/s\n", a.from15,
                a.roll, a.tdIas / kMph, a.tdSink);
    std::printf("[landing] 60 mph approach: from 15 m %.0f m, ground roll %.0f m, touchdown %.1f mph (POH 224 m)\n", b.from15,
                b.roll, b.tdIas / kMph);
    REQUIRE(a.stopped);
    REQUIRE(b.stopped);
    CHECK(a.from15 == doctest::Approx(224.0).epsilon(0.20));
    CHECK(b.from15 == doctest::Approx(224.0).epsilon(0.30));
}

TEST_CASE("fdm (k): 10 kt crosswind landing roll stays bounded") {
    // OM 4.1: max demonstrated crosswind 10 kt. Touchdown crabbed, rollout with nosewheel steering and brakes.
    const LandingResult r = land(55.0, 10.0);
    std::printf("[crosswind] 10 kt: stopped %d, roll %.0f m, lateral deviation %.1f m, max heading error %.1f deg, sink %.2f\n",
                r.stopped, r.roll, r.maxDev, r.maxHdg / kDeg, r.tdSink);
    CHECK_FALSE(r.crashed);
    CHECK(r.stopped);
    CHECK(r.maxDev < 10.0);
    CHECK(r.maxHdg < 25.0 * kDeg);
}
