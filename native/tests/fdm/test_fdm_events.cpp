// Event detection (hard landing vs CAP 482 S474, crash, ditching, Vne, tumble risk) and wing-model unit checks.
#include "doctest/doctest.h"
#include "fdm_util.h"

using namespace fdmtest;

namespace {
// Level attitude, given sink rate, wheels ~0.15 m above the surface.
uint32_t dropTest(double sink, double* tdSink, const ITerrain* terrainOverride = nullptr) {
    Sim s;
    const ITerrain& ter = terrainOverride ? *terrainOverride : s.terrain;
    s.a.initInFlight(quikGT450Loaded(EngineType::Rotax912UL, 450.0), {0, 0, -4}, 0.0, 0.5, ter, 1, 0);
    Aircraft::X x = s.a.rawState();
    const double h = -std::fmax(ter.height(0, 0), ter.waterLevel());  // surface z (NED)
    x.qw = Quat::fromEuler(0.0, 3.0 * kDeg, 0.0);
    x.pr = s.a.barNeutralPitch() + 0.0;
    x.vH = {15.0, 0.0, sink};
    x.ww = {};
    x.prd = x.rrd = 0;
    x.pH = {0.0, 0.0, h - (s.a.spec().gear.leg[1].r.z + 0.15)};
    s.a.setRawState(x);
    s.c.ignA = s.c.ignB = false;
    s.a.clearEvents();
    for (int k = 0; k < 240 * 2; ++k) {
        EnvSample e = stillAir(1.0);
        s.a.step(kDt, s.c, e);
    }
    if (tdSink) *tdSink = s.a.telemetry().touchdownSink;
    return s.a.telemetry().eventsLatched;
}
}  // namespace

TEST_CASE("fdm events: touchdown, hard landing and crash thresholds (CAP 482 S474 limit descent velocity)") {
    const double vl = 0.9 * std::pow(450.0 / 13.0, 0.25);  // 2.18 m/s
    double sA, sB, sC;
    const uint32_t a = dropTest(1.0, &sA), b = dropTest(vl + 0.4, &sB), c = dropTest(1.6 * vl, &sC);
    std::printf("[events] limit sink %.2f m/s: soft %.2f -> %x, hard %.2f -> %x, crash %.2f -> %x\n", vl, sA, a, sB, b, sC, c);
    CHECK((a & kEvTouchdown) != 0);
    CHECK((a & (kEvHardLanding | kEvCrash)) == 0);
    CHECK((b & kEvHardLanding) != 0);
    CHECK((b & kEvCrash) == 0);
    CHECK((c & kEvCrash) != 0);
}

namespace {
struct Sea final : ITerrain {  // sea bed 3 m below a sea-level water surface
    double height(double, double) const override { return -3.0; }
    TerrainSample sample(double, double) const override {
        TerrainSample t;
        t.h = -3.0;
        t.surface = Surface::Water;
        return t;
    }
};
}  // namespace

TEST_CASE("fdm events: landing on water ditches (water level and water surface type)") {
    Sea sea;
    double s;
    const uint32_t ev = dropTest(1.0, &s, &sea);
    CHECK((ev & kEvDitch) != 0);
    CHECK((ev & kEvCrash) != 0);
    FlatTerrain lake(0.0, Surface::Water);
    const uint32_t ev2 = dropTest(1.0, &s, &lake);
    CHECK((ev2 & kEvDitch) != 0);
}

TEST_CASE("fdm events: Vne exceedance in a full-power dive, and crash freezes the state") {
    Sim s;
    s.a.initInFlight(quikGT450Loaded(EngineType::Rotax912UL, 360.0), {0, 0, -1500}, 0.0, 0.0, s.terrain, 2, 5500);
    s.c.trim = 0.0;
    s.c.throttle = 1.0;
    s.c.barPitch = -1.0;  // bar pulled fully in
    s.usePilot = true;
    s.pilot.holdIas = false;
    double vmax = 0;
    for (int k = 0; k < 240 * 40; ++k) {
        s.step();
        vmax = std::fmax(vmax, s.a.telemetry().ias);
    }
    std::printf("[events] bar in, full power, level entry: max IAS %.1f mph (OM max cruise 95 mph), Vne event %s\n", vmax / kMph,
                (s.a.telemetry().eventsLatched & kEvVne) ? "yes" : "no");
    // Steep dive: pitch the whole aircraft 25 deg nose down at 100 mph.
    Sim d;
    d.a.initInFlight(quikGT450Loaded(EngineType::Rotax912UL, 360.0), {0, 0, -1500}, 0.0, 0.0, d.terrain, 2, 5500);
    Aircraft::X x = d.a.rawState();
    const double th = -25.0 * kDeg, v = 100.0 * kMph;
    x.qw = Quat::fromEuler(0.0, th + 4.0 * kDeg, 0.0);
    x.vH = {v * std::cos(th), 0.0, -v * std::sin(th)};
    d.a.setRawState(x);
    d.c.trim = 0.0;
    d.c.throttle = 1.0;
    d.c.barPitch = -1.0;
    d.a.clearEvents();
    for (int k = 0; k < 240 * 10; ++k) d.step();
    CHECK((d.a.telemetry().eventsLatched & kEvVne) != 0);
    // crash freezes
    FlatTerrain ground(0.0);
    Sim g;
    g.a.initInFlight(quikGT450Loaded(EngineType::Rotax912UL, 360.0), {0, 0, -2}, 0.0, 0.5, g.terrain, 2, 0);
    Aircraft::X y = g.a.rawState();
    y.vH = {20.0, 0.0, 8.0};
    g.a.setRawState(y);
    g.c.ignA = g.c.ignB = false;
    for (int k = 0; k < 240; ++k) g.step();
    REQUIRE(g.a.telemetry().crashed);
    const Vec3 p0 = g.a.state().posNed;
    g.run(1.0);
    CHECK(g.a.state().posNed.x == p0.x);
}

TEST_CASE("fdm events: tumble risk (pitch-down rate at low load factor)") {
    // Gratton & Newman (2003): tumble entry follows a nose-down pitch rate with the wing unloaded.
    Sim s;
    s.a.initInFlight(quikGT450Loaded(EngineType::Rotax912UL, 360.0), {0, 0, -1500}, 0.0, 0.5, s.terrain, 4, 0);
    Aircraft::X x = s.a.rawState();
    x.qw = Quat::fromEuler(0.0, 60.0 * kDeg, 0.0);  // whip-stall: nose high, slow
    x.vH = {8.0, 0.0, 0.0};
    s.a.setRawState(x);
    s.c.ignA = s.c.ignB = false;
    s.c.handsOff = true;
    s.a.clearEvents();
    double qmin = 0;
    for (int k = 0; k < 240 * 6; ++k) { s.step(); qmin = std::fmin(qmin, s.a.state().omegaWing.y); }
    std::printf("[events] whip-stall: min wing pitch rate %.0f deg/s, events %x\n", qmin / kDeg, s.a.telemetry().eventsLatched);
    CHECK((s.a.telemetry().eventsLatched & kEvTumbleRisk) != 0);
    CHECK((s.a.telemetry().eventsLatched & kEvStall) != 0);
}

TEST_CASE("fdm wing: section polar continuous over 360 deg, ground effect limits, DATCOM slope") {
    WingSpec w;
    WingModel m;
    m.init(w);
    double cl0, cd0, cm0;
    m.section(-kPi, m.liftSlope3D(), 1.0, cl0, cd0, cm0);
    double maxJump = 0;
    for (int i = -3600; i <= 3600; ++i) {
        const double a = i * 0.05 * kDeg;
        double cl, cd, cm;
        m.section(a, m.liftSlope3D(), 1.0, cl, cd, cm);
        if (i > -3600) maxJump = std::fmax(maxJump, std::fmax(std::fabs(cl - cl0), std::fmax(std::fabs(cd - cd0), std::fabs(cm - cm0))));
        cl0 = cl; cd0 = cd; cm0 = cm;
        CHECK(cd > 0.0);
    }
    std::printf("[wing] max coefficient jump per 0.05 deg over +-180 deg: %.4f, 3D slope %.3f /rad\n", maxJump, m.liftSlope3D());
    CHECK(maxJump < 0.02);
    CHECK(WingModel::groundEffectPhi(10.0) == doctest::Approx(1.0).epsilon(0.001));
    CHECK(WingModel::groundEffectPhi(0.05) < 0.5);
    // DATCOM 4.1.3.2: A = 6, sweep 0, kappa 1 -> 2 pi 6 / (2 + sqrt(36 + 4)) = 4.53 /rad
    CHECK(WingModel::helmboldSlope(6.0, 0.0, 1.0) == doctest::Approx(4.53).epsilon(0.005));
    // symmetric flight gives no side force / roll / yaw
    WingOut o;
    m.eval({25.0, 0.0, 3.0}, {}, 1.225, 1e4, o);
    CHECK(std::fabs(o.F.y) < 1e-9);
    CHECK(std::fabs(o.M.x) < 1e-9);
    CHECK(std::fabs(o.M.z) < 1e-9);
}
