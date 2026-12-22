// Slow-flight and hands-off scenarios: bar pushed fully out, spiral with the bar neutral, engine-torque trim and the
// phugoid with the bar held.
#include <vector>

#include "doctest/doctest.h"
#include "fdm_util.h"

using namespace fdmtest;

TEST_CASE("bar held fully forward from slow flight mushes or nods, it does not tumble") {
    for (double mass : {300.0, 450.0})
        for (double trim : {0.0, 1.0})
            for (double thr : {0.0, 1.0})
                for (double turb : {0.0, 1.0}) {
                    CAPTURE(mass);
                    CAPTURE(trim);
                    CAPTURE(thr);
                    CAPTURE(turb);
                    FlatTerrain t(0);
                    EnvConfig cfg{};
                    cfg.seed = 3;
                    cfg.windSpeed10m = turb > 0 ? 4 : 0;
                    cfg.turbulenceScale = turb;
                    cfg.wStar = 0;
                    Environment env;
                    env.init(cfg, t);
                    Sim s;
                    s.a.initInFlight(quikGT450Loaded(EngineType::Rotax912UL, mass), {0, 0, -1500}, 0, trim, s.terrain,
                                     13, thr > 0 ? 4500 : 2000);
                    s.c.trim = trim;
                    s.c.throttle = thr;
                    double minTh = 0, maxTh = 0;
                    for (int k = 0; k < 240 * 120; ++k) {
                        if (k % 24 == 0)
                            s.c.barRoll = clamp(2 * wingRoll(s.a) + 0.6 * s.a.state().omegaWing.x, -1.0, 1.0);
                        s.c.barPitch = clamp((k * kDt - 10) / 25.0, 0.0, 1.0);
                        if (turb > 0) s.a.step(kDt, s.c, env);
                        else s.step();
                        const double th = wingPitch(s.a);
                        minTh = std::fmin(minTh, th);
                        maxTh = std::fmax(maxTh, th);
                        if (s.a.telemetry().crashed) break;
                    }
                    CHECK_FALSE(s.a.telemetry().crashed);
                    CHECK((s.a.telemetry().eventsLatched & kEvTumbleRisk) == 0);
                    CHECK(minTh > -45 * kDeg);
                    CHECK(maxTh < 56 * kDeg);  // 300 kg at full power zooms higher than the rest
                }
}

TEST_CASE("bar neutral in a shallow bank: the spiral is close to neutral") {
    for (double mph : {50.0, 55.0, 60.0})
        for (double bank : {-20.0, -10.0, 10.0, 20.0}) {
            CAPTURE(mph);
            CAPTURE(bank);
            Sim s;
            s.a.initInFlight(quikGT450Loaded(EngineType::Rotax912UL, 400), {0, 0, -1500}, 0, 0.5, s.terrain, 9, 4600);
            s.c.throttle = 0.55;
            s.usePilot = true;
            s.pilot.iasTarget = mph * kMph;
            s.pilot.bankTarget = bank * kDeg;
            s.run(25);
            s.pilot.holdBank = false;
            s.c.barRoll = 0;
            const double f0 = std::fabs(wingRoll(s.a));
            double worst = f0;
            for (int i = 0; i < 20; ++i) {
                s.run(1);
                worst = std::fmax(worst, std::fabs(wingRoll(s.a)));
            }
            CHECK(worst < 2 * f0);
        }
}

TEST_CASE("engine torque is trimmed out: no roll drift at cruise power") {
    for (double mass : {300.0, 400.0, 450.0})
        for (bool free : {false, true}) {
            CAPTURE(mass);
            CAPTURE(free);
            Sim s;
            s.a.initInFlight(quikGT450Loaded(EngineType::Rotax912UL, mass), {0, 0, -1500}, 0, 0.5, s.terrain, 9, 4600);
            s.c.throttle = 0.55;
            s.c.handsOffPitch = true;
            s.c.handsOff = free;
            double worst = 0;
            for (int i = 0; i < 30; ++i) {
                s.run(1);
                worst = std::fmax(worst, std::fabs(wingRoll(s.a)));
            }
            CHECK(worst < 5 * kDeg);
        }
}

TEST_CASE("phugoid stays damped with the bar held") {
    Sim s;
    s.a.initInFlight(quikGT450Loaded(EngineType::Rotax912UL, 360), {0, 0, -1500}, 0, 0.5, s.terrain, 9, 4500);
    s.c.throttle = 0.5;
    s.run(60);
    auto x = s.a.rawState();
    x.vH = x.vH * 1.1;
    s.a.setRawState(x);
    std::vector<double> peaks;
    double prev = 0, cur = 0;
    for (int k = 0; k < 240 * 90; ++k) {
        s.step();
        if (k % 240) continue;
        const double v = s.a.telemetry().tas;
        if (k > 480 && cur > prev && cur >= v) peaks.push_back(cur);
        prev = cur;
        cur = v;
    }
    double lo = 1e9, hi = 0;
    for (int k = 0; k < 240 * 30; ++k) {
        s.step();
        lo = std::fmin(lo, s.a.telemetry().tas);
        hi = std::fmax(hi, s.a.telemetry().tas);
    }
    CHECK(hi - lo < 0.4);  // the 10 percent speed upset has died out
}
