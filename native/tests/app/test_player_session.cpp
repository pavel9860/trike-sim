// Whole sessions through the public input functions: restart after a crash, app switches, quick taps, random input.
#include <cmath>
#include <random>

#include "app_util.h"
#include "doctest/doctest.h"

using namespace trike;
using namespace apptest;

namespace {
struct Session {
    Game g;
    double now{5.0}, ts{0.0};
    Quat q{};
    explicit Session(bool air = false) {
        GameConfig c = circuitConfig(1);
        c.startInAir = air;
        std::string err;
        REQUIRE(g.initSim(c, &err));
        g.resize(1600, 720);
    }
    void run(double s, double dt = 1.0 / 30.0) {
        for (double t = 0.0; t < s; t += dt) {
            g.onAttitude(ts += dt, q, input::DisplayRotation::R90, true);
            g.frame(now += dt);
        }
    }
    void touch(input::TouchType type, int id, const input::RectPx& r, double fy = 0.5) {
        g.onTouch({type, id, 0.5 * (r.x0 + r.x1), r.y0 + fy * (r.y1 - r.y0)});
    }
    void tap(int b) {
        touch(input::TouchType::Down, 9, g.touchLayout().buttons[b]);
        touch(input::TouchType::Up, 9, g.touchLayout().buttons[b]);
    }
    const Telemetry& t() const { return g.aircraft().telemetry(); }
    bool sane() const {
        const AircraftState& s = g.aircraft().state();
        return std::isfinite(norm(s.posNed)) && std::isfinite(norm(s.velNed)) && std::isfinite(s.q_nb.w) && std::isfinite(t().ias);
    }
};
}  // namespace

TEST_CASE("session: two taps within one slow frame both count") {
    Session s;
    s.run(0.2);
    REQUIRE(s.g.cameraMode() == Game::CameraMode::Cockpit);
    s.tap(5);
    s.tap(5);
    s.run(0.1);
    CHECK(s.g.cameraMode() == Game::CameraMode::Orbit);
    s.tap(5);
    s.run(0.1);
    CHECK(s.g.cameraMode() == Game::CameraMode::Cockpit);
}

TEST_CASE("session: after a crash a tap restarts the flight with fresh aircraft state") {
    Session s(true);
    s.run(0.5);
    // Wheel hard over and bar fully in, held until the ground stops it.
    s.q = Quat::fromAxisAngle({0, 1, 0}, 35.0 * kDeg) * Quat::fromAxisAngle({0, 0, 1}, 60.0 * kDeg);
    for (int i = 0; i < 300 && !s.t().crashed; ++i) s.run(1.0);
    REQUIRE(s.t().crashed);
    s.touch(input::TouchType::Down, 2, s.g.touchLayout().lookZone);  // too early: the player is still flailing
    s.touch(input::TouchType::Up, 2, s.g.touchLayout().lookZone);
    s.run(0.1);
    CHECK(s.t().crashed);
    s.run(1.5);
    s.touch(input::TouchType::Down, 2, s.g.touchLayout().lookZone);
    s.touch(input::TouchType::Up, 2, s.g.touchLayout().lookZone);
    s.run(0.5);
    CHECK_FALSE(s.t().crashed);
    CHECK(s.t().agl > 200.0);
}

TEST_CASE("session: switching away with fingers down releases brake and buttons, the flight goes on afterwards") {
    Session s;
    s.run(0.3);
    s.touch(input::TouchType::Down, 1, s.g.touchLayout().brakeZone);
    s.run(0.2);
    s.g.onPause();
    const uint64_t step = s.g.simStep();
    s.now += 600.0;
    s.run(0.3);
    CHECK(s.g.simStep() == step);
    s.g.onResume();
    s.tap(2);  // START
    s.run(5.0);
    CHECK(s.t().power.state == EngineState::Running);
    const input::RectPx z = s.g.touchLayout().throttleZone;
    s.touch(input::TouchType::Down, 1, z, 0.95);
    s.touch(input::TouchType::Move, 1, z, -0.2);
    s.touch(input::TouchType::Up, 1, z, 0.0);
    s.run(6.0);
    CHECK(s.t().ias > 8.0);  // rolls: the brake is not stuck
}

TEST_CASE("session: random touches, taps, attitudes, pauses and frame times never break the state") {
    for (unsigned seed : {1u, 2u, 3u}) {
        CAPTURE(seed);
        std::mt19937 r(seed);
        std::uniform_real_distribution<double> u(0.0, 1.0);
        Session s(seed == 2);
        for (int i = 0; i < 3000; ++i) {
            const double k = u(r);
            const auto type = static_cast<input::TouchType>(static_cast<int>(u(r) * 3.99));
            if (k < 0.4) s.g.onTouch({type, static_cast<int>(u(r) * 6), u(r) * 1700.0 - 50.0, u(r) * 800.0 - 40.0});
            else if (k < 0.41) s.g.onPause();
            else if (k < 0.45) s.g.onResume();
            else if (k < 0.455) s.g.onBack();
            if (u(r) < 0.05) s.q = Quat::fromEuler(u(r) * 6.0 - 3.0, u(r) * 3.0 - 1.5, u(r) * 6.0 - 3.0);
            s.run(0.0001, u(r) < 0.02 ? 0.4 : 1.0 / 60.0 + 0.05 * u(r));
            REQUIRE(s.sane());
        }
    }
}

TEST_CASE("session: hands-steady cruise after an air start stays under control for two minutes") {
    Session s(true);
    for (int i = 0; i < 120 * 30; ++i) {
        const double bank = s.g.aircraft().state().qWing.toEuler().x;
        s.q = Quat::fromAxisAngle({0, 0, 1}, clamp(bank, -0.4, 0.4));
        s.run(0.0001);
        REQUIRE_FALSE(s.t().crashed);
        REQUIRE(std::fabs(bank) < 60.0 * kDeg);
    }
    CHECK(s.t().ias > 18.0);
    CHECK(s.t().ias < 45.0);
}
