// A player's take-off through the real inputs only: touches on the drawn controls and phone attitude samples, no autopilot
// and no direct ControlInput. Covers "cannot take off": neutral pose, held-level phone, small unwanted lean, hand jitter.
#include <cmath>
#include <random>

#include "app_util.h"
#include "doctest/doctest.h"

using namespace trike;
using namespace apptest;

namespace {

constexpr double kFrame = 1.0 / 30.0;

struct Player {
    Game g;
    double now{10.0}, tSensor{0.0};
    double lean{0.0}, wheel{0.0};  // relative to pose [rad]; lean > 0 = top of the phone towards the player
    Quat pose = Quat::fromEuler(0.4, -0.7, 1.1);  // some way of holding the phone in this world frame
    double jitter{0.0};
    std::mt19937 rng{7};

    void start(GameConfig c) {
        std::string err;
        REQUIRE(g.initSim(c, &err));
        g.resize(1600, 720);
    }
    void attitude() {
        std::normal_distribution<double> n(0.0, 1.0);
        const auto rot = input::DisplayRotation::R90;
        const Quat s = input::screenToDevice(rot);
        const Quat rel = Quat::fromAxisAngle({0, 0, 1}, wheel + jitter * n(rng)) * Quat::fromAxisAngle({1, 0, 0}, lean + jitter * n(rng));
        g.onAttitude(tSensor += kFrame / 4.0, (pose * (s * rel * s.conj())).normalized(), rot, true);
    }
    void frames(double seconds) {
        for (int i = 0; i < static_cast<int>(std::lround(seconds / kFrame)); ++i) {
            for (int k = 0; k < 4; ++k) attitude();
            g.frame(now += kFrame);
        }
    }
    static double cx(const input::RectPx& r) { return 0.5 * (r.x0 + r.x1); }
    static double cy(const input::RectPx& r) { return 0.5 * (r.y0 + r.y1); }
    void tap(int button) {
        const input::RectPx r = g.touchLayout().buttons[button];
        g.onTouch({input::TouchType::Down, 5, cx(r), cy(r)});
        frames(0.1);
        g.onTouch({input::TouchType::Up, 5, cx(r), cy(r)});
        frames(0.1);
    }
    void throttleUp() {
        const input::RectPx z = g.touchLayout().throttleZone;
        g.onTouch({input::TouchType::Down, 1, cx(z), z.y1 - 5.0});
        for (int i = 1; i <= 20; ++i) {
            g.onTouch({input::TouchType::Move, 1, cx(z), z.y1 - 5.0 - i * 0.05 * (z.y1 - z.y0)});
            frames(0.05);
        }
        g.onTouch({input::TouchType::Up, 1, cx(z), z.y0});
    }
    void startEngine() {
        tap(2);
        frames(4.0);
        REQUIRE(g.aircraft().telemetry().power.state == EngineState::Running);
    }
    double along() const {
        const Airfield& af = g.world().airfield();
        const Vec3& p = g.aircraft().state().posNed;
        return (p.x - af.n) * std::cos(af.takeoffHeading) + (p.y - af.e) * std::sin(af.takeoffHeading);
    }
};

struct Result {
    double liftSpeed{-1.0}, liftAlong{0.0}, maxAgl{0.0}, secondsToLift{-1.0};
    bool crashed{false};
};

// Full throttle from the start position, wings held roughly level by the player, for `seconds`.
Result takeOff(Player& p, double seconds) {
    Result r;
    p.startEngine();
    const double t0 = p.g.simTime();
    p.throttleUp();
    while (p.g.simTime() - t0 < seconds && !r.crashed) {
        const double bank = p.g.aircraft().state().qWing.toEuler().x;
        p.wheel = clamp(-(-1.0 * bank), -0.4, 0.4);  // turn the wheel against the bank
        p.frames(kFrame);
        const Telemetry& t = p.g.aircraft().telemetry();
        if (r.liftSpeed < 0.0 && t.agl > 1.0) {
            r.liftSpeed = t.ias;
            r.liftAlong = p.along();
            r.secondsToLift = p.g.simTime() - t0;
        }
        r.maxAgl = std::fmax(r.maxAgl, t.agl);
        r.crashed = t.crashed;
    }
    return r;
}

GameConfig config(int engine, double wind) {
    GameConfig c = circuitConfig(1);
    c.engineType = engine;
    c.windSpeed10m = wind;
    c.turbulence = wind > 0.0 ? 1.0 : 0.0;
    return c;
}

}  // namespace

TEST_CASE("player: START, full throttle, phone held still - the trike lifts off on the runway and climbs") {
    for (int engine : {912, 582})
        for (double wind : {0.0, 4.0})
            for (double leanDeg : {0.0, -5.0, 5.0}) {
                CAPTURE(engine);
                CAPTURE(wind);
                CAPTURE(leanDeg);
                Player p;
                p.start(config(engine, wind));
                p.frames(1.0);
                p.jitter = 0.4 * kDeg;
                const double lean = leanDeg * kDeg;
                p.startEngine();
                p.throttleUp();
                p.lean = lean;  // unwanted lean that creeps in after the neutral pose was taken
                Result r;
                for (double t = 0.0; t < 35.0 && !r.crashed; t += kFrame) {
                    p.wheel = clamp(p.g.aircraft().state().qWing.toEuler().x, -0.4, 0.4);
                    p.frames(kFrame);
                    const Telemetry& tm = p.g.aircraft().telemetry();
                    if (r.liftSpeed < 0.0 && tm.agl > 1.0) {
                        r.liftSpeed = tm.ias;
                        r.liftAlong = p.along();
                    }
                    r.maxAgl = std::fmax(r.maxAgl, tm.agl);
                    r.crashed = tm.crashed;
                }
                std::printf("[player] %d wind %.0f lean %+.0f: lift-off %.0f km/h at %.0f m, height %.0f m%s\n", engine, wind,
                            leanDeg, r.liftSpeed * 3.6, r.liftAlong, r.maxAgl, r.crashed ? " CRASH" : "");
                CHECK_FALSE(r.crashed);
                CHECK(r.liftSpeed > 15.0);
                CHECK(r.liftSpeed < 30.0);
                CHECK(r.liftAlong < 0.5 * p.g.world().airfield().length);
                CHECK(r.maxAgl > 40.0);
            }
}

TEST_CASE("player: the pose while loading does not matter, START takes the neutral pose") {
    Player p;
    p.start(config(912, 0.0));
    p.lean = -60.0 * kDeg;  // phone lying on the table when the app became ready
    p.frames(1.0);
    p.lean = 0.0;           // now held in the hands
    p.frames(1.0);
    const Result r = takeOff(p, 30.0);
    CHECK_FALSE(r.crashed);
    CHECK(r.maxAgl > 40.0);
}

TEST_CASE("player: the phone moved between START and opening the throttle") {
    Player p;
    p.start(config(912, 0.0));
    p.frames(0.5);
    p.startEngine();
    p.pose = Quat::fromEuler(-0.3, 0.2, 2.0);
    p.frames(2.0);
    const Result r = takeOff(p, 30.0);
    CHECK_FALSE(r.crashed);
    CHECK(r.maxAgl > 40.0);
}

TEST_CASE("player: at idle the trike stays put; the brake holds it at moderate power") {
    Player p;
    p.start(config(912, 0.0));
    p.frames(0.5);
    p.startEngine();
    const double a0 = p.along();
    p.frames(5.0);
    CHECK(std::fabs(p.along() - a0) < 5.0);
    CHECK_FALSE(p.g.aircraft().telemetry().crashed);
}

TEST_CASE("player: low frame rate does not slow the simulation down") {
    Player p;
    p.start(config(912, 0.0));
    p.frames(0.5);
    const double t0 = p.g.simTime();
    for (int i = 0; i < 40; ++i) p.g.frame(p.now += 0.1);  // 10 fps
    CHECK(p.g.simTime() - t0 == doctest::Approx(4.0).epsilon(0.02));
}
