// Item 10 (b) determinism over 10 simulated minutes and (c) record/replay round trip of the binary input log.
#include <cstdio>
#include <cstring>

#include "app_util.h"
#include "doctest/doctest.h"

using namespace trike;
using namespace apptest;

namespace {

// Cruise source: the autopilot's cruise mode with the bank reversed every 90 s, so the 10-minute flight keeps
// changing attitude, power and turbulence exposure.
struct WeavingCruise final : app::IControlSource {
    host::CircuitAutopilot ap{host::CircuitAutopilot::kCruise};
    void control(const Aircraft& a, const World& w, uint64_t step, ControlInput* io) override {
        const double t = static_cast<double>(step) / 240.0;
        ap.setCruise((static_cast<int>(t / 90.0) % 2 == 0 ? 15.0 : -15.0) * kDeg);
        ap.control(a, w, step, io);
    }
};

bool sameState(const Game& ga, const Game& gb) {
    const Aircraft& a = ga.aircraft();
    const Aircraft& b = gb.aircraft();
    return std::memcmp(&a.state(), &b.state(), sizeof(AircraftState)) == 0 &&
           a.telemetry().power.rpm == b.telemetry().power.rpm &&
           a.telemetry().eventsLatched == b.telemetry().eventsLatched;
}

void printState(const char* tag, const Game& g) {
    const AircraftState& s = g.aircraft().state();
    std::printf("[replay] %-7s step %llu pos %.9f %.9f %.9f vel %.9f %.9f %.9f q %.12f\n", tag,
                static_cast<unsigned long long>(g.simStep()), s.posNed.x, s.posNed.y, s.posNed.z, s.velNed.x,
                s.velNed.y, s.velNed.z, s.q_nb.w);
}

bool replayInto(Game& g, const std::string& log, uint64_t steps) {
    GameConfig cfg;
    std::string err;
    if (!Game::replayConfig(log, &cfg, &err)) return false;
    cfg.dataDir = dataDir();
    if (!g.initSim(cfg, &err) || !g.startReplay(log, &err)) {
        std::printf("replay failed: %s\n", err.c_str());
        return false;
    }
    g.runSteps(static_cast<int>(steps));
    return true;
}

}  // namespace

TEST_CASE("app: 10 simulated minutes are bit-identical for the same seed and input log") {
    const std::string log = dataDir() + "/determinism.trklog";
    const uint64_t steps = 600ull * 240ull;
    Game live;
    GameConfig cfg = circuitConfig(7);
    cfg.startInAir = true;
    cfg.turbulence = 1.0;
    std::string err;
    REQUIRE(live.initSim(cfg, &err));
    REQUIRE(live.startRecording(log));
    WeavingCruise src;
    live.setControlSource(&src);
    live.runSteps(static_cast<int>(steps));
    live.stopRecording();
    live.setControlSource(nullptr);
    CHECK_FALSE(live.aircraft().telemetry().crashed);
    CHECK(live.aircraft().telemetry().agl > 50.0);  // still flying after 10 minutes

    Game a, b;
    REQUIRE(replayInto(a, log, steps));
    REQUIRE(replayInto(b, log, steps));
    printState("live", live);
    printState("replayA", a);
    printState("replayB", b);
    CHECK(a.simStep() == steps);
    CHECK(sameState(a, b));
    CHECK(sameState(live, a));
    CHECK(a.replayFinished());
    FILE* f = std::fopen(log.c_str(), "rb");
    REQUIRE(f);
    std::fseek(f, 0, SEEK_END);
    const long bytes = std::ftell(f);
    std::fclose(f);
    std::printf("[replay] 10 min log: %ld bytes (%.1f bytes/s)\n", bytes, static_cast<double>(bytes) / 600.0);
}

TEST_CASE("app: record/replay round trip through a ground circuit with a mid-run reset") {
    const std::string log = dataDir() + "/roundtrip.trklog";
    Game live;
    std::string err;
    REQUIRE(live.initSim(circuitConfig(3), &err));
    REQUIRE(live.startRecording(log));
    host::CircuitAutopilot ap;
    live.setControlSource(&ap);
    live.runSteps(240 * 70);   // start-up, take-off roll and climb-out
    live.requestReset();       // back to the runway (reset event in the log)
    ap.restart();
    live.runSteps(240 * 40);   // second start and take-off roll
    const uint64_t steps = live.simStep();
    live.stopRecording();
    live.setControlSource(nullptr);
    CHECK((live.eventsLatched() & kEvLiftoff) != 0);

    Game rep;
    REQUIRE(replayInto(rep, log, steps));
    printState("live", live);
    printState("replay", rep);
    CHECK(rep.simStep() == steps);
    CHECK(sameState(live, rep));
    CHECK(rep.replayFinished());

    // Header round trip.
    GameConfig c;
    REQUIRE(Game::replayConfig(log, &c, &err));
    CHECK(c.seed == 3);
    CHECK(c.engineType == 912);
    CHECK(c.windFromDeg == doctest::Approx(270.0));
    // A corrupt file is rejected.
    const std::string bad = dataDir() + "/bad.trklog";
    FILE* f = std::fopen(bad.c_str(), "wb");
    REQUIRE(f);
    std::fputs("not a log", f);
    std::fclose(f);
    CHECK_FALSE(Game::replayConfig(bad, &c, &err));
}
