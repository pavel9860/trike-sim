// Full-flight integration (work item 10): scripted circuit through the Game loop, flight-envelope and landing checks.
#include "app_util.h"
#include "doctest/doctest.h"

using namespace apptest;

TEST_CASE("app (a): full circuit on autopilot - take-off, 1000 ft, 360 turn, landing on the home runway") {
    Game g;
    std::string err;
    REQUIRE_MESSAGE(g.initSim(circuitConfig(), &err), err);
    host::CircuitAutopilot ap;
    const CircuitResult r = flyCircuit(g, ap, 900.0, true);
    const uint32_t bad = kEvCrash | kEvVne | kEvOverstress | kEvHardLanding | kEvDitch | kEvPropStrike | kEvWingStrike;
    std::printf("[circuit] %s in %.0f s: max IAS %.1f mph, nz %.2f..%.2f, max height %.0f m, min AGL (climb..base) %.0f m\n",
                r.completed ? "completed" : "NOT completed", r.seconds, r.maxIas / host::CircuitAutopilot::kMph, r.minNz,
                r.maxNz, r.maxHeight, r.minAglAirborne);
    std::printf("[circuit] touchdown along %.0f m cross %.1f m sink %.2f m/s, stopped along %.0f m cross %.1f m, events 0x%x\n",
                r.tdAlong, r.tdCross, r.tdSink, r.stopAlong, r.stopCross, r.events);
    CHECK(r.completed);
    CHECK_FALSE(r.crashed);
    CHECK((r.events & bad) == 0u);
    CHECK(r.landedOnRunway);
    CHECK(r.maxHeight >= host::CircuitAutopilot::kPatternH);
    CHECK(r.maxIas < 110.0 * host::CircuitAutopilot::kMph);  // Vne (GT450 OM 4.1)
    CHECK(r.maxNz < 4.0);                                     // OM 3.8 limit load +4
    CHECK(r.minNz > 0.0);                                     // OM 3.8 limit load -0
    CHECK(r.phaseStart[host::CircuitAutopilot::kTurn360] > 0.0);
    CHECK(r.phaseStart[host::CircuitAutopilot::kDownwind] > r.phaseStart[host::CircuitAutopilot::kTurn360] + 30.0);
}
