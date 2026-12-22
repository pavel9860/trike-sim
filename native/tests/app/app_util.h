// Shared helpers for the app integration tests: game configuration, a sim-only circuit flight with the scripted
// autopilot and an envelope/landing summary.
#pragma once
#include <cmath>
#include <cstdio>
#include <string>
#include <sys/stat.h>

#include "../../platform/host/autopilot.h"
#include "app/game.h"
#include "sim/fdm/aircraft.h"
#include "world/world.h"

namespace apptest {
using namespace trike;

inline std::string dataDir() {
    ::mkdir("/tmp/trike_app_data", 0755);
    return "/tmp/trike_app_data";
}

inline GameConfig circuitConfig(uint64_t seed = 1) {
    GameConfig c;
    c.seed = seed;
    c.dataDir = dataDir();
    c.windSpeed10m = 4.0;
    c.windFromDeg = 270.0;
    c.turbulence = 1.0;
    c.timeOfDayH = 14.0;
    return c;
}

struct CircuitResult {
    bool completed{false}, crashed{false}, landedOnRunway{false};
    uint32_t events{0};
    double maxIas{0}, maxNz{-9}, minNz{9}, maxHeight{0}, minAglAirborne{1e9};
    double tdAlong{0}, tdCross{0}, tdSink{0}, stopAlong{0}, stopCross{0};
    double seconds{0};
    int phaseAtEnd{0};
    double phaseStart[host::CircuitAutopilot::kPhaseCount]{};
};

// Flies the circuit in sim-only mode (fixed steps, no rendering) until stopped or maxSeconds.
inline CircuitResult flyCircuit(Game& g, host::CircuitAutopilot& ap, double maxSeconds, bool verbose = false) {
    CircuitResult r;
    for (double& p : r.phaseStart) p = -1.0;
    g.setControlSource(&ap);
    const int stepsPerSec = 240;
    int lastPhase = -1;
    const Airfield& af = g.world().airfield();
    for (int sec = 0; sec < static_cast<int>(maxSeconds) * 4; ++sec) {
        for (int k = 0; k < stepsPerSec / 4; ++k) {
            g.runSteps(1);
            const Telemetry& t = g.aircraft().telemetry();
            if (!t.onGround) {
                r.maxIas = std::fmax(r.maxIas, t.ias);
                r.maxNz = std::fmax(r.maxNz, t.nz);
                r.minNz = std::fmin(r.minNz, t.nz);
                if (ap.phase() >= host::CircuitAutopilot::kTurn360 && ap.phase() <= host::CircuitAutopilot::kBase)
                    r.minAglAirborne = std::fmin(r.minAglAirborne, t.agl);
            }
            r.maxHeight = std::fmax(r.maxHeight, ap.heightAboveField());
        }
        const Telemetry& t = g.aircraft().telemetry();
        if (ap.phase() != lastPhase) {
            lastPhase = ap.phase();
            r.phaseStart[lastPhase] = g.simTime();
            if (verbose)
                std::printf("[circuit] t=%6.1f s phase %-9s along %7.0f cross %6.0f h %6.1f ias %5.1f mph\n", g.simTime(),
                            host::CircuitAutopilot::phaseName(lastPhase), ap.alongRunway(), ap.crossRunway(),
                            ap.heightAboveField(), t.ias / host::CircuitAutopilot::kMph);
        }
        if (verbose && (sec % 40 == 0 || (ap.phase() >= host::CircuitAutopilot::kFinal && ap.phase() <= host::CircuitAutopilot::kRollout && sec % 8 == 0)))
            std::printf("           t=%6.1f along %7.0f cross %6.0f h %6.1f agl %6.1f ias %5.1f vs %5.2f rpm %5.0f bank %5.1f\n",
                        g.simTime(), ap.alongRunway(), ap.crossRunway(), ap.heightAboveField(), t.agl,
                        t.ias / host::CircuitAutopilot::kMph, t.vs, t.power.rpm, g.aircraft().state().q_nb.toEuler().x / kDeg);
        if (t.crashed) { r.crashed = true; break; }
        if (ap.phase() == host::CircuitAutopilot::kStopped) { r.completed = true; break; }
    }
    g.setControlSource(nullptr);
    r.events = g.eventsLatched();
    r.seconds = g.simTime();
    r.phaseAtEnd = ap.phase();
    r.tdAlong = ap.touchdownAlong();
    r.tdCross = ap.touchdownCross();
    r.tdSink = ap.touchdownSink();
    r.stopAlong = ap.alongRunway();
    r.stopCross = ap.crossRunway();
    const double halfL = 0.5 * af.length, halfW = 0.5 * af.width;
    r.landedOnRunway = ap.touchedDown() && std::fabs(r.tdAlong) <= halfL && std::fabs(r.tdCross) <= halfW &&
                       std::fabs(r.stopAlong) <= halfL && std::fabs(r.stopCross) <= halfW;
    return r;
}

}  // namespace apptest
