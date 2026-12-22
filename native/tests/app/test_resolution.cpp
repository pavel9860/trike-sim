// Dynamic resolution against a simulated GPU: frame time = fixed part + pixel part * scale^2, vsync at 60 Hz with a
// queue (no rounding to whole refreshes on average).
#include <cmath>
#include <initializer_list>

#include "app/resolution.h"
#include "doctest/doctest.h"

using trike::app::ResolutionController;

namespace {
constexpr double kT = 1.0 / 60.0;

struct Run {
    double slowShare, scale;
    int changes;
};
Run simulate(ResolutionController& c, double fixedS, double pixelS, double seconds, double from = 0.0) {
    int slow = 0, n = 0, changes = 0;
    for (double t = 0.0; t < seconds;) {
        const double before = c.scale(), dt = std::fmax(kT, fixedS + pixelS * before * before);
        c.update(dt, kT);
        t += dt;
        changes += c.scale() != before;
        if (t < from) continue;
        ++n;
        slow += dt > 1.05 * kT;
    }
    return {double(slow) / n, c.scale(), changes};
}
}  // namespace

TEST_CASE("resolution: finds a scale that holds the frame rate and stays near the best one") {
    for (double pixel : {0.010, 0.020, 0.030, 0.045}) {
        CAPTURE(pixel);
        ResolutionController c;
        c.reset(1.0);
        const double best = std::fmin(1.0, std::sqrt((kT - 0.003) / pixel));
        const Run r = simulate(c, 0.003, pixel, 240.0, 60.0);
        CHECK(r.slowShare < 0.04);
        CHECK(c.scale() <= best + 0.051);
        CHECK(c.scale() >= std::fmax(0.5, best - 0.11));
    }
}

TEST_CASE("resolution: recovers when the load goes away, never leaves its limits") {
    ResolutionController c;
    c.reset(1.0);
    simulate(c, 0.004, 0.2, 5.0);
    CHECK(c.scale() == doctest::Approx(0.5));
    simulate(c, 0.002, 0.008, 700.0);
    CHECK(c.scale() == doctest::Approx(1.0));
}

TEST_CASE("resolution: hitches, pauses and bad intervals are ignored") {
    ResolutionController c;
    c.reset(0.8);
    for (double dt : {0.5, 3.0, 0.0, -1.0, std::nan("")}) c.update(dt, kT);
    CHECK(c.scale() == 0.8);
}
