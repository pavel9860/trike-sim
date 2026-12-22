// Terrain-induced flow (ridge lift, lee sink, rotor) and obstacle wakes.
#include "doctest/doctest.h"
#include "sim/env/environment.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <initializer_list>
#include <vector>

using namespace trike;

namespace {
// Gaussian ridge running East-West, crest along n = 0.
struct Ridge final : ITerrain {
    double height(double n, double) const override { return 200.0 * std::exp(-sq(n / 300.0)); }
    TerrainSample sample(double n, double e) const override { return {height(n, e), {0, 0, -1}, Surface::Grass}; }
    double waterLevel() const override { return -1.0; }
};
constexpr double kNorthward = 8.0;  // wind from the South blows towards +n
}  // namespace

TEST_CASE("terrain flow: lift windward, sink in the lee, decays with height, zero on flat ground") {
    Ridge ridge;
    TerrainFlow f;
    f.init(&ridge);
    const Vec3 wind{kNorthward, 0.0, 0.0};
    auto at = [&](double n, double agl) { return f.at(n, 0.0, ridge.height(n, 0) + agl, agl, wind); };
    CHECK(at(-250.0, 30.0).updraft > 1.5);
    CHECK(at(250.0, 30.0).updraft < -1.5);
    CHECK(at(-250.0, 300.0).updraft < 0.4 * at(-250.0, 30.0).updraft);
    CHECK(at(-250.0, 1300.0).updraft == 0.0);
    CHECK(at(-250.0, 30.0).turbulence == 0.0);  // no rotor on the windward side
    CHECK(at(350.0, 20.0).turbulence > 0.5);
    CHECK(at(350.0, 600.0).turbulence == 0.0);
    CHECK(f.at(350.0, 0.0, 30.0, 20.0, {1.0, 0.0, 0.0}).turbulence == 0.0);  // light wind: no rotor

    FlatTerrain flat(137.3);
    TerrainFlow g;
    g.init(&flat);
    for (double n = -900.0; n < 900.0; n += 77.7) {
        const FlowDisturbance d = g.at(n, 0.3 * n, 160.0, 22.7, {6.0, -3.0, 0.0});
        CHECK(d.updraft == 0.0);
        CHECK(d.turbulence == 0.0);
    }
}

TEST_CASE("terrain flow: continuous in position and height") {
    Ridge ridge;
    TerrainFlow f;
    f.init(&ridge);
    const Vec3 wind{kNorthward, 2.0, 0.0};
    double prevW = 0.0, prevT = 0.0, jumpW = 0.0, jumpT = 0.0;
    for (int i = 0; i <= 200000; ++i) {
        const double n = -1000.0 + 0.01 * i, z = 120.0 + 50.0 * std::sin(n / 70.0);
        const FlowDisturbance d = f.at(n, 0.05 * n, z, z - ridge.height(n, 0), wind);
        if (i > 0) {
            jumpW = std::fmax(jumpW, std::fabs(d.updraft - prevW));
            jumpT = std::fmax(jumpT, std::fabs(d.turbulence - prevT));
        }
        prevW = d.updraft;
        prevT = d.turbulence;
    }
    CHECK(jumpW < 0.01);
    CHECK(jumpT < 0.01);
}

TEST_CASE("wakes: deficit downwind only, recovers, continuous, off by default") {
    ObstacleWakes w;
    const Vec3 wind{kNorthward, 0.0, 0.0};
    CHECK(w.deficit(20.0, 0.0, 3.0, wind) == 0.0);
    w.set({{0.0, 0.0, 30.0, 10.0}});
    CHECK(w.deficit(20.0, 0.0, 3.0, wind) > 0.3);
    CHECK(w.deficit(-20.0, 0.0, 3.0, wind) == 0.0);
    CHECK(w.deficit(20.0, 80.0, 3.0, wind) == 0.0);
    CHECK(w.deficit(20.0, 0.0, 60.0, wind) == 0.0);
    CHECK(w.deficit(150.0, 0.0, 3.0, wind) < w.deficit(30.0, 0.0, 3.0, wind));
    CHECK(w.deficit(250.0, 0.0, 3.0, wind) == 0.0);
    double jump = 0.0;
    for (double agl : {0.5, 9.0, 16.0})
        for (double e : {0.0, 14.0, 25.0}) {
            double prev = w.deficit(-50.0, e, agl, wind);
            for (double n = -50.0; n < 300.0; n += 0.01) {
                const double d = w.deficit(n, e, agl, wind);
                jump = std::fmax(jump, std::fabs(d - prev));
                prev = d;
            }
        }
    CHECK(jump < 0.01);
}

TEST_CASE("environment: wakes reduce the mean wind, ridge lift enters updraft, composition holds") {
    Ridge ridge;
    EnvConfig c;
    c.windFromRad = kPi;
    c.windSpeed10m = 8.0;
    c.wStar = 0.0;
    Environment env;
    env.init(c, ridge);
    const Vec3 p{-250.0, 0.0, -(ridge.height(-250.0, 0) + 30.0)};
    const EnvSample s = env.sample(p, 25.0, Quat{}, 1.0 / 240.0);
    CHECK(s.updraft > 1.0);
    CHECK(s.windNed.z == s.turbNed.z - s.updraft);

    const Vec3 q{-1500.0, 0.0, -3.0};
    const Vec3 free = env.meanWind(q);
    env.setObstacles({{-1530.0, 0.0, 40.0, 12.0}});
    const EnvSample w = env.sample(q, 25.0, Quat{}, 1.0 / 240.0);
    CHECK(norm(w.meanWindNed) < 0.7 * norm(free));
    CHECK(env.meanWind(q).x == w.meanWindNed.x);
    const Vec3 sum = w.meanWindNed + w.turbNed + Vec3{0, 0, -w.updraft};
    CHECK(w.windNed.x == sum.x);
    CHECK(w.windNed.z == sum.z);
}

TEST_CASE("thermals: no steps at life-cycle ticks or rebirths") {
    FlatTerrain t;
    ThermalField::Config c;
    c.seed = 5;
    c.halfSize = 1500.0;
    c.driftN = 4.0;
    ThermalField f;
    f.init(c, t);
    double prev[5] = {}, jump = 0.0;
    for (int i = 0; i < 2400 * 20; ++i) {  // 40 simulated minutes at 20 Hz
        const double tt = i * 0.05;
        f.advance(tt, t);
        for (int k = 0; k < 5; ++k) {
            const double w = f.updraftAt(300.0 * k - 600.0, 170.0 * k, 450.0, tt);
            if (i > 0) jump = std::fmax(jump, std::fabs(w - prev[k]));
            prev[k] = w;
        }
    }
    std::printf("thermal max change per 0.05 s: %.4f m/s\n", jump);
    CHECK(jump < 0.05);
}

TEST_CASE("environment: sample() cost with obstacles") {
    Ridge ridge;
    Environment env;
    env.init(EnvConfig{}, ridge);
    std::vector<Obstacle> town;
    for (int i = 0; i < 20; ++i)
        for (int j = 0; j < 20; ++j) town.push_back({i * 40.0, j * 40.0, 15.0, 8.0});
    env.setObstacles(town);
    double acc = 0.0;
    const int n = 200000;
    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < n; ++i) {
        const double tt = i / 240.0;
        acc += env.sample({std::fmod(25.0 * tt, 800.0), 400.0, -15.0}, 25.0, Quat{}, 1.0 / 240.0).windNed.x;
    }
    const double ns = std::chrono::duration<double, std::nano>(std::chrono::steady_clock::now() - t0).count() / n;
    std::printf("Environment::sample low over a 400-building town: %.0f ns per call (checksum %.1f)\n", ns, acc);
    CHECK(ns < 20000.0);
}
