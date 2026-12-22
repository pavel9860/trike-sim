#include "doctest/doctest.h"
#include "sim/env/environment.h"
#include <chrono>
#include <cmath>
#include <initializer_list>
#include <cstdio>

using namespace trike;

namespace {
struct Hills final : ITerrain {  // smooth hills, a lake, mixed landcover
    double height(double n, double e) const override { return 120.0 + 80.0 * std::sin(n / 900.0) * std::cos(e / 700.0); }
    TerrainSample sample(double n, double e) const override {
        const double h = height(n, e);
        Surface s = Surface::Grass;
        if (h < 50.0) s = Surface::Water;
        else if (std::sin(n / 300.0 + e / 500.0) > 0.6) s = Surface::Forest;
        else if (std::cos(e / 250.0) > 0.7) s = Surface::Crop;
        return {h, {0, 0, -1}, s};
    }
    double waterLevel() const override { return 50.0; }
};
EnvConfig config() {
    EnvConfig c;
    c.seed = 2026; c.windSpeed10m = 6.0; c.windFromRad = 4.0; c.turbulenceScale = 1.0;
    c.zi = 1300.0; c.wStar = 2.2; c.surfaceTempK = 295.0; c.dewPointK = 286.0; c.qnhPa = 101800.0;
    c.veerRad = 0.3; c.thermalAreaHalfSize = 15000.0;
    return c;
}
}  // namespace

TEST_CASE("environment: composition, atmosphere at field, clouds") {
    Hills t;
    Environment env;
    env.init(config(), t);
    CHECK(env.fieldElevation() == doctest::Approx(120.0));
    const EnvSample s = env.sample({0.0, 0.0, -120.0}, 25.0, Quat{}, 1.0 / 240.0);
    CHECK(s.agl == doctest::Approx(0.0).epsilon(1e-9));
    CHECK(s.atm.T == doctest::Approx(295.0).epsilon(1e-9));
    CHECK(s.atm.p == doctest::Approx(qfeFromQnh(101800.0, 120.0)).epsilon(1e-12));
    const EnvSample a = env.sample({500.0, -300.0, -600.0}, 25.0, Quat{}, 1.0 / 240.0);
    const Vec3 sum = a.meanWindNed + a.turbNed + Vec3{0, 0, -a.updraft};
    CHECK(a.windNed.x == sum.x); CHECK(a.windNed.y == sum.y); CHECK(a.windNed.z == sum.z);
    const Vec3 m = env.meanWind({500.0, -300.0, -600.0});
    CHECK(m.x == doctest::Approx(a.meanWindNed.x).epsilon(1e-12));
    CHECK(m.y == doctest::Approx(a.meanWindNed.y).epsilon(1e-12));
    CHECK(env.hasCumulus());
    CHECK(env.cloudBase() == doctest::Approx(120.0 + 125.0 * 9.0));
    CHECK(!env.clouds().empty());
    CHECK(!env.thermals().empty());
    EnvConfig dry = config();
    dry.dewPointK = 280.0;  // LCL 1875 m > zi: blue thermals
    Environment e2;
    e2.init(dry, t);
    CHECK(!e2.hasCumulus());
    CHECK(e2.clouds().empty());
    CHECK(!e2.thermals().empty());
}

TEST_CASE("environment: mean wind continuous along a flight path, deterministic run") {
    Hills t;
    Environment a, b;
    a.init(config(), t); b.init(config(), t);
    double maxJump = 0.0;
    Vec3 prev = a.meanWind({-3000.0, -2000.0, -400.0});
    for (int i = 1; i <= 60000; ++i) {
        const Vec3 p{-3000.0 + 0.1 * i, -2000.0 + 0.05 * i, -400.0};
        const Vec3 v = a.meanWind(p);
        maxJump = std::fmax(maxJump, norm(v - prev));
        prev = v;
    }
    std::printf("env mean wind max change per 0.11 m step over hills/landcover: %.2e m/s\n", maxJump);
    CHECK(maxJump < 0.01);
    bool same = true;
    for (int i = 0; i < 50000; ++i) {
        const double tt = i / 240.0;
        const Vec3 p{25.0 * tt * std::cos(0.3), 25.0 * tt * std::sin(0.3), -300.0 - 2.0 * tt};
        const Quat q = Quat::fromEuler(0.1 * std::sin(tt), 0.05, 0.3);
        const EnvSample x = a.sample(p, 25.0, q, 1.0 / 240.0);
        const EnvSample y = b.sample(p, 25.0, q, 1.0 / 240.0);
        same = same && x.windNed.x == y.windNed.x && x.windNed.y == y.windNed.y && x.windNed.z == y.windNed.z &&
               x.gustRatesBody.x == y.gustRatesBody.x && x.gustRatesBody.z == y.gustRatesBody.z;
    }
    CHECK(same);
}

TEST_CASE("environment: sample() cost") {
    Hills t;
    Environment env;
    env.init(config(), t);
    const int n = 1000000;
    double acc = 0.0;
    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < n; ++i) {
        const double tt = i / 240.0;
        const Vec3 p{25.0 * tt, 8.0 * tt, -250.0 - 0.5 * tt};
        acc += env.sample(p, 25.0, Quat{}, 1.0 / 240.0).windNed.z;
    }
    const double ns = std::chrono::duration<double, std::nano>(std::chrono::steady_clock::now() - t0).count() / n;
    std::printf("Environment::sample: %.0f ns per call (thermals %zu, checksum %.3f)\n", ns, env.thermals().size(), acc);
    const auto tb = std::chrono::steady_clock::now();
    for (int i = 0; i < n; ++i) {  // 1000-2000 ft band: both Dryden banks active
        const double tt = i / 240.0;
        acc += env.sample({25.0 * tt, 8.0 * tt, -(120.0 + 450.0)}, 25.0, Quat{}, 1.0 / 240.0).windNed.z;
    }
    const double nsb = std::chrono::duration<double, std::nano>(std::chrono::steady_clock::now() - tb).count() / n;
    std::printf("Environment::sample in 1000-2000 ft blend band: %.0f ns per call\n", nsb);
    CHECK(nsb < 10000.0);
    const auto t1 = std::chrono::steady_clock::now();
    env.updateRenderLists();
    const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t1).count();
    std::printf("Environment::updateRenderLists: %.1f us (%zu clouds)\n", us, env.clouds().size());
    CHECK(ns < 10000.0);
}
