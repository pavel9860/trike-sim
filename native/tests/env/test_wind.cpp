#include "doctest/doctest.h"
#include "sim/env/wind.h"
#include <cmath>
#include <initializer_list>
#include <cstdio>

using namespace trike;

namespace {
struct HalfTerrain final : ITerrain {  // grass for n < 0, forest for n >= 0, gentle slope
    double height(double n, double) const override { return 0.01 * n; }
    TerrainSample sample(double n, double e) const override {
        return {height(n, e), {0, 0, -1}, n < 0 ? Surface::Grass : Surface::Forest};
    }
    double waterLevel() const override { return -1e6; }
};
MeanWindParams params(double u10, double from = 0.0) {
    MeanWindParams p;
    p.u10 = u10; p.fromRad = from; p.zi = 1000.0;
    return p;
}
}  // namespace

TEST_CASE("wind: 10 m reference and log-law shape over open terrain") {
    FlatTerrain t(0.0, Surface::Grass);
    MeanWind w;
    w.init(params(8.0, 0.0), &t);
    const Vec3 v10 = w.at(0, 0, 10.0);
    CHECK(v10.x == doctest::Approx(-8.0).epsilon(1e-12));  // from North -> blows South
    CHECK(std::fabs(v10.y) < 1e-12);
    const double z0 = 0.03;
    const double r = w.at(0, 0, 40.0).x / w.at(0, 0, 2.0).x;
    CHECK(r == doctest::Approx(std::log1p(40.0 / z0) / std::log1p(2.0 / z0)).epsilon(1e-12));
    CHECK(w.at(0, 0, 0.0).x == 0.0);
    // Mixed layer: uniform between 0.1 zi and zi.
    CHECK(w.at(0, 0, 300.0).x == doctest::Approx(w.at(0, 0, 900.0).x).epsilon(1e-12));
    w.init(params(8.0, kPi / 2), &t);
    CHECK(w.at(0, 0, 10.0).y == doctest::Approx(-8.0).epsilon(1e-12));  // from East -> blows West
}

TEST_CASE("wind: roughness lowers near-surface wind, equal above blending height") {
    FlatTerrain grass(0.0, Surface::Grass), forest(0.0, Surface::Forest), water(0.0, Surface::Water);
    MeanWind a, b, c;
    a.init(params(8.0), &grass); b.init(params(8.0), &forest); c.init(params(8.0), &water);
    const double ug = norm(a.at(0, 0, 10)), uf = norm(b.at(0, 0, 10)), uw = norm(c.at(0, 0, 10));
    std::printf("wind 10 m for U10ref=8: grass %.3f forest %.3f water %.3f\n", ug, uf, uw);
    CHECK(uf < 0.8 * ug);
    CHECK(uw > ug);
    CHECK(norm(b.at(0, 0, 60.0)) == doctest::Approx(norm(a.at(0, 0, 60.0))).epsilon(1e-12));
    CHECK(norm(c.at(0, 0, 200.0)) == doctest::Approx(norm(a.at(0, 0, 200.0))).epsilon(1e-12));
}

TEST_CASE("wind: continuous in position across a landcover edge and in height") {
    HalfTerrain t;
    MeanWind w;
    MeanWindParams p = params(10.0, 0.7);
    p.veerRad = 0.4; p.freeSpeed = 15.0; p.freeFromRad = 1.5;
    w.init(p, &t);
    auto maxJumpN = [&](double step) {
        double m = 0.0;
        Vec3 prev = w.at(-600.0, 37.0, 15.0);
        for (double n = -600.0 + step; n <= 600.0; n += step) {
            const Vec3 v = w.at(n, 37.0, 15.0);
            m = std::fmax(m, norm(v - prev));
            prev = v;
        }
        return m;
    };
    const double j1 = maxJumpN(1.0), j2 = maxJumpN(0.1);
    std::printf("wind max change across landcover edge: %.2e m/s per 1 m, %.2e per 0.1 m\n", j1, j2);
    CHECK(j1 < 0.05);
    CHECK(j2 < 0.15 * j1);
    auto maxJumpZ = [&](double step) {
        double m = 0.0;
        Vec3 prev = w.at(100.0, 0.0, 0.0);
        for (double z = step; z <= 1500.0; z += step) {
            const Vec3 v = w.at(100.0, 0.0, z);
            m = std::fmax(m, norm(v - prev));
            prev = v;
        }
        return m;
    };
    const double z1 = maxJumpZ(0.01), z2 = maxJumpZ(0.001);
    CHECK(z2 < 0.15 * z1);
    // Veer and free wind.
    const Vec3 vzi = w.at(0, 0, 999.999);
    CHECK(std::atan2(-vzi.y, -vzi.x) == doctest::Approx(1.1).epsilon(1e-4));
    const Vec3 vf = w.at(0, 0, 1300.0);
    CHECK(vf.x == doctest::Approx(-15.0 * std::cos(1.5)).epsilon(1e-9));
    CHECK(vf.y == doctest::Approx(-15.0 * std::sin(1.5)).epsilon(1e-9));
}
