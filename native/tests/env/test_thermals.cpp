#include "doctest/doctest.h"
#include "sim/env/thermals.h"
#include <cmath>
#include <initializer_list>
#include <cstdio>

using namespace trike;

namespace {
struct HalfWater final : ITerrain {  // water for e < 0
    double height(double, double) const override { return 0.0; }
    TerrainSample sample(double, double e) const override {
        return {0.0, {0, 0, -1}, e < 0 ? Surface::Water : Surface::Grass};
    }
    double waterLevel() const override { return -1.0; }
};
// Flux of one isolated thermal (no sink) through the disc r < 2 r2, normalised by wbar * pi * r2^2.
double fluxRatio(double z, double zi, double rGain) {
    const double wbar = allen::meanUpdraft(z, zi, 2.0);
    const double r2 = std::fmax(10.0, allen::radius2(z, zi) * rGain);
    const int n = 20000;
    double s = 0.0;
    for (int i = 0; i < n; ++i) {
        const double r = (i + 0.5) / n * 2.0 * r2;
        s += allen::updraft(r, z, zi, 2.0, rGain, 1.0, 0.0) * 2.0 * kPi * r * (2.0 * r2 / n);
    }
    return s / (wbar * kPi * r2 * r2);
}
}  // namespace

TEST_CASE("allen: mean updraft and radii (eqs. 11-13), worked example") {
    // eq. 11 peak: z/zi = 1/4.4, wbar = 0.458 w*; zero at z/zi = 1/1.1.
    CHECK(allen::meanUpdraft(1400.0 / 4.4, 1400.0, 1.0) == doctest::Approx(std::cbrt(1 / 4.4) * 0.75).epsilon(1e-12));
    CHECK(allen::meanUpdraft(1400.0 / 4.4, 1400.0, 1.0) > allen::meanUpdraft(1400.0 / 4.0, 1400.0, 1.0));
    CHECK(std::fabs(allen::meanUpdraft(1400.0 / 1.1, 1400.0, 2.0)) < 1e-12);
    // Allen (2006) example: zi = 1401 m, z = 280 m (z/zi = 0.2) -> r2 = 79.4 m.
    CHECK(std::fabs(allen::radius2(280.0, 1401.0) - 79.4) < 0.05);
    CHECK(allen::r1OverR2(79.4) == doctest::Approx(0.2273).epsilon(1e-3));
    CHECK(allen::r1OverR2(700.0) == 0.8);
    // Peak of a revolved trapezoid: wc = 3 wbar (r2^3 - r2^2 r1)/(r2^3 - r1^3); r1 = 0 -> 3, r1 -> r2 -> 1.
    CHECK(allen::peakFactor(0.0, 1.0) == doctest::Approx(3.0));
    CHECK(allen::peakFactor(0.999, 1.0) == doctest::Approx(1.0).epsilon(2e-3));
}

TEST_CASE("allen: profile shape, centre value and flux = wbar * area") {
    for (double zi : {800.0, 1400.0, 3000.0, 8000.0})
        for (double zzi : {0.1, 0.25, 0.45}) {
            const double z = zzi * zi;
            const double r2 = allen::radius2(z, zi);
            const double q = allen::r1OverR2(r2);
            const double wc = allen::peakFactor(q * r2, r2) * allen::meanUpdraft(z, zi, 2.0);
            CHECK(std::fabs(allen::updraft(0.0, z, zi, 2.0, 1.0, 1.0, 0.0) - wc) < 0.03 * wc);
            double prev = 1e9;
            bool mono = true;
            for (double r = 0.0; r < 2.0 * r2; r += r2 / 50) {
                const double w = allen::updraft(r, z, zi, 2.0, 1.0, 1.0, 0.0);
                mono = mono && w <= prev + 1e-3 * wc && w >= 0.0;
                prev = w;
            }
            CHECK(mono);
            const double fr = fluxRatio(z, zi, 1.0);
            std::printf("allen flux zi=%5.0f z/zi=%.2f r2=%6.1f r1/r2=%.3f flux/(wbar*area)=%.4f\n", zi, zzi, r2, q, fr);
            CHECK(std::fabs(fr - 1.0) < 0.06);
        }
    // Edge downdraft above 0.5 zi.
    double wmin = 0.0;
    const double r2 = allen::radius2(1120.0, 1400.0);
    for (double r = r2; r < 2 * r2; r += 1.0) wmin = std::fmin(wmin, allen::updraft(r, 1120.0, 1400.0, 2.0, 1.0, 1.0, 0.0));
    CHECK(wmin < -0.05);
    // Continuity in height through 0.5, 0.9 and zi.
    for (double zz : {0.5, 0.9, 1.0}) {
        const double a = allen::updraft(40.0, zz * 1400.0 - 1e-3, 1400.0, 2.0, 1.0, 1.0, -0.2);
        const double b = allen::updraft(40.0, zz * 1400.0 + 1e-3, 1400.0, 2.0, 1.0, 1.0, -0.2);
        CHECK(std::fabs(a - b) < 1e-3);
    }
}

TEST_CASE("thermal field: count, sink balance, determinism") {
    FlatTerrain t;
    ThermalField::Config c;
    c.seed = 17; c.zi = 1000.0; c.wStar = 2.5; c.halfSize = 6000.0;
    ThermalField f, g;
    f.init(c, t); g.init(c, t);
    const double r2 = allen::radius2(400.0, 1000.0);
    const double nExp = std::round(0.6 * 12000.0 * 12000.0 / (1000.0 * r2));
    CHECK(f.thermals().size() == static_cast<size_t>(nExp));
    CHECK(f.activeCount() == f.thermals().size());
    for (const double z : {200.0, 300.0, 450.0, 700.0}) {
        double sum = 0.0, pos = 0.0;
        long n = 0;
        for (double x = -6000.0; x < 6000.0; x += 10.0)
            for (double y = -6000.0; y < 6000.0; y += 10.0) {
                const double w = f.updraft(x, y, z);
                sum += w; pos += w > 0 ? w : 0.0; ++n;
            }
        std::printf("field z=%.0f N=%zu we=%.4f mean w=%.5f mean w+=%.5f ratio=%.3f\n", z, f.thermals().size(),
                    f.environmentSink(z), sum / n, pos / n, sum / pos);
        CHECK(std::fabs(sum / pos) < 0.12);
        CHECK(f.environmentSink(z) < 0.0);
    }
    bool same = true;
    for (double tt = 0.0; tt < 4000.0; tt += 7.3) {
        f.advance(tt, t); g.advance(tt, t);
        same = same && f.updraft(123.0, -456.0, 300.0) == g.updraft(123.0, -456.0, 300.0);
    }
    CHECK(same);
    for (const Thermal& th : f.thermals()) {
        CHECK(th.generation >= 1);
        CHECK(th.lifetime >= ThermalField::kLifeMin);
        CHECK(th.lifetime <= ThermalField::kLifeMax);
    }
    // Same state whether time advances in small or large steps.
    ThermalField h;
    h.init(c, t);
    h.advance(3999.9, t);
    CHECK(h.updraft(123.0, -456.0, 300.0) == f.updraft(123.0, -456.0, 300.0));
}

TEST_CASE("thermal field: avoids water, drifts with the wind, cumulus layout") {
    HalfWater t;
    ThermalField::Config c;
    c.seed = 3; c.zi = 1200.0; c.wStar = 2.0; c.halfSize = 5000.0; c.driftN = 3.0; c.driftE = 0.0;
    ThermalField f;
    f.init(c, t);
    for (const Thermal& th : f.thermals())
        if (th.active) CHECK(th.e >= 0.0);
    CHECK(f.activeCount() > 0.9 * f.thermals().size());
    // Drift: an updraft core found now is found 3 m/s * 60 s further north a minute later.
    f.updateLists(800.0, true, 0.0);
    const Thermal* best = nullptr;
    for (const Thermal& th : f.thermals())
        if (th.envelope(0.0) > 0.99 && th.tBirth + 0.85 * th.lifetime > 100.0 && std::fabs(th.n) < 4000.0) { best = &th; break; }
    REQUIRE(best != nullptr);
    const double w0 = f.updraft(best->n, best->e, 300.0);
    f.advance(60.0, t);
    CHECK(std::fabs(f.updraft(best->n + 180.0, best->e, 300.0) - w0) < 0.05 * std::fabs(w0));
    // Clouds: one per live thermal, base at the given LCL.
    f.updateLists(800.0, true, 150.0);
    size_t live = 0;
    for (const Thermal& th : f.thermals()) live += th.envelope(f.time()) > 0.0 ? 1 : 0;
    CHECK(f.clouds().size() == live);
    for (const CumulusCloud& cl : f.clouds()) {
        CHECK(cl.baseMsl == doctest::Approx(950.0));
        CHECK(cl.topMsl > cl.baseMsl);
        CHECK(cl.radius > 0.0);
        CHECK(cl.posNed.z == doctest::Approx(-950.0));
    }
    f.updateLists(800.0, false, 150.0);
    CHECK(f.clouds().empty());
}
