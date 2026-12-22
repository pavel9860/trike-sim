// Roads, bridges, lakes and airfield props.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include "doctest/doctest.h"
#include "world/world.h"

using namespace trike;

namespace {
const World& featureWorld() {
    static const World w = [] {
        WorldConfig c;
        c.seed = 20261216;
        c.threads = 4;
        return World::generate(c);
    }();
    return w;
}
}  // namespace

TEST_CASE("features: roads are smooth, dry or bridged, and not absurdly steep") {
    const World& w = featureWorld();
    const Heightfield& t = w.terrain();
    REQUIRE(w.roads().size() > 4);
    double total = 0, steep = 0;
    int wet = 0;
    for (const Road& r : w.roads()) {
        CHECK(r.width > 2.0f);
        CHECK(r.kind <= 2);
        for (size_t i = 1; i < r.v.size(); ++i) {
            const double len = std::hypot(r.v[i].n - r.v[i - 1].n, r.v[i].e - r.v[i - 1].e);
            CHECK(len <= 13.0);
            total += len;
            if (std::fabs(t.height(r.v[i].n, r.v[i].e) - t.height(r.v[i - 1].n, r.v[i - 1].e)) > 0.2 * len + 0.2) steep += len;
            if (t.waterSurface(r.v[i].n, r.v[i].e, nullptr)) {
                bool bridged = false;
                for (const Bridge& b : w.bridges()) bridged = bridged || std::hypot(b.n - r.v[i].n, b.e - r.v[i].e) < 0.5f * b.length + 25.0f;
                wet += !bridged;
            }
        }
    }
    std::printf("[features] roads %zu, %.1f km, steep %.2f%%, unbridged wet vertices %d, bridges %zu\n", w.roads().size(),
                total / 1000, 100 * steep / total, wet, w.bridges().size());
    CHECK(steep < 0.03 * total);
    CHECK(wet < 6);
    for (const Bridge& b : w.bridges()) {
        CHECK(b.length > 5.0f);
        CHECK(b.length <= 90.0f);
    }
}

TEST_CASE("features: 2-5 level lakes filled with water") {
    for (uint64_t seed : {20261216ull, 3ull, 11ull}) {
        WorldConfig c;
        c.seed = seed;
        c.threads = 4;
        const World w = seed == 20261216ull ? featureWorld() : World::generate(c);
        const Heightfield& t = w.terrain();
        std::printf("[features] seed %llu lakes:", static_cast<unsigned long long>(seed));
        CHECK(w.lakes().size() >= 2);
        CHECK(w.lakes().size() <= 5);
        for (const Lake& l : w.lakes()) {
            int water = 0;
            for (int r = 0; r < t.grid().size; ++r)
                for (int col = 0; col < t.grid().size; ++col) {
                    const double n = t.grid().n0 + r * t.grid().dx, e = t.grid().e0 + col * t.grid().dx;
                    if (std::hypot(n - l.n, e - l.e) > 1.5 * l.radius || t.water()[t.index(r, col)] != l.level) continue;
                    ++water;
                    CHECK(t.at(r, col) < l.level);
                    CHECK(t.landcover()[t.index(r, col)] == uint8_t(Surface::Water));
                }
            std::printf(" r=%.0f m level %.1f (%d cells)", double(l.radius), double(l.level), water);
            CHECK(water >= 10);
        }
        std::printf("\n");
    }
}

TEST_CASE("features: airfield props are clear of the runway and of each other") {
    const World& w = featureWorld();
    const Airfield& a = w.airfield();
    int count[11] = {};
    for (const Prop& p : w.props()) {
        ++count[int(p.type)];
        const double al = double(p.n) * a.axisN + double(p.e) * a.axisE, ac = -double(p.n) * a.axisE + double(p.e) * a.axisN;
        const bool marker = p.type == PropType::RunwayLight || p.type == PropType::EdgeMarker;
        if (!marker) CHECK_FALSE((std::fabs(al) < 500.0 && std::fabs(ac) < 30.0));
        else CHECK(std::fabs(ac) > 0.5 * a.width);
        CHECK(std::fabs(double(p.baseH) - a.elevation) < 0.5);
        if (marker || p.type == PropType::Fence) continue;
        for (const Prop& q : w.props()) {
            if (&q == &p || q.type == PropType::Fence) continue;
            CHECK(std::hypot(p.n - q.n, p.e - q.e) > 0.4f * (p.length + q.length));
        }
        for (const Building& b : w.buildings())
            if (b.village == kNoVillage) CHECK(std::hypot(p.n - b.n, p.e - b.e) > 0.5f * b.width);
    }
    CHECK(count[int(PropType::Windsock)] == 2);
    CHECK(count[int(PropType::ParkedTrike)] == 3);
    CHECK(count[int(PropType::ParkedAircraft)] == 3);
    CHECK(count[int(PropType::Clubhouse)] == 1);
    CHECK(count[int(PropType::Tower)] == 1);
    CHECK(count[int(PropType::FuelStation)] == 1);
    CHECK(count[int(PropType::Car)] >= 3);
    CHECK(count[int(PropType::Fence)] > 100);
}
