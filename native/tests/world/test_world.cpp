#include <chrono>
#include <cmath>
#include <cstdio>
#include <vector>
#include "core/rng.h"
#include "doctest/doctest.h"
#include "world/render_export.h"
#include "world/world.h"

using namespace trike;

namespace {
struct Gen {
    World w;
    GenStats st;
};
const Gen& defaultWorld() {
    static Gen g = [] {
        Gen x;
        WorldConfig cfg;
        cfg.seed = 20261216;
        x.w = World::generate(cfg, &x.st);
        return x;
    }();
    return g;
}
double deg(double rad) { return rad * 180.0 / kPi; }
}  // namespace

TEST_CASE("world: generation time and memory budget") {
    const Gen& g = defaultWorld();
    const World& w = g.w;
    const GenStats& s = g.st;
    const RenderExport rx = buildRenderExport(w);
    const double mb = double(w.memoryBytes() + rx.memoryBytes()) / (1024.0 * 1024.0);
    std::printf("[world] %d x %d samples at %.0f m (%.2f km): gen %.0f ms (noise %.0f, erosion %.0f, hydro %.0f, "
                "landcover %.0f, objects %.0f), peak transient %.1f MiB\n",
                w.terrain().grid().size, w.terrain().grid().size, w.terrain().grid().dx, w.terrain().grid().extent() / 1000,
                s.msTotal, s.msNoise, s.msErosion, s.msHydro, s.msLandcover, s.msObjects, s.peakBytes / 1048576.0);
    std::printf("[world] runtime data %.2f MiB (world %.2f + render export %.2f); h [%.1f, %.1f] m; trees %zu, "
                "buildings %zu, villages %zu, rivers %zu\n",
                mb, w.memoryBytes() / 1048576.0, rx.memoryBytes() / 1048576.0, s.minHeight, s.maxHeight, w.trees().size(),
                w.buildings().size(), w.villages().size(), w.rivers().size());
    CHECK(w.terrain().grid().extent() >= 20000.0);
    CHECK(w.terrain().grid().dx <= 20.0);
    CHECK(mb <= 32.0);
    CHECK(s.msTotal < 4000.0);  // target 1500 ms single-threaded on host; generous bound for loaded CI machines
    CHECK(s.maxHeight > 1000.0);
    CHECK(s.minHeight < -20.0);
}

TEST_CASE("world: determinism (same seed bit-identical, thread-count invariant, seeds differ)") {
    const World& a = defaultWorld().w;
    WorldConfig cfg;
    cfg.seed = 20261216;
    cfg.threads = 4;
    const World b = World::generate(cfg);
    CHECK(a.checksum() == b.checksum());
    CHECK(a.terrain().heights() == b.terrain().heights());
    CHECK(a.terrain().landcover() == b.terrain().landcover());
    cfg.seed = 7;
    cfg.threads = 1;
    const World c = World::generate(cfg);
    CHECK(c.checksum() != a.checksum());
    std::printf("[world] checksum seed 20261216: %016llx\n", static_cast<unsigned long long>(a.checksum()));
}

TEST_CASE("heightfield: C0/C1 continuity, slope bound, analytic gradient, timing") {
    const World& w = defaultWorld().w;
    const Heightfield& t = w.terrain();
    const GridSpec& g = t.grid();
    // Grid slope bound: adjacent samples differ by at most tan(55 deg) * dx (talus limit 0.77 plus detail).
    double maxStep = 0;
    for (int r = 0; r < g.size; ++r)
        for (int c = 1; c < g.size; ++c) maxStep = std::max(maxStep, double(std::fabs(t.at(r, c) - t.at(r, c - 1))));
    const double maxSlopeDeg = deg(std::atan(maxStep / g.dx));
    std::printf("[world] max adjacent-sample slope %.1f deg\n", maxSlopeDeg);
    CHECK(maxSlopeDeg < 55.0);
    Rng rng(11);
    double worstJump = 0, worstGradErr = 0, worstGradJump = 0;
    for (int k = 0; k < 2000; ++k) {
        const double n = rng.uniform(g.n0 + 100, g.n0 + g.extent() - 100), e = rng.uniform(g.e0 + 100, g.e0 + g.extent() - 100);
        const double hd = rng.uniform(0, 2 * kPi), cs = std::cos(hd), sn = std::sin(hd);
        double prev = t.height(n, e), pgn = 0, pge = 0;
        t.heightGrad(n, e, &pgn, &pge);
        for (int i = 1; i <= 100; ++i) {
            const double pn = n + 0.25 * i * cs, pe = e + 0.25 * i * sn;
            double gn, ge;
            const double h = t.heightGrad(pn, pe, &gn, &ge);
            CHECK(h == t.height(pn, pe));
            worstJump = std::max(worstJump, std::fabs(h - prev) / 0.25);
            worstGradJump = std::max(worstGradJump, std::hypot(gn - pgn, ge - pge));
            const double fd_n = (t.height(pn + 0.01, pe) - t.height(pn - 0.01, pe)) / 0.02;
            const double fd_e = (t.height(pn, pe + 0.01) - t.height(pn, pe - 0.01)) / 0.02;
            worstGradErr = std::max(worstGradErr, std::hypot(fd_n - gn, fd_e - ge));
            prev = h; pgn = gn; pge = ge;
        }
    }
    std::printf("[world] continuity: max |dh/ds| over 0.25 m %.3f, max gradient change per 0.25 m %.4f, "
                "analytic-vs-FD gradient error %.2e\n", worstJump, worstGradJump, worstGradErr);
    CHECK(worstJump < std::tan(60.0 * kDeg));
    CHECK(worstGradJump < 0.1);  // C1: no gradient discontinuity across cell edges
    CHECK(worstGradErr < 1e-3);
    const TerrainSample s = t.sample(1234.0, 2345.0);
    CHECK(norm(s.normal) == doctest::Approx(1.0).epsilon(1e-12));
    CHECK(s.normal.z < 0.0);
    CHECK(t.waterLevel() == 0.0);
    // Outside the grid: clamped, finite.
    CHECK(std::isfinite(t.height(1e6, -1e6)));
    // Timing of height() and sample().
    const int nq = 2000000;
    std::vector<double> qn(4096), qe(4096);
    for (size_t i = 0; i < qn.size(); ++i) {
        qn[i] = rng.uniform(-9000, 9000);
        qe[i] = rng.uniform(-6000, 13000);
    }
    double acc = 0;
    auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < nq; ++i) acc += t.height(qn[size_t(i) & 4095] + i * 1e-4, qe[size_t(i) & 4095]);
    const double nsH = std::chrono::duration<double, std::nano>(std::chrono::steady_clock::now() - t0).count() / nq;
    t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < nq; ++i) acc += t.sample(qn[size_t(i) & 4095], qe[size_t(i) & 4095] + i * 1e-4).normal.z;
    const double nsS = std::chrono::duration<double, std::nano>(std::chrono::steady_clock::now() - t0).count() / nq;
    std::printf("[world] height() %.1f ns, sample() %.1f ns (acc %.1f)\n", nsH, nsS, acc);
    CHECK(nsH < 200.0);  // target < 100 ns
}

TEST_CASE("airfield: at origin, aligned with wind, flat < 0.2 m, grass surface, no river") {
    const World& w = defaultWorld().w;
    const Heightfield& t = w.terrain();
    const Airfield& a = w.airfield();
    CHECK(a.n == 0.0);
    CHECK(a.e == 0.0);
    CHECK(deg(a.heading) == doctest::Approx(90.0).epsilon(1e-9));  // wind from 270 deg -> runway 09/27
    double lo = 1e9, hi = -1e9;
    int grass = 0, total = 0;
    for (double al = -300; al <= 300; al += 2.0)
        for (double ac = -15; ac <= 15; ac += 2.0) {
            const double n = al * std::cos(a.heading) - ac * std::sin(a.heading);
            const double e = al * std::sin(a.heading) + ac * std::cos(a.heading);
            const double h = t.height(n, e);
            lo = std::min(lo, h); hi = std::max(hi, h);
            ++total;
            grass += t.surface(n, e) == Surface::Grass;
            CHECK_FALSE(t.waterSurface(n, e, nullptr));
        }
    std::printf("[world] runway elevation %.2f m, flatness %.4f m\n", a.elevation, hi - lo);
    CHECK(hi - lo < 0.2);
    CHECK(grass == total);
    CHECK(t.height(0, 0) == doctest::Approx(a.elevation).epsilon(1e-6));
    CHECK(a.elevation > 3.0);
    const auto& acc = w.flowAreaKm2();
    for (double al = -300; al <= 300; al += 20)
        for (double ac = -15; ac <= 15; ac += 10) {
            const double n = al * std::cos(a.heading) - ac * std::sin(a.heading);
            const double e = al * std::sin(a.heading) + ac * std::cos(a.heading);
            const int r = int(std::lround((n - t.grid().n0) / t.grid().dx)), c = int(std::lround((e - t.grid().e0) / t.grid().dx));
            CHECK(acc[size_t(r) * size_t(t.grid().size) + size_t(c)] < w.config().riverAreaKm2);
        }
    // Smooth blend: no step > 1 m per 5 m outside the pad.
    double worst = 0;
    for (double d = 0; d < 600; d += 5) worst = std::max(worst, std::fabs(t.height(0, 380 + d + 5) - t.height(0, 380 + d)));
    CHECK(worst < 1.0);
}

TEST_CASE("airfield: paved option follows a different wind direction") {
    WorldConfig cfg;
    cfg.seed = 99;
    cfg.pavedRunway = true;
    cfg.windFromRad = 210.0 * kDeg;
    const World w = World::generate(cfg);
    const Airfield& a = w.airfield();
    CHECK(deg(a.heading) == doctest::Approx(30.0).epsilon(1e-9));
    double lo = 1e9, hi = -1e9;
    for (double al = -300; al <= 300; al += 3.0)
        for (double ac = -15; ac <= 15; ac += 3.0) {
            const double n = al * std::cos(a.heading) - ac * std::sin(a.heading);
            const double e = al * std::sin(a.heading) + ac * std::cos(a.heading);
            lo = std::min(lo, w.terrain().height(n, e)); hi = std::max(hi, w.terrain().height(n, e));
            CHECK(w.terrain().surface(n, e) == Surface::Asphalt);
        }
    CHECK(hi - lo < 0.2);
    // 100 m beside the centreline is not runway.
    CHECK(w.terrain().surface(-100 * std::sin(a.heading), 100 * std::cos(a.heading) + 0.0) != Surface::Asphalt);
}

TEST_CASE("hydrology: rivers flow downhill and reach the sea; flow statistics") {
    const World& w = defaultWorld().w;
    const Heightfield& t = w.terrain();
    REQUIRE(w.rivers().size() > 5);
    int toSea = 0;
    double maxArea = 0;
    for (const River& r : w.rivers()) {
        for (size_t i = 1; i < r.v.size(); ++i) {
            CHECK(r.v[i].level <= r.v[i - 1].level);
            CHECK(r.v[i].areaKm2 >= r.v[i - 1].areaKm2 * 0.999f);
            CHECK(std::hypot(r.v[i].n - r.v[i - 1].n, r.v[i].e - r.v[i - 1].e) < 1.5f * float(t.grid().dx));
        }
        if (r.joinsRiver < 0 && r.v.back().level <= 0.0f) ++toSea;
        maxArea = std::max(maxArea, double(r.v.back().areaKm2));
        // Bed below the water surface along the channel.
        for (size_t i = 0; i + 1 < r.v.size(); i += 7) CHECK(t.height(r.v[i].n, r.v[i].e) < double(r.v[i].level) + 0.5);
    }
    std::printf("[world] rivers %zu, reaching the sea %d, largest basin %.1f km^2\n", w.rivers().size(), toSea, maxArea);
    CHECK(toSea >= 3);
    CHECK(maxArea > 30.0);
    // Trace receivers from a mountain cell: routing surface strictly descends to the sea.
    const auto& rcv = w.receivers();
    const GridSpec& g = t.grid();
    size_t i = size_t(g.size / 2) * size_t(g.size) + size_t(g.size - 30);
    int steps = 0;
    while (size_t(rcv[i]) != i && steps < 100000) { i = size_t(rcv[i]); ++steps; }
    CHECK(t.heights()[i] < 0.0f);
    // Slope statistics of land samples.
    int land = 0, gentle = 0, steep = 0;
    for (int r = 1; r < g.size - 1; ++r)
        for (int c = 1; c < g.size - 1; ++c) {
            if (t.at(r, c) <= 0.0f) continue;
            const double gn = (t.at(r + 1, c) - t.at(r - 1, c)) / (2 * g.dx), ge = (t.at(r, c + 1) - t.at(r, c - 1)) / (2 * g.dx);
            const double sl = deg(std::atan(std::hypot(gn, ge)));
            ++land; gentle += sl < 5.0; steep += sl > 30.0;
        }
    std::printf("[world] land slope: %.1f%% < 5 deg, %.1f%% > 30 deg\n", 100.0 * gentle / land, 100.0 * steep / land);
    CHECK(gentle > land / 10);
    CHECK(steep < land / 3);
}

TEST_CASE("landcover: proportions, beaches, snow/rock placement") {
    const World& w = defaultWorld().w;
    const auto& lc = w.terrain().landcover();
    double cnt[10] = {};
    for (uint8_t v : lc) cnt[v] += 1.0;
    const char* nm[] = {"water", "sand", "grass", "crop", "dirt", "asphalt", "forest", "rock", "urban", "snow"};
    std::printf("[world] landcover:");
    for (int i = 0; i < 10; ++i) { cnt[i] *= 100.0 / double(lc.size()); std::printf(" %s %.2f%%", nm[i], cnt[i]); }
    std::printf("\n");
    CHECK(cnt[0] > 5); CHECK(cnt[0] < 35);
    CHECK(cnt[1] > 0.3); CHECK(cnt[1] < 5);
    CHECK(cnt[2] > 15); CHECK(cnt[2] < 60);
    CHECK(cnt[3] > 3); CHECK(cnt[3] < 30);
    CHECK(cnt[4] < 15);
    CHECK(cnt[6] > 10); CHECK(cnt[6] < 50);
    CHECK(cnt[7] < 15);
    CHECK(cnt[8] > 0.005); CHECK(cnt[8] < 2);
    CHECK(cnt[9] < 5);
    const Heightfield& t = w.terrain();
    for (size_t i = 0; i < lc.size(); ++i) {
        const float h = t.heights()[i];
        if (lc[i] == uint8_t(Surface::Snow)) CHECK(h > 1500.0f);
        if (lc[i] == uint8_t(Surface::Sand)) CHECK(h < 5.0f);
        if (lc[i] == uint8_t(Surface::Water)) CHECK(t.water()[i] > kDry);
        if (h < 0.0f) CHECK(lc[i] == uint8_t(Surface::Water));
    }
}

TEST_CASE("villages, buildings, trees") {
    const World& w = defaultWorld().w;
    const Heightfield& t = w.terrain();
    REQUIRE(w.villages().size() >= 3);
    CHECK(w.villages().size() <= 5);
    for (size_t k = 0; k < w.villages().size(); ++k) {
        const Village& v = w.villages()[k];
        CHECK(v.buildingCount >= 10);
        CHECK(std::hypot(v.n, v.e) > 1500.0);
        double sl = 0;
        for (int i = 0; i < 16; ++i) {
            const double a = i * kPi / 8;
            const TerrainSample s = t.sample(v.n + 80 * std::cos(a), v.e + 80 * std::sin(a));
            sl = std::max(sl, deg(std::acos(-s.normal.z)));
        }
        CHECK(sl < 15.0);
        double dRiver = 1e9;
        for (const River& r : w.rivers())
            for (const RiverVertex& rv : r.v) dRiver = std::min(dRiver, std::hypot(rv.n - v.n, rv.e - v.e));
        CHECK(dRiver > 150.0);
        for (int b = v.firstBuilding; b < v.firstBuilding + v.buildingCount; ++b) {
            const Building& bd = w.buildings()[size_t(b)];
            CHECK(bd.village == k);
            CHECK(t.surface(bd.n, bd.e) == Surface::Urban);
            CHECK(bd.baseH <= float(t.height(bd.n, bd.e)) + 0.5f);
        }
    }
    int hangars = 0;
    for (const Building& b : w.buildings()) hangars += b.type == BuildingType::Hangar;
    CHECK(hangars == 2);
    REQUIRE(w.trees().size() > 50000);
    int inForest = 0, n = 0;
    for (size_t i = 0; i < w.trees().size(); i += 37) {
        const TreeInstance& tr = w.trees()[i];
        CHECK(tr.species <= uint8_t(TreeSpecies::Olive));
        CHECK(World::treeHeight(tr) >= 1.0);
        CHECK(World::treeHeight(tr) <= 40.0);
        const Surface s = t.surface(w.treeN(tr), w.treeE(tr));
        CHECK(s != Surface::Water);
        inForest += s == Surface::Forest;
        ++n;
    }
    CHECK(inForest > n / 2);
}

TEST_CASE("render export and binary cache") {
    const World& w = defaultWorld().w;
    const Heightfield& t = w.terrain();
    const RenderExport rx = buildRenderExport(w, 32);
    REQUIRE(rx.height16.size() == t.heights().size());
    double err = 0;
    for (size_t i = 0; i < rx.height16.size(); i += 101)
        err = std::max(err, std::fabs(double(rx.hMin) + double(rx.height16[i]) * double(rx.hScale) - double(t.heights()[i])));
    CHECK(err <= 0.51 * rx.hScale + 1e-3);
    for (size_t i = 0; i < rx.height16.size(); i += 997) {
        const double a = rx.normalNE[2 * i] / 127.0, b = rx.normalNE[2 * i + 1] / 127.0;
        CHECK(a * a + b * b < 1.0);
    }
    REQUIRE(rx.nodesPerSide.size() == 6);  // 32 -> 1 nodes per side for 1024 cells, leaf 32 cells
    CHECK(rx.nodesPerSide.back() == 1);
    float lo = 1e9f, hi = -1e9f;
    for (float v : t.heights()) { lo = std::min(lo, v); hi = std::max(hi, v); }
    CHECK(rx.minMax.back()[0] == lo);
    CHECK(rx.minMax.back()[1] == hi);
    CHECK(rx.landcover == &t.landcover());

    const char* path = "/tmp/trike_world_cache_test.bin";
    REQUIRE(w.save(path));
    World loaded;
    REQUIRE(World::load(path, w.config(), &loaded));
    CHECK(loaded.checksum() == w.checksum());
    CHECK(loaded.terrain().height(100.0, -200.0) == w.terrain().height(100.0, -200.0));
    WorldConfig other = w.config();
    other.seed += 1;
    CHECK_FALSE(World::load(path, other, &loaded));
    FILE* f = std::fopen(path, "r+b");
    REQUIRE(f);
    std::fseek(f, 4096, SEEK_SET);
    const int ch = std::fgetc(f);
    std::fseek(f, 4096, SEEK_SET);
    std::fputc(ch ^ 0x5a, f);
    std::fclose(f);
    CHECK_FALSE(World::load(path, w.config(), &loaded));
    std::remove(path);
}

TEST_CASE("world: invariants hold for other seeds") {
    for (uint64_t seed : {3ull, 11ull}) {
        WorldConfig cfg;
        cfg.seed = seed;
        GenStats st;
        const World w = World::generate(cfg, &st);
        const Heightfield& t = w.terrain();
        CHECK(w.villages().size() >= 3);
        CHECK(w.villages().size() <= 5);
        double lo = 1e9, hi = -1e9;
        for (double al = -300; al <= 300; al += 5)
            for (double ac = -15; ac <= 15; ac += 5) {
                hi = std::max(hi, t.height(ac, al));  // default wind 270 deg: runway along East
                lo = std::min(lo, t.height(ac, al));
            }
        CHECK(hi - lo < 0.2);
        int toSea = 0;
        for (const River& r : w.rivers()) {
            for (size_t i = 1; i < r.v.size(); ++i) CHECK(r.v[i].level <= r.v[i - 1].level);
            toSea += r.joinsRiver < 0 && r.v.back().level <= 0.0f;
        }
        CHECK(toSea >= 3);
        double cnt[10] = {};
        for (uint8_t v : t.landcover()) cnt[v] += 100.0 / double(t.landcover().size());
        CHECK(cnt[0] > 5); CHECK(cnt[0] < 35);
        CHECK(cnt[6] > 10); CHECK(cnt[6] < 50);
        CHECK(cnt[3] > 3);
        CHECK(w.memoryBytes() < 24u * 1024u * 1024u);
        std::printf("[world] seed %llu: gen %.0f ms, h max %.0f m, villages %zu, rivers %zu (%d to sea)\n",
                    static_cast<unsigned long long>(seed), st.msTotal, st.maxHeight, w.villages().size(),
                    w.rivers().size(), toSea);
    }
}
