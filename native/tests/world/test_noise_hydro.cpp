#include <chrono>
#include <cmath>
#include <cstdio>
#include <vector>
#include "core/noise.h"
#include "core/rng.h"
#include "doctest/doctest.h"
#include "world/detmath.h"
#include "world/hydrology.h"

using namespace trike;

TEST_CASE("noise: simplex range, moments, determinism, Lipschitz bound") {
    Noise2D a(42), b(42), c(43);
    Rng rng(1);
    double s = 0, s2 = 0, mn = 1e9, mx = -1e9;
    int diff = 0;
    const int n = 400000;
    for (int i = 0; i < n; ++i) {
        const double x = rng.uniform(-500, 500), y = rng.uniform(-500, 500);
        const double v = a.simplex(x, y);
        CHECK_EQ(v, b.simplex(x, y));
        if (v != c.simplex(x, y)) ++diff;
        s += v; s2 += v * v; mn = std::min(mn, v); mx = std::max(mx, v);
        // Gradient bound: |grad| of 70 * sum t^4 (g.d) over 3 corners is < 8 per unit (measured ~4).
        const double d = 1e-3;
        CHECK(std::fabs(a.simplex(x + d, y) - v) < 8.0 * d);
    }
    CHECK(diff > n * 9 / 10);
    CHECK(mn > -1.05);
    CHECK(mx < 1.05);
    CHECK(std::fabs(s / n) < 0.01);
    const double sd = std::sqrt(s2 / n);
    CHECK(sd > 0.15);
    CHECK(sd < 0.5);
    std::printf("[noise] simplex range [%.3f, %.3f], sd %.3f\n", mn, mx, sd);
}

TEST_CASE("noise: fbm / ridged / warp ranges and timing") {
    Noise2D nz(7);
    Rng rng(2);
    double rmax = 0;
    for (int i = 0; i < 100000; ++i) {
        const double x = rng.uniform(-100, 100), y = rng.uniform(-100, 100);
        const double f = nz.fbm(x, y, 6);
        CHECK(f >= -1.05);
        CHECK(f <= 1.05);
        const double r = nz.ridged(x, y, 7, 2.0, 0.5, 1.0, 2.0);
        CHECK(r >= 0.0);
        CHECK(r <= 2.0);  // sum 0.5^i * offset^2 < 2
        rmax = std::max(rmax, r);
        const double w = nz.warpedFbm(x, y, 5, 1.4);
        CHECK(w >= -1.05);
        CHECK(w <= 1.05);
    }
    CHECK(rmax > 0.8);
    const int n = 2000000;
    double acc = 0;
    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < n; ++i) acc += nz.simplex(i * 0.0137, i * 0.0071);
    const double ns = std::chrono::duration<double, std::nano>(std::chrono::steady_clock::now() - t0).count() / n;
    std::printf("[noise] simplex %.1f ns/call (acc %.3f)\n", ns, acc);
    CHECK(ns < 200.0);
}

TEST_CASE("detmath: deterministic sin/cos/atan match libm") {
    double es = 0, ea = 0;
    for (int i = -20000; i <= 20000; ++i) {
        const double a = i * 0.00314159;
        double s, c;
        wdet::sinCos(a, &s, &c);
        es = std::max(es, std::max(std::fabs(s - std::sin(a)), std::fabs(c - std::cos(a))));
        const double x = std::fabs(i) * 0.001;
        ea = std::max(ea, std::fabs(wdet::atanPos(x) - std::atan(x)));
    }
    CHECK(es < 1e-10);
    CHECK(ea < 1e-10);
}

namespace {
hydro::Grid grid(int n, double dx) {
    hydro::Grid g;
    g.w = n; g.h = n; g.dx = dx;
    return g;
}
bool hasLower(const hydro::Grid& g, const std::vector<float>& z, int r, int c) {
    for (int k = 0; k < 8; ++k) {
        const int rr = r + hydro::kDr[k], cc = c + hydro::kDc[k];
        if (rr < 0 || cc < 0 || rr >= g.h || cc >= g.w) continue;
        if (z[size_t(rr * g.w + cc)] < z[size_t(r * g.w + c)]) return true;
    }
    return false;
}
}  // namespace

TEST_CASE("hydro: priority-flood removes every pit (with and without jitter)") {
    const int n = 64;
    const auto g = grid(n, 10.0);
    Noise2D nz(3);
    for (float jitter : {0.0f, 0.5f}) {
        std::vector<float> z(g.count());
        std::vector<uint8_t> out(g.count(), 0);
        for (int r = 0; r < n; ++r)
            for (int c = 0; c < n; ++c) {
                z[size_t(r * n + c)] = static_cast<float>(c * 0.5 + 20.0 * nz.fbm(r / 9.0, c / 9.0, 3));
                if (c == 0) out[size_t(r * n + c)] = 1;
            }
        const std::vector<float> z0 = z;
        const size_t raised = hydro::priorityFloodFill(g, z, out, jitter, 9);
        CHECK(raised > 0);
        for (int r = 0; r < n; ++r)
            for (int c = 1; c < n; ++c) {
                CHECK(z[size_t(r * n + c)] >= z0[size_t(r * n + c)]);
                CHECK(hasLower(g, z, r, c));
            }
    }
}

TEST_CASE("hydro: drainage area conservation, topological stack, steady-state slope-area law") {
    const int n = 80;
    const double dx = 20.0;
    const auto g = grid(n, dx);
    Noise2D nz(5);
    std::vector<float> z(g.count());
    std::vector<uint8_t> out(g.count(), 0);
    for (int r = 0; r < n; ++r)
        for (int c = 0; c < n; ++c) {
            z[size_t(r * n + c)] = static_cast<float>(c * 2.0 + 30.0 * nz.fbm(r / 15.0, c / 15.0, 4));
            if (c == 0) out[size_t(r * n + c)] = 1;
        }
    hydro::priorityFloodFill(g, z, out, 0.5f, 1);
    hydro::FlowGraph f;
    std::vector<int32_t> scr;
    hydro::computeFlow(g, z, out, f, scr, 77);
    std::vector<int> pos(g.count());
    for (size_t k = 0; k < f.stack.size(); ++k) pos[size_t(f.stack[k])] = int(k);
    double outA = 0;
    for (size_t i = 0; i < g.count(); ++i) {
        if (size_t(f.rcv[i]) == i) {
            CHECK(out[i] == 1);  // no pits after the fill
            outA += f.area[i];
        } else {
            CHECK(pos[size_t(f.rcv[i])] < pos[i]);
            CHECK(z[size_t(f.rcv[i])] < z[i]);
        }
    }
    CHECK(outA == doctest::Approx(double(g.count()) * dx * dx).epsilon(1e-5));
    // Steady state of the stream-power law: S = ks A^-1/2 (Flint 1974), capped at smax, along every receiver link.
    std::vector<float> ks(g.count(), 30.0f), sm(g.count(), 0.6f), sb(g.count(), 0.0f), b(g.count(), 0.0f);
    hydro::steadyState(f, z, out, ks, sm, sb, b, -1e9);
    for (size_t i = 0; i < g.count(); ++i) {
        if (size_t(f.rcv[i]) == i) continue;
        const double s = (double(z[i]) - double(z[size_t(f.rcv[i])])) / f.dist[i];
        const double expect = std::min(30.0 / std::sqrt(double(f.area[i])), 0.6);
        CHECK(s == doctest::Approx(expect).epsilon(1e-3));
    }
    // Implicit stream-power step (Braun & Willett 2013 eq. 8) for one link, and talus limit.
    std::vector<float> z2 = z;
    hydro::streamPowerStep(f, z2, out, 1e-3);
    for (size_t k = 0; k < f.stack.size(); ++k) {
        const size_t i = size_t(f.stack[k]), r = size_t(f.rcv[i]);
        if (r == i) continue;
        const double F = 1e-3 * std::sqrt(double(f.area[i])) / f.dist[i];
        CHECK(double(z2[i]) == doctest::Approx((double(z[i]) + F * double(z2[r])) / (1.0 + F)).epsilon(1e-6));
        CHECK(z2[i] >= z2[r]);
    }
    std::vector<float> lim(g.count(), 0.2f);
    hydro::talusLimit(g, z2, out, lim, 2);
    for (int r = 0; r < n; ++r)
        for (int c = 1; c < n; ++c)
            for (int k = 0; k < 8; ++k) {
                const int rr = r + hydro::kDr[k], cc = c + hydro::kDc[k];
                if (rr < 0 || cc < 0 || rr >= n || cc >= n) continue;
                const double L = (k & 1) ? dx * std::sqrt(2.0) : dx;
                CHECK(double(z2[size_t(r * n + c)]) - double(z2[size_t(rr * n + cc)]) <= 0.2 * L + 1e-3);
            }
}
