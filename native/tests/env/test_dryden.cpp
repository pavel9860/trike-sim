#include "doctest/doctest.h"
#include "sim/env/dryden.h"
#include <cmath>
#include <initializer_list>
#include <cstdio>
#include <vector>

using namespace trike;

namespace {
double relErr(double a, double b) { return std::fabs(a - b) / std::fabs(b); }
// Running variance and lag-k autocovariance.
struct Stat {
    explicit Stat(int lag) : k(lag), buf(static_cast<size_t>(lag) + 1, 0.0) {}
    void add(double x) {
        buf[static_cast<size_t>(n % (k + 1))] = x;
        s += x; s2 += x * x; ++n;
        if (n > k) { sl += x * buf[static_cast<size_t>((n - 1 - k) % (k + 1))]; ++nl; }
    }
    double var() const { const double m = s / n; return s2 / n - m * m; }
    double rho() const { const double m = s / n; return (sl / nl - m * m) / var(); }
    int k; std::vector<double> buf; double s{}, s2{}, sl{}; long n{}, nl{};
};

// (1/pi) int_0^inf W^2 (1+3W^2) / ((1+W^2)^2 (1+k^2 W^2)) dW, W = tan(t), Simpson.
double rateSpectralIntegral(double k) {
    const int n = 200000;
    const double a = 0.0, b = 0.5 * kPi - 1e-9, h = (b - a) / n;
    auto f = [&](double t) {
        const double w = std::tan(t), c = std::cos(t);
        return w * w * (1 + 3 * w * w) / ((1 + w * w) * (1 + w * w) * (1 + k * k * w * w)) / (c * c);
    };
    double s = f(a) + f(b);
    for (int i = 1; i < n; ++i) s += f(a + i * h) * (i % 2 ? 4.0 : 2.0);
    return s * h / 3.0 / kPi;
}
}  // namespace

TEST_CASE("dryden: MIL-F-8785C scale lengths and intensities") {
    const DrydenScales s = DrydenTurbulence::lowAltitude(1000.0, 15.0 * kKt);
    CHECK(s.Lu == doctest::Approx(1000.0 * kFt).epsilon(1e-12));
    CHECK(s.Lw == doctest::Approx(1000.0 * kFt).epsilon(1e-12));
    CHECK(s.su == doctest::Approx(s.sw).epsilon(1e-12));
    CHECK(s.sw == doctest::Approx(1.5 * kKt).epsilon(1e-12));
    const DrydenScales t = DrydenTurbulence::lowAltitude(100.0, 15.0 * kKt);
    CHECK(t.Lu == doctest::Approx(100.0 / std::pow(0.177 + 0.0823, 1.2) * kFt).epsilon(1e-12));
    CHECK(t.su / t.sw == doctest::Approx(1.0 / std::pow(0.2593, 0.4)).epsilon(1e-12));
    CHECK(DrydenTurbulence::lowAltitude(2.0, 1.0).Lw == doctest::Approx(10.0 * kFt));  // 10 ft floor
    // Fig. 7 light (1e-2) at 2000 ft: 6.9 + (250/2000)*0.5 ft/s.
    CHECK(DrydenTurbulence::highAltitudeSigma(2000.0, 15.0 * kKt) == doctest::Approx(6.9625 * kFt).epsilon(1e-12));
    CHECK(DrydenTurbulence::highAltitudeSigma(5000.0, 30.0 * kKt) == doctest::Approx((10.6 - 0.5 / 3.0) * kFt).epsilon(1e-12));
    // p-gust RMS vs the 1.9 sw / sqrt(L b) approximation quoted in NASA CR-1998-206937.
    const double L = 1750 * kFt, b = 10.0;
    CHECK(relErr(DrydenTurbulence::sigmaP(1.0, L, b), 1.9 / std::sqrt(L * b)) < 0.05);
}

TEST_CASE("dryden: exact discrete channel has unit variance and Dryden autocorrelation at any step") {
    CHECK(relErr(DrydenTurbulence::rateVariance(0.7), rateSpectralIntegral(0.7)) < 1e-4);
    CHECK(relErr(DrydenTurbulence::rateVariance(3.0), rateSpectralIntegral(3.0)) < 1e-4);
    CHECK(relErr(DrydenTurbulence::rateVariance(0.05), rateSpectralIntegral(0.05)) < 1e-4);
    for (double delta : {0.004, 0.1, 1.0, 3.0}) {
        Rng rng(42);
        DrydenTurbulence::Chan c;
        DrydenTurbulence::stationaryChan(c, 0.7, rng);
        const int lag = delta < 1.0 ? static_cast<int>(std::lround(1.0 / delta)) : 1;
        Stat sy(lag), sr(1);
        const long n = delta < 0.05 ? 6000000 : 1500000;
        for (long i = 0; i < n; ++i) {
            double y, r;
            DrydenTurbulence::stepChan(c, delta, 0.7, rng, y, r);
            sy.add(y); sr.add(r);
        }
        const double xi = lag * delta;
        const double rhoA = (1.0 - 0.5 * xi) * std::exp(-xi);
        std::printf("chan delta=%.3f var=%.4f rho(%.2f)=%.4f (analytic %.4f) rateVar=%.4f (analytic %.4f)\n", delta,
                    sy.var(), xi, sy.rho(), rhoA, sr.var(), DrydenTurbulence::rateVariance(0.7));
        CHECK(relErr(sy.var(), 1.0) < 0.03);
        CHECK(std::fabs(sy.rho() - rhoA) < 0.02);
        CHECK(relErr(sr.var(), DrydenTurbulence::rateVariance(0.7)) < 0.05);
    }
}

TEST_CASE("dryden: low-altitude u, v, w, p, q, r statistics (h = 100 ft, light, V = 60 m/s)") {
    const double V = 60.0, h = 100.0 * kFt, w20 = 15.0 * kKt, dt = 1.0 / 30.0, b = 10.0;
    const DrydenScales s = DrydenTurbulence::lowAltitude(100.0, w20);
    DrydenTurbulence d;
    d.reset(7, b);
    const int ku = static_cast<int>(std::lround(s.Lu / (V * dt))), kw = static_cast<int>(std::lround(s.Lw / (V * dt)));
    Stat su(ku), sv(ku), sw(kw), sp(1), sq(1), sr(1);
    double cq = 0.0, prevW = 0.0;
    const long n = 3000000;
    for (long i = 0; i < n; ++i) {
        const GustOutput g = d.step(V, h, w20, 0.0, Quat{}, dt);
        su.add(g.velNed.x); sv.add(g.velNed.y); sw.add(g.velNed.z);
        sp.add(g.ratesBody.x); sq.add(g.ratesBody.y); sr.add(g.ratesBody.z);
        cq += g.ratesBody.y * (g.velNed.z - prevW);
        prevW = g.velNed.z;
    }
    const double xu = ku * V * dt / s.Lu, xw = kw * V * dt / s.Lw;
    const double sqA = s.sw / s.Lw * std::sqrt(DrydenTurbulence::rateVariance(4.0 * b / (kPi * s.Lw)));
    const double srA = s.sv / s.Lv * std::sqrt(DrydenTurbulence::rateVariance(3.0 * b / (kPi * s.Lv)));
    std::printf("low-alt sigma u %.4f/%.4f v %.4f/%.4f w %.4f/%.4f (sample/spec)\n", std::sqrt(su.var()), s.su,
                std::sqrt(sv.var()), s.sv, std::sqrt(sw.var()), s.sw);
    std::printf("low-alt rho_u(L/V)=%.4f (%.4f) rho_w(L/V)=%.4f (%.4f)\n", su.rho(), std::exp(-xu), sw.rho(),
                (1 - 0.5 * xw) * std::exp(-xw));
    std::printf("low-alt sigma p %.5f/%.5f q %.5f/%.5f r %.5f/%.5f rad/s\n", std::sqrt(sp.var()),
                DrydenTurbulence::sigmaP(s.sw, s.Lw, b), std::sqrt(sq.var()), sqA, std::sqrt(sr.var()), srA);
    CHECK(relErr(su.var(), s.su * s.su) < 0.05);
    CHECK(relErr(sv.var(), s.sv * s.sv) < 0.05);
    CHECK(relErr(sw.var(), s.sw * s.sw) < 0.05);
    CHECK(std::fabs(su.rho() - std::exp(-xu)) < 0.02);
    CHECK(std::fabs(sw.rho() - (1 - 0.5 * xw) * std::exp(-xw)) < 0.02);
    CHECK(relErr(sp.var(), std::pow(DrydenTurbulence::sigmaP(s.sw, s.Lw, b), 2)) < 0.05);
    CHECK(relErr(sq.var(), sqA * sqA) < 0.05);
    CHECK(relErr(sr.var(), srA * srA) < 0.05);
    CHECK(cq < 0.0);  // q_air = -dw/dx: opposite sign to the w increment along the path
}

TEST_CASE("dryden: variance independent of dt (1/500 .. 1/30) and of airspeed, V -> 0 is finite") {
    const double h = 100.0 * kFt, w20 = 15.0 * kKt;
    const DrydenScales s = DrydenTurbulence::lowAltitude(100.0, w20);
    for (double dt : {1.0 / 500.0, 1.0 / 30.0})
        for (double V : {15.0, 60.0}) {
            DrydenTurbulence d;
            d.reset(11, 10.0);
            Stat sw(1);
            const long n = static_cast<long>(4000.0 * s.Lw / V / dt);
            for (long i = 0; i < n; ++i) sw.add(d.step(V, h, w20, 0.3, Quat{}, dt).velNed.z);
            std::printf("dt=%.4f V=%.0f sigma_w %.4f (spec %.4f) n=%ld\n", dt, V, std::sqrt(sw.var()), s.sw, n);
            CHECK(relErr(sw.var(), s.sw * s.sw) < 0.05);
        }
    DrydenTurbulence d;
    d.reset(3, 10.0);
    Stat sw(1);
    bool finite = true;
    for (long i = 0; i < 400000; ++i) {
        const GustOutput g = d.step(0.0, h, w20, 0.0, Quat{}, 1.0 / 30.0);
        finite = finite && std::isfinite(g.velNed.z) && std::isfinite(g.ratesBody.y);
        sw.add(g.velNed.z);
    }
    CHECK(finite);
    CHECK(relErr(sw.var(), s.sw * s.sw) < 0.2);
}

TEST_CASE("dryden: medium/high altitude body axes and 1000-2000 ft blend") {
    const double w20 = 15.0 * kKt, V = 60.0, dt = 0.25;
    const Quat q = Quat::fromEuler(0.3, -0.2, 1.1);
    for (double hFt : {5000.0, 1500.0}) {
        DrydenTurbulence d;
        d.reset(5, 10.0);
        Stat sx(1), sy(1), sz(1);
        for (long i = 0; i < 2000000; ++i) {
            const GustOutput g = d.step(V, hFt * kFt, w20, 0.0, q, dt);
            sx.add(g.velNed.x); sy.add(g.velNed.y); sz.add(g.velNed.z);
        }
        const double sig = hFt > 2000 ? DrydenTurbulence::highAltitudeSigma(hFt, w20)
                                      : lerp(0.1 * w20, DrydenTurbulence::highAltitudeSigma(2000.0, w20), 0.5);
        std::printf("h=%.0f ft sigma NED %.4f %.4f %.4f expected %.4f\n", hFt, std::sqrt(sx.var()),
                    std::sqrt(sy.var()), std::sqrt(sz.var()), sig);
        CHECK(relErr(sx.var(), sig * sig) < 0.05);
        CHECK(relErr(sy.var(), sig * sig) < 0.05);
        CHECK(relErr(sz.var(), sig * sig) < 0.05);
    }
}

TEST_CASE("dryden: deterministic for a seed") {
    DrydenTurbulence a, b;
    a.reset(99, 10.0); b.reset(99, 10.0);
    bool same = true;
    for (int i = 0; i < 20000; ++i) {
        const double h = 100.0 + 0.1 * i;
        const GustOutput x = a.step(30.0, h, 8.0, 0.2, Quat{}, 1.0 / 240.0);
        const GustOutput y = b.step(30.0, h, 8.0, 0.2, Quat{}, 1.0 / 240.0);
        same = same && x.velNed.x == y.velNed.x && x.velNed.z == y.velNed.z && x.ratesBody.y == y.ratesBody.y;
    }
    CHECK(same);
}
