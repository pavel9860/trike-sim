#include "doctest/doctest.h"
#include "input/one_euro.h"
#include "core/math.h"
#include "core/rng.h"

#include <cmath>
#include <complex>
#include <cstdio>

using namespace trike;
using namespace trike::input;

namespace {
// Steady-state amplitude ratio of a sinusoid through the filter (fit over the last whole periods).
double sineGain(OneEuroFilter f, double fs, double freq, double amp) {
    const double te = 1.0 / fs;
    const int n = static_cast<int>(fs * 30.0);
    const int start = n - static_cast<int>(fs * 10.0);
    double sc = 0, ss = 0;
    for (int i = 0; i < n; ++i) {
        const double ph = 2 * kPi * freq * i * te;
        const double y = f.filter(amp * std::sin(ph), te);
        if (i >= start) { sc += y * std::cos(ph); ss += y * std::sin(ph); }
    }
    const double m = n - start;
    return 2.0 * std::sqrt(sc * sc + ss * ss) / m / amp;
}
double t90(OneEuroFilter f, double fs, double step) {
    const double te = 1.0 / fs;
    f.filter(0.0, te);
    for (int i = 0; i < 50; ++i) f.filter(0.0, te);
    for (int i = 1; i < 10000; ++i)
        if (f.filter(step, te) >= 0.9 * step) return i * te;
    return 1e9;
}
double noiseRatio(OneEuroFilter f, double fs, double sigma, uint64_t seed) {
    Rng r(seed);
    const double te = 1.0 / fs;
    double s2in = 0, s2out = 0;
    const int n = static_cast<int>(fs * 60);
    for (int i = 0; i < n; ++i) {
        const double x = sigma * r.gauss();
        const double y = f.filter(x, te);
        if (i > fs * 5) { s2in += x * x; s2out += y * y; }
    }
    return std::sqrt(s2out / s2in);
}
}  // namespace

TEST_CASE("one-euro with beta=0 is the paper's first-order low-pass: alpha and -3 dB at fc") {
    // Eq. 4-6: alpha = 1/(1+tau/Te), tau = 1/(2 pi fc). fc = 2 Hz, Te = 5 ms -> alpha = 0.05911.
    CHECK(LowPass1::alpha(2.0, 0.005) == doctest::Approx(1.0 / (1.0 + 1.0 / (2 * kPi * 2.0) / 0.005)).epsilon(1e-12));
    for (double fs : {100.0, 200.0}) {
        OneEuroFilter f({2.0, 0.0, 1.0});
        const double g = sineGain(f, fs, 2.0, 0.1);
        const double a = LowPass1::alpha(2.0, 1.0 / fs);
        const std::complex<double> z = std::polar(1.0, -2 * kPi * 2.0 / fs);
        const double exact = a / std::abs(1.0 - (1.0 - a) * z);
        std::printf("[input] LPF fc=2Hz fs=%.0f: gain at fc %.4f (analytic %.4f, 1/sqrt2 = 0.7071)\n", fs, g, exact);
        CHECK(std::fabs(g / exact - 1.0) < 0.002);
        CHECK(std::fabs(g * std::sqrt(2.0) - 1.0) < 0.04);
        CHECK(sineGain(f, fs, 0.1, 0.1) > 0.99);
        CHECK(sineGain(f, fs, 20.0, 0.1) < 0.15);
    }
}

TEST_CASE("one-euro defaults: step lag far below fixed low-pass, stationary jitter strongly reduced") {
    const OneEuroParams def{};
    for (double fs : {100.0, 200.0}) {
        const double lagEuro = t90(OneEuroFilter(def), fs, 0.3);
        const double lagLpf = t90(OneEuroFilter({def.minCutoffHz, 0.0, 1.0}), fs, 0.3);
        const double nr = noiseRatio(OneEuroFilter(def), fs, 0.003, 11);
        const double nrLpf = noiseRatio(OneEuroFilter({def.minCutoffHz, 0.0, 1.0}), fs, 0.003, 11);
        std::printf("[input] fs=%.0f Hz: 90%% rise for 0.3 rad step: 1euro %.1f ms vs LPF(%.1f Hz) %.1f ms; "
                    "noise sigma ratio 1euro %.3f, LPF %.3f\n", fs, lagEuro * 1e3, def.minCutoffHz, lagLpf * 1e3, nr, nrLpf);
        // LPF T90: smallest n with 1-(1-alpha)^n >= 0.9 (continuous limit ln(10) tau = 244 ms); 1euro must be < 1/3.
        const double aL = LowPass1::alpha(def.minCutoffHz, 1.0 / fs);
        CHECK(std::fabs(lagLpf - std::ceil(std::log(0.1) / std::log(1.0 - aL)) / fs) < 1e-9);
        CHECK(lagEuro < lagLpf / 3.0);
        CHECK(lagEuro < 0.08);
        CHECK(nr < 0.30);       // >= 10 dB jitter reduction at rest
        CHECK(nr < nrLpf * 1.6);
    }
}

TEST_CASE("one-euro: derivative uses previous filtered value; cutoff adapts; bad dt ignored; determinism") {
    OneEuroFilter f({1.0, 2.0, 1.0});
    CHECK(f.filter(1.0, 0.01) == 1.0);           // first sample passes through
    const double y = f.filter(1.0, 0.0);         // dt <= 0: unchanged
    CHECK(y == 1.0);
    CHECK(f.filter(2.0, -1.0) == 1.0);
    // Second valid sample: dx = (2 - 1)/0.01 = 100; edx = a_d*100; fc = 1 + 2*edx.
    const double ad = LowPass1::alpha(1.0, 0.01);
    const double fc = 1.0 + 2.0 * ad * 100.0;
    const double expect = 1.0 + LowPass1::alpha(fc, 0.01) * (2.0 - 1.0);
    CHECK(f.filter(2.0, 0.01) == doctest::Approx(expect).epsilon(1e-12));
    CHECK(f.lastCutoffHz() == doctest::Approx(fc).epsilon(1e-12));
    CHECK(noiseRatio(OneEuroFilter(), 200, 0.01, 5) == noiseRatio(OneEuroFilter(), 200, 0.01, 5));
}
