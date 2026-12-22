#include <algorithm>
#include <chrono>
#include <initializer_list>
#include <cmath>
#include <cstdio>
#include <cstring>
#include "doctest/doctest.h"
#include "render/sky/atmosphere.h"

using namespace trike;
using namespace trike::render;

namespace {
const Atmosphere& earth() {
    static Atmosphere a = [] {
        Atmosphere x;
        x.init(AtmosphereParams{});
        return x;
    }();
    return a;
}
}  // namespace

TEST_CASE("atmosphere: zenith transmittance matches analytic optical depth (Hillaire 2020 Table 1)") {
    const AtmosphereParams p;
    const float Rg = p.bottomRadius, Rt = p.topRadius;
    const float top = Rt - Rg;
    // tau = sigma_R H_R (1 - e^-100/H_R) + sigma_Mext H_M (1 - e^-100/H_M) + sigma_O * 15 km (tent area)
    const float fr = p.rayleighScaleHeight * (1.0f - std::exp(-top / p.rayleighScaleHeight));
    const float fm = p.mieScaleHeight * (1.0f - std::exp(-top / p.mieScaleHeight));
    const Vec3f tau = p.rayleighScattering * fr + Vec3f{1, 1, 1} * ((p.mieScattering + p.mieAbsorption) * fm) +
                      p.ozoneAbsorption * p.ozoneHalfWidth;
    const Vec3f T = earth().transmittanceExact(Rg, 1.0f, 2000);
    CHECK(T.x == doctest::Approx(std::exp(-tau.x)).epsilon(5e-4));
    CHECK(T.y == doctest::Approx(std::exp(-tau.y)).epsilon(5e-4));
    CHECK(T.z == doctest::Approx(std::exp(-tau.z)).epsilon(5e-4));
    const Vec3f Tl = earth().transmittance(Rg, 1.0f);
    CHECK(Tl.x == doctest::Approx(T.x).epsilon(0.005));
    CHECK(Tl.z == doctest::Approx(T.z).epsilon(0.005));
    MESSAGE("zenith T(sea level) = " << T.x << ", " << T.y << ", " << T.z);
    // Rayleigh optical depth at 550 nm: Bucholtz (1995) 0.0973; model's green channel (Table 1 coefficient).
    const float tauR550 = p.rayleighScattering.y * fr;
    CHECK(tauR550 == doctest::Approx(0.0973).epsilon(0.15));
    // Physical ordering: blue attenuated most, and transmittance rises with altitude.
    CHECK(T.z < T.y);
    CHECK(T.y < T.x);
    CHECK(earth().transmittance(Rg + 3.0f, 1.0f).z > T.z);
}

TEST_CASE("atmosphere: grazing optical depth follows the Chapman function and Kasten-Young air mass") {
    AtmosphereParams p;
    p.mieScattering = p.mieAbsorption = 0.0f;
    p.ozoneAbsorption = {0, 0, 0};
    Atmosphere a;
    LutConfig cfg;
    cfg.msSize = 8;  // MS LUT unused here
    a.init(p, cfg);
    const float Rg = p.bottomRadius;
    const double tauZ = -std::log(double(a.transmittanceExact(Rg, 1.0f, 4000).y));
    const double tauH = -std::log(double(a.transmittanceExact(Rg, 0.0f, 20000).y));
    const double x = double(Rg) / double(p.rayleighScaleHeight);
    const double chapman = std::sqrt(kPi * x / 2.0) * (1.0 + 1.0 / (8.0 * x));  // grazing asymptotic
    MESSAGE("horizon/zenith optical depth = " << tauH / tauZ << " (Chapman " << chapman << ")");
    CHECK(tauH / tauZ == doctest::Approx(chapman).epsilon(0.01));
    const double tauHl = -std::log(double(a.transmittance(Rg, 0.0f).y));
    CHECK(tauHl / tauZ == doctest::Approx(chapman).epsilon(0.03));
    // Kasten & Young (1989) relative air mass at 2 deg elevation (z = 88 deg) = 19.4 for the real atmosphere.
    const double z = 88.0;
    const double ky = 1.0 / (std::cos(z * kDeg) + 0.50572 * std::pow(96.07995 - z, -1.6364));
    const double tau2 = -std::log(double(a.transmittanceExact(Rg, float(std::cos(z * kDeg)), 8000).y));
    MESSAGE("air mass at 2 deg: model " << tau2 / tauZ << ", Kasten-Young " << ky);
    CHECK(tau2 / tauZ == doctest::Approx(ky).epsilon(0.08));
}

TEST_CASE("atmosphere: transmittance LUT parameterisation round-trips and LUT matches exact") {
    const Atmosphere& a = earth();
    const float Rg = a.params().bottomRadius;
    for (float r : {Rg + 0.01f, Rg + 2.0f, Rg + 30.0f, Rg + 90.0f})
        for (float mu : {1.0f, 0.5f, 0.1f, 0.0f}) {
            float u, v, r2, mu2;
            a.transmittanceUv(r, mu, u, v);
            a.transmittanceRMu(u, v, r2, mu2);
            CHECK(r2 == doctest::Approx(r).epsilon(1e-5));
            CHECK(mu2 == doctest::Approx(mu).epsilon(2e-3));
            const Vec3f e = a.transmittanceExact(r, mu, 400), l = a.transmittance(r, mu);
            CHECK(l.z == doctest::Approx(e.z).epsilon(0.02));
        }
}

TEST_CASE("atmosphere: multiple-scattering LUT is finite, positive and sub-critical (f_ms < 1)") {
    const auto& ms = earth().multiScatteringLut();
    float mn = 1e30f, mx = 0.0f;
    for (size_t i = 0; i < ms.size(); i += 4)
        for (int c = 0; c < 3; ++c) {
            CHECK(std::isfinite(ms[i + size_t(c)]));
            mn = std::min(mn, ms[i + size_t(c)]);
            mx = std::max(mx, ms[i + size_t(c)]);
        }
    CHECK(mn >= 0.0f);
    CHECK(mx < 1.0f);
    const float Rg = earth().params().bottomRadius;
    // Sun above horizon => more multiple scattering than deep night; blue > red at sea level.
    const Vec3f day = earth().multipleScattering(Rg + 0.5f, 0.8f), night = earth().multipleScattering(Rg + 0.5f, -0.6f);
    CHECK(day.z > night.z * 5.0f);
    CHECK(day.z > day.x);
    MESSAGE("Psi_ms(0.5 km, muS=0.8) = " << day.x << ", " << day.y << ", " << day.z);
}

TEST_CASE("atmosphere: sky colour at noon is blue, low sun reddens (physical behaviour)") {
    const Atmosphere& a = earth();
    const float r = a.params().bottomRadius + 0.5f;
    const Vec3f up{0, 1, 0};
    const Vec3f s60 = sunDirectionFromAngles(float(60 * kDeg), 0.0f);
    const Vec3f s2 = sunDirectionFromAngles(float(2 * kDeg), 0.0f);
    const Vec3f zen60 = a.integrate(r, up, s60, 64, 1e9f, false);
    const float br = zen60.z / zen60.x;
    MESSAGE("zenith sky radiance (sun 60 deg) rgb = " << zen60.x << ", " << zen60.y << ", " << zen60.z << "  B/R = " << br);
    CHECK(br > 1.8f);
    CHECK(br < 6.0f);
    // Zenith luminance per unit solar illuminance: clear-sky zenith ~ 2-10 kcd/m2 at ~100 klx.
    const float zl = luminance(zen60) * kSolarIlluminanceLux;
    MESSAGE("zenith luminance (sun 60 deg) = " << zl << " cd/m2");
    CHECK(zl > 1000.0f);
    CHECK(zl < 15000.0f);
    // Direct sun: red/blue transmittance ratio grows strongly at low elevation.
    const Vec3f t60 = a.transmittance(r, s60.y), t2 = a.transmittance(r, s2.y);
    CHECK(t60.x / t60.z < 1.6f);
    CHECK(t2.x / t2.z > 3.0f);
    MESSAGE("sun T red/blue: 60 deg " << t60.x / t60.z << ", 2 deg " << t2.x / t2.z);
    // Horizon sky toward a 2-deg sun is redder than the anti-solar horizon.
    const Vec3f toward = a.integrate(r, normalize(Vec3f{s2.x, 0.05f, s2.z}), s2, 64, 1e9f, false);
    const Vec3f away = a.integrate(r, normalize(Vec3f{-s2.x, 0.05f, -s2.z}), s2, 64, 1e9f, false);
    CHECK(toward.x / toward.z > away.x / away.z);
    CHECK(toward.x / toward.z > 0.8f);
}

TEST_CASE("atmosphere: multiple scattering adds a plausible fraction of sky luminance") {
    const Atmosphere& a = earth();
    const float r = a.params().bottomRadius + 0.5f;
    const Vec3f up{0, 1, 0};
    for (float elevDeg : {60.0f, 10.0f}) {
        const Vec3f s = sunDirectionFromAngles(elevDeg * float(kDeg), 0.0f);
        const Vec3f total = a.integrate(r, up, s, 64, 1e9f, false);
        // Remove the MS term by integrating with a zero MS LUT.
        AtmosphereParams p;
        LutConfig cfg;
        Atmosphere noMs;
        noMs.init(p, cfg);
        auto& msLut = const_cast<std::vector<float>&>(noMs.multiScatteringLut());
        std::fill(msLut.begin(), msLut.end(), 0.0f);
        const Vec3f single = noMs.integrate(r, up, s, 64, 1e9f, false);
        const float share = 1.0f - luminance(single) / luminance(total);
        MESSAGE("MS share of zenith luminance, sun " << elevDeg << " deg: " << share);
        CHECK(share > 0.03f);
        CHECK(share < 0.6f);
    }
}

TEST_CASE("atmosphere: sun position (Duffie & Beckman example 1.6.2 and equinox noon)") {
    // Equinox (n = 81 => declination 0): noon elevation = 90 deg - latitude, sun due South.
    const Vec3f s = sunDirection(40.0 * kDeg, 81, 12.0);
    CHECK(std::asin(s.y) / kDeg == doctest::Approx(50.0).epsilon(1e-4));
    CHECK(s.z > 0.6f);
    CHECK(std::fabs(s.x) < 1e-4f);
    // phi = 43 deg, Feb 13 (n = 44), 9:30 solar time: theta_z = 66.5 deg, gamma_s = -40.0 deg (east of south).
    const Vec3f a = sunDirection(43.0 * kDeg, 44, 9.5);
    CHECK(std::acos(a.y) / kDeg == doctest::Approx(66.5).epsilon(0.005));
    CHECK(std::atan2(-a.x, a.z) / kDeg == doctest::Approx(-40.0).epsilon(0.01));
    // Jul 1 (n = 182), 18:30: theta_z = 79.6 deg, gamma_s = 112.0 deg.
    const Vec3f b = sunDirection(43.0 * kDeg, 182, 18.5);
    CHECK(std::acos(b.y) / kDeg == doctest::Approx(79.6).epsilon(0.005));
    CHECK(std::atan2(-b.x, b.z) / kDeg == doctest::Approx(112.0).epsilon(0.005));
    const Vec3f e = sunDirectionFromAngles(0.0f, float(kPi / 2));
    CHECK(e.x == doctest::Approx(1.0));
}

TEST_CASE("atmosphere: sky-view parameterisation round trip, determinism, CPU LUT timings") {
    const float Rg = 6360.0f, r = Rg + 1.0f;
    for (float vz : {0.99f, 0.5f, 0.05f, -0.01f, -0.3f, -0.9f})
        for (float lv : {1.0f, 0.3f, -0.7f}) {
            const float rho = std::sqrt(r * r - Rg * Rg);
            const bool ground = vz < 0.0f && r * r * (vz * vz - 1.0f) + Rg * Rg >= 0.0f;
            (void)rho;
            float u, v, vz2, lv2;
            Atmosphere::skyViewDirToUv(ground, vz, lv, r, Rg, u, v);
            Atmosphere::skyViewUvToDir(u, v, r, Rg, vz2, lv2);
            CHECK(vz2 == doctest::Approx(vz).epsilon(2e-3));
            CHECK(lv2 == doctest::Approx(lv).epsilon(2e-3));
        }
    Atmosphere a, b;
    a.init(AtmosphereParams{});
    b.init(AtmosphereParams{});
    CHECK(std::memcmp(a.transmittanceLut().data(), b.transmittanceLut().data(), a.transmittanceLut().size() * 4) == 0);
    CHECK(std::memcmp(a.multiScatteringLut().data(), b.multiScatteringLut().data(), a.multiScatteringLut().size() * 4) == 0);
    std::vector<float> sv;
    LutConfig mobile;
    mobile.skyW = 96; mobile.skyH = 50; mobile.skySteps = 12;
    Atmosphere m;
    m.init(AtmosphereParams{}, mobile);
    const auto t0 = std::chrono::steady_clock::now();
    m.computeSkyView(Rg + 0.5f, 0.5f, sv);
    const double skyMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    std::vector<float> ap;
    const auto t1 = std::chrono::steady_clock::now();
    m.computeAerialPerspective(Rg + 0.5f, sunDirectionFromAngles(0.5f, 0.0f), {0, 0, -1}, {1, 0, 0}, {0, 1, 0}, 0.9f,
                               0.5f, ap);
    const double apMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t1).count();
    float il = 0, is = 0;
    const auto t2 = std::chrono::steady_clock::now();
    m.illuminance(Rg + 0.5f, sunDirectionFromAngles(0.5f, 0.0f), &il, &is);
    const double illMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t2).count();
    std::printf("CPU (host, -O2): transmittance LUT 256x64x40 %.2f ms | multi-scattering LUT 32x32x64x20 %.2f ms | "
                "sky-view 96x50x12 %.2f ms | aerial 32x32x16 %.2f ms | illuminance %.2f ms\n",
                a.transmittanceMs(), a.multiScatteringMs(), skyMs, apMs, illMs);
    CHECK(a.transmittanceMs() < 2000.0);
    CHECK(a.multiScatteringMs() < 5000.0);
    // Clear-sky horizontal illuminance at 30 deg sun: direct ~ 0.4-0.5, diffuse/direct ~ 0.1-0.3.
    MESSAGE("illuminance per unit E_sun at sun 28.6 deg: direct " << il << " sky " << is);
    CHECK(il > 0.3f);
    CHECK(is / il > 0.08f);
    CHECK(is / il < 0.45f);
}
