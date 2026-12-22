#include "doctest/doctest.h"
#include "sim/env/atmosphere.h"
#include <cmath>
#include <initializer_list>
#include <cstdio>

using namespace trike;

namespace {
bool rel(double a, double b, double tol) { return std::fabs(a - b) <= tol * std::fabs(b); }
}

// Reference values: U.S. Standard Atmosphere 1976 (identical to ICAO/ISO 2533 below 32 km), Part 4 Table I as
// reproduced in PDAS "BigTables" (5 significant figures), sea-level Table 10, and the ICAO/ISO layer table at
// H = 11 km geopotential. Tolerance 0.01 % unless the reference is printed to fewer digits (then +-half digit).
TEST_CASE("isa: tabulated values 0/5/15/20 km geometric within 0.01 %") {
    struct Row { double z, T, p, rho, a; };
    const Row rows[] = {
        {0.0, 288.150, 101325.0, 1.2250, 340.294},
        {5000.0, 255.676, 5.4048e4, 7.3643e-1, 320.55},
        {15000.0, 216.650, 1.2112e4, 1.9476e-1, 295.07},
        {20000.0, 216.650, 5.5293e3, 8.8910e-2, 295.07},
    };
    for (const Row& r : rows) {
        const AtmosphereState s = isa(r.z);
        std::printf("isa z=%6.0f  T=%.3f p=%.2f rho=%.6f a=%.3f mu=%.5e\n", r.z, s.T, s.p, s.rho, s.a, s.mu);
        CHECK(rel(s.T, r.T, 1e-4));
        CHECK(rel(s.p, r.p, 1e-4));
        CHECK(rel(s.rho, r.rho, 1e-4));
        CHECK(rel(s.a, r.a, 1e-4));
    }
    const AtmosphereState s0 = isa(0.0);
    CHECK(rel(s0.mu, 1.7894e-5, 1e-4));
}

TEST_CASE("isa: tropopause H = 11 km geopotential (ICAO layer table)") {
    const double z = geometricFromGeopotential(11000.0);
    CHECK(z == doctest::Approx(11019.0).epsilon(1e-4));
    const AtmosphereState s = isa(z);
    CHECK(s.h == doctest::Approx(11000.0).epsilon(1e-9));
    CHECK(rel(s.T, 216.65, 1e-4));
    CHECK(rel(s.p, 22632.0, 1e-4));
    CHECK(std::fabs(s.rho - 0.3639) <= 0.00005);  // printed to 4 digits
    const AtmosphereState s20 = isa(geometricFromGeopotential(20000.0));
    CHECK(rel(s20.p, 5474.9, 1e-4));
}

TEST_CASE("isa: 1 km and 11 km geometric (PDAS 0.5 km table, 1976 standard)") {
    const AtmosphereState a = isa(1000.0);
    CHECK(rel(a.p, 89876.0, 1e-4));
    CHECK(std::fabs(a.T - 281.7) <= 0.05);
    CHECK(std::fabs(a.rho - 1.112) <= 0.0005);
    CHECK(std::fabs(a.a - 336.4) <= 0.05);
    CHECK(std::fabs(a.mu * 1e6 - 17.58) <= 0.005);
    CHECK(rel(a.T, 288.15 - 0.0065 * geopotentialFromGeometric(1000.0), 1e-12));
    const AtmosphereState b = isa(11000.0);
    CHECK(rel(b.p, 22699.0, 1e-4));
    CHECK(std::fabs(b.T - 216.8) <= 0.05);
    CHECK(std::fabs(b.rho - 0.365) <= 0.0005);
}

TEST_CASE("isa: temperature offset keeps hydrostatic balance dp/dH = -rho g0") {
    for (double dT : {-20.0, 0.0, 15.0})
        for (double z : {0.0, 3000.0, 10990.0, 11050.0, 15000.0, 19000.0}) {
            const double h = 0.5;
            const double H1 = geopotentialFromGeometric(z - h), H2 = geopotentialFromGeometric(z + h);
            const double dpdH = (isa(z + h, dT).p - isa(z - h, dT).p) / (H2 - H1);
            const AtmosphereState s = isa(z, dT);
            CHECK(dpdH == doctest::Approx(-s.rho * 9.80665).epsilon(1e-5));
            CHECK(s.T == doctest::Approx(isaTemperature(s.h) + dT).epsilon(1e-12));
        }
    CHECK(isa(0.0, 10.0).p == doctest::Approx(101325.0).epsilon(1e-12));
}

TEST_CASE("isa: QNH/QFE and pressure altitude") {
    const double elev = 450.0;
    const double qfe = qfeFromQnh(101325.0, elev);
    CHECK(qfe == doctest::Approx(isa(elev).p).epsilon(1e-12));
    CHECK(pressureAltitude(qfe) == doctest::Approx(geopotentialFromGeometric(elev)).epsilon(1e-9));
    CHECK(pressureAltitude(isa(15000.0).p) == doctest::Approx(geopotentialFromGeometric(15000.0)).epsilon(1e-9));
    // Field anchored column: at the field the pressure is QFE whatever the temperature.
    const AtmosphereState f = atmosphere(elev, 12.0, qfe, elev);
    CHECK(f.p == doctest::Approx(qfe).epsilon(1e-12));
    // Warm column: true height at a given pressure exceeds the ISA height (altimeter under-reads).
    CHECK(atmosphere(2000.0, 15.0, qfe, elev).p > isa(2000.0).p);
}

TEST_CASE("airspeeds: CAS/EAS/TAS") {
    const AtmosphereState s0 = isa(0.0);
    CHECK(casFromTas(50.0, s0) == doctest::Approx(50.0).epsilon(1e-9));
    CHECK(easFromTas(50.0, s0.rho) == doctest::Approx(50.0).epsilon(1e-6));
    for (double z : {0.0, 1500.0, 3000.0, 6000.0})
        for (double v : {5.0, 25.0, 60.0}) {
            const AtmosphereState s = isa(z, 10.0);
            const double cas = casFromTas(v, s);
            CHECK(tasFromCas(cas, s) == doctest::Approx(v).epsilon(1e-10));
            CHECK(tasFromEas(easFromTas(v, s.rho), s.rho) == doctest::Approx(v).epsilon(1e-12));
            // Incompressible (EAS) form is within 0.5 % of the isentropic CAS below 60 m/s up to 6 km.
            CHECK(std::fabs(easFromTas(v, s.rho) - cas) <= 0.005 * cas);
        }
}
