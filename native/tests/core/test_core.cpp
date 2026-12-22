#include "doctest/doctest.h"
#include "core/math.h"
#include "core/rng.h"
#include <cmath>

using namespace trike;

TEST_CASE("quat: euler round trip and rotation") {
    const double phi = 0.3, theta = -0.2, psi = 2.1;
    const Quat q = Quat::fromEuler(phi, theta, psi);
    const Vec3 e = q.toEuler();
    CHECK(e.x == doctest::Approx(phi).epsilon(1e-12));
    CHECK(e.y == doctest::Approx(theta).epsilon(1e-12));
    CHECK(e.z == doctest::Approx(psi).epsilon(1e-12));
    // Pure yaw of 90 deg maps body x (forward) to NED East.
    const Vec3 v = Quat::fromEuler(0, 0, kPi / 2).rotate({1, 0, 0});
    CHECK(v.x == doctest::Approx(0).epsilon(1e-12));
    CHECK(v.y == doctest::Approx(1));
    // Positive pitch raises the nose: body x has negative Down component.
    CHECK(Quat::fromEuler(0, 0.1, 0).rotate({1, 0, 0}).z < 0);
    // rotateInv is the inverse.
    const Vec3 w = q.rotateInv(q.rotate({1, 2, 3}));
    CHECK(w.x == doctest::Approx(1)); CHECK(w.y == doctest::Approx(2)); CHECK(w.z == doctest::Approx(3));
}

TEST_CASE("mat3 inverse") {
    const Mat3 a{{4, 0, -0.5, 0, 9, 0, -0.5, 0, 6}};
    const Vec3 x = a.inverse() * (a * Vec3{1, -2, 3});
    CHECK(x.x == doctest::Approx(1)); CHECK(x.y == doctest::Approx(-2)); CHECK(x.z == doctest::Approx(3));
}

TEST_CASE("rng: pcg32 reference sequence and gaussian moments") {
    // Reference: pcg32-demo, seed 42 stream 54 -> first output 0xa15c02b7 (pcg-random.org minimal C impl).
    Rng r(42u, 54u);
    CHECK(r.next() == 0xa15c02b7u);
    CHECK(r.next() == 0x7b47f409u);
    Rng g(7);
    double s = 0, s2 = 0; const int n = 200000;
    for (int i = 0; i < n; ++i) { const double x = g.gauss(); s += x; s2 += x * x; }
    CHECK(std::fabs(s / n) < 0.01);
    CHECK(s2 / n == doctest::Approx(1.0).epsilon(0.01));
}
