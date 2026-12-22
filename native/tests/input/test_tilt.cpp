#include "doctest/doctest.h"
#include "input/tilt.h"
#include "core/rng.h"

#include <chrono>
#include <cmath>
#include <cstdio>

using namespace trike;
using namespace trike::input;

namespace {
Quat axisAngle(const Vec3& a, double ang) { return Quat::fromAxisAngle(a, ang); }
// Physical pose: calibration pose followed by a rotation r expressed in the calibration screen frame.
Quat poseFromScreenRotation(const Quat& qCal, const Quat& rScreen, DisplayRotation rot) {
    const Quat qsd = screenToDevice(rot);
    return qCal * qsd * rScreen * qsd.conj();
}
Quat swingTwist(double pitch, double yaw, double wheel) {
    const Vec3 rv{pitch, yaw, 0.0};
    const double a = norm(rv);
    const Quat s = a > 0 ? axisAngle(rv, a) : Quat{};
    return s * axisAngle({0, 0, 1}, wheel);
}
}  // namespace

TEST_CASE("rotation vector: w reconstruction matches explicit quaternion") {
    const Quat q = axisAngle(normalize(Vec3{0.3, -0.5, 0.8}), 1.1);
    const Quat a = quatFromRotationVector(q.x, q.y, q.z, 0.0, false);
    const Quat b = quatFromRotationVector(q.x, q.y, q.z, q.w, true);
    CHECK(a.w == doctest::Approx(q.w).epsilon(1e-12));
    CHECK(b.x == doctest::Approx(q.x).epsilon(1e-12));
    // Android: R maps device -> world (ENU). A device rotated +90 deg about world up (z): device x (right) points north.
    const Quat qz = axisAngle({0, 0, 1}, kPi / 2);
    const Quat r = quatFromRotationVector(qz.x, qz.y, qz.z, qz.w, true);
    const Vec3 xw = r.rotate({1, 0, 0});
    CHECK(xw.y == doctest::Approx(1.0));
}

TEST_CASE("screen basis matches NVIDIA canonToScreen table and screenToDevice") {
    for (int k = 0; k < 4; ++k) {
        const auto r = static_cast<DisplayRotation>(k);
        const ScreenBasis b = screenBasis(r);
        const Quat q = screenToDevice(r);
        const Vec3 rx = q.rotate({1, 0, 0}), uy = q.rotate({0, 1, 0});
        CHECK(norm(rx - b.right) < 1e-12);
        CHECK(norm(uy - b.up) < 1e-12);
        CHECK(norm(cross(b.right, b.up) - b.out) < 1e-12);
    }
    // ROTATION_90: screenX = -canY, screenY(down) = -canX  ->  right = -Y_dev, up = +X_dev.
    const ScreenBasis b90 = screenBasis(DisplayRotation::R90);
    CHECK(b90.right.y == -1.0);
    CHECK(b90.up.x == 1.0);
}

TEST_CASE("swing-twist recovers pitch/yaw/wheel exactly at large angles; Euler would not") {
    const double cases[][3] = {{0.2, 0.0, 0.0}, {0.0, -0.3, 0.0}, {0.0, 0.0, 0.5}, {1.4, 0.3, 1.1},
                               {-1.2, 1.0, -2.5}, {0.05, -2.9, 3.0}, {2.0, 2.0, 0.7}};
    for (const auto& c : cases) {
        const SwingTwist st = decomposeSwingTwist(swingTwist(c[0], c[1], c[2]));
        CHECK_FALSE(st.singular);
        CHECK(st.pitch == doctest::Approx(c[0]).epsilon(1e-9));
        CHECK(st.yaw == doctest::Approx(c[1]).epsilon(1e-9));
        CHECK(st.wheel == doctest::Approx(c[2]).epsilon(1e-9));
    }
    // With the phone tilted 80 deg, a 30 deg wheel turn still reads 30 deg; a 1-2-3 Euler roll would read otherwise.
    const Quat q = swingTwist(80 * kDeg, 0.0, 30 * kDeg);
    CHECK(decomposeSwingTwist(q).wheel == doctest::Approx(30 * kDeg).epsilon(1e-12));
    const SwingTwist near = decomposeSwingTwist(swingTwist(kPi - 1e-6, 0.0, 0.4));
    CHECK(std::isfinite(near.wheel));
    CHECK(std::isfinite(near.pitch));
    const SwingTwist flip = decomposeSwingTwist(axisAngle({1, 0, 0}, kPi));
    CHECK(flip.singular);
    CHECK(std::isfinite(flip.pitch));
    CHECK(flip.pitch == doctest::Approx(kPi));
}

TEST_CASE("relative rotation is invariant to calibration pose and game-rotation-vector yaw reference") {
    Rng rng(3);
    for (int i = 0; i < 50; ++i) {
        const Quat qCal = axisAngle(normalize(Vec3{rng.gauss(), rng.gauss(), rng.gauss()}), rng.uniform(0, 3));
        const Quat drift = axisAngle({0, 0, 1}, rng.uniform(-3, 3));  // world-frame heading reference change
        const auto rot = static_cast<DisplayRotation>(i % 4);
        const double p = rng.uniform(-1, 1), y = rng.uniform(-1, 1), w = rng.uniform(-2, 2);
        const Quat qCur = poseFromScreenRotation(qCal, swingTwist(p, y, w), rot);
        const SwingTwist a = decomposeSwingTwist(relativeScreenRotation(drift * qCal, drift * qCur, rot));
        CHECK(a.pitch == doctest::Approx(p).epsilon(1e-9));
        CHECK(a.yaw == doctest::Approx(y).epsilon(1e-9));
        CHECK(a.wheel == doctest::Approx(w).epsilon(1e-9));
    }
}

TEST_CASE("physical gestures map to bar commands per contract, all display rotations") {
    TiltConfig cfg;
    cfg.filter.beta = 0;
    cfg.filter.minCutoffHz = 1e6;  // effectively unfiltered for this test
    const Quat qCal = axisAngle(normalize(Vec3{0.2, 1.0, -0.4}), 1.3);
    for (int k = 0; k < 4; ++k) {
        const auto rot = static_cast<DisplayRotation>(k);
        const ScreenBasis b = screenBasis(rot);
        // Physical rotations about device-frame screen axes, applied in the device (body) frame.
        auto run = [&](const Vec3& axisDev, double ang) {
            TiltController tc(cfg);
            tc.calibrate(qCal);
            return tc.update({0.0, qCal * axisAngle(axisDev, ang), rot});
        };
        // Wheel turned right = clockwise seen by the user = negative rotation about the out axis.
        const TiltOutput wr = run(b.out, -20 * kDeg);
        CHECK(wr.raw.wheel == doctest::Approx(-20 * kDeg));
        CHECK(wr.bar.barRoll < -0.3);   // bar left -> pilot weight right -> aircraft rolls right
        CHECK(std::fabs(wr.bar.barPitch) < 1e-9);
        // Top edge tilted toward the user = positive rotation about screen right -> nose up -> bar forward (+).
        const TiltOutput pu = run(b.right, 15 * kDeg);
        CHECK(pu.raw.pitch == doctest::Approx(15 * kDeg));
        CHECK(pu.bar.barPitch > 0.3);
        CHECK(std::fabs(pu.bar.barRoll) < 1e-9);
        // Back of phone aimed right = negative rotation about screen up -> steer right (+).
        const TiltOutput yr = run(b.up, -30 * kDeg);
        CHECK(yr.bar.steer > 0.3);
        // Full deflection saturates at +-1.
        CHECK(run(b.out, 60 * kDeg).bar.barRoll == doctest::Approx(1.0));
    }
}

TEST_CASE("axis shape: deadzone, expo, invert, clamp, monotonic and odd") {
    AxisShape s{0.5, 0.1, 0.4, false};
    CHECK(s.apply(0.0) == 0.0);
    CHECK(s.apply(0.04) == 0.0);  // inside 10 % deadzone
    CHECK(s.apply(0.5) == doctest::Approx(1.0));
    CHECK(s.apply(5.0) == doctest::Approx(1.0));
    CHECK(s.apply(-0.3) == doctest::Approx(-s.apply(0.3)));
    // u = (0.6-0.1)/0.9 at angle 0.3: y = 0.4 u^3 + 0.6 u
    const double u = (0.6 - 0.1) / 0.9;
    CHECK(s.apply(0.3) == doctest::Approx(0.4 * u * u * u + 0.6 * u).epsilon(1e-12));
    double prev = -2;
    for (int i = -100; i <= 100; ++i) {
        const double v = s.apply(i * 0.01);
        CHECK(v >= prev);
        prev = v;
    }
    AxisShape inv = s; inv.invert = true;
    CHECK(inv.apply(0.3) == doctest::Approx(-s.apply(0.3)));
    CHECK(s.apply(std::nan("")) == 0.0);
}

TEST_CASE("tilt controller: calibration on next sample, filtering, gaps, determinism, timing") {
    TiltConfig cfg;
    auto run = [&](uint64_t seed) {
        TiltController tc(cfg);
        Rng rng(seed);
        const Quat q0 = axisAngle({1, 0, 0}, -1.2);  // held upright in front of the pilot
        tc.calibrateOnNextSample();
        double last = 0;
        for (int i = 0; i < 400; ++i) {
            const double t = i / 200.0;
            const double wheel = i > 100 ? -25 * kDeg : 0.0;
            const Quat n = axisAngle({rng.gauss(), rng.gauss(), rng.gauss()}, 0.002);
            const TiltOutput o = tc.update({t, q0 * axisAngle({0, 0, 1}, wheel) * n, DisplayRotation::R90});
            CHECK(o.calibrated);
            last = o.bar.barRoll;
        }
        return last;
    };
    const double a = run(9), b = run(9);
    CHECK(a == b);
    CHECK(a < -0.4);
    // Sample gap > maxGap resets the filter: the output jumps straight to the new value.
    TiltController tc(cfg);
    tc.calibrate(Quat{});
    tc.update({0.0, Quat{}, DisplayRotation::R0});
    const TiltOutput o = tc.update({1.0, axisAngle({0, 0, 1}, 0.3), DisplayRotation::R0});
    CHECK(o.wheel == doctest::Approx(0.3));
    // Display rotation change: re-calibrates at the current pose.
    TiltController rc(cfg);
    rc.calibrate(Quat{});
    rc.update({0.0, Quat{}, DisplayRotation::R0});
    const Quat turned = axisAngle({0, 0, 1}, -kPi / 2);
    CHECK(rc.update({0.01, turned, DisplayRotation::R90}).wheel == doctest::Approx(0.0));
    CHECK(rc.update({0.02, turned * axisAngle({0, 0, 1}, -0.2), DisplayRotation::R90}).raw.wheel == doctest::Approx(-0.2));
    TiltController none(cfg);
    CHECK_FALSE(none.update({0.0, Quat{}, DisplayRotation::R0}).calibrated);

    const int n = 200000;
    volatile double sink = 0;
    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < n; ++i) sink = sink + tc.update({1.0 + i * 0.005, axisAngle({0, 1, 1}, 0.001 * (i % 300)), DisplayRotation::R0}).bar.barRoll;
    const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count() / n;
    std::printf("[input] TiltController::update: %.3f us/sample\n", us);
    CHECK(us < 20.0);
}
