#include <algorithm>
#include <cmath>
#include <cstdio>
#include <initializer_list>
#include "core/rng.h"
#include "doctest/doctest.h"
#include "render/camera.h"

using namespace trike;
using namespace trike::render;

TEST_CASE("camera: NED <-> render frame (x East, y Up, z South)") {
    const Vec3f n = nedToRender({1, 0, 0}), e = nedToRender({0, 1, 0}), d = nedToRender({0, 0, 1});
    CHECK(n.z == -1.0f);
    CHECK(e.x == 1.0f);
    CHECK(d.y == -1.0f);
    // Right-handed: East x Up = South.
    const Vec3f s = cross(e, -d);
    CHECK(s.z == doctest::Approx(1.0));
    const Vec3 p{123.5, -77.25, -310.0};
    const Vec3 q = renderToNed(nedToRender(p));
    CHECK(q.x == doctest::Approx(p.x));
    CHECK(q.y == doctest::Approx(p.y));
    CHECK(q.z == doctest::Approx(p.z));
}

TEST_CASE("camera: orientation and projection conventions") {
    Camera c;
    c.setLens(1.0f, 16.0f / 9.0f, 0.2f, 30000.0f);
    c.setPoseEuler({0, 0, -100}, 0.0, 0.0);
    CHECK(c.forward().z == doctest::Approx(-1.0));
    CHECK(c.up().y == doctest::Approx(1.0));
    CHECK(c.right().x == doctest::Approx(1.0));
    CHECK(c.altitudeMsl() == doctest::Approx(100.0));
    c.setPoseEuler({0, 0, -100}, kPi / 2, 0.0);  // heading East
    CHECK(c.forward().x == doctest::Approx(1.0));
    CHECK(c.right().z == doctest::Approx(1.0));  // right of East is South
    c.setPoseEuler({0, 0, -100}, 0.0, 10.0 * kDeg);
    CHECK(c.forward().y == doctest::Approx(std::sin(10.0 * kDeg)).epsilon(1e-5));
    c.setPoseEuler({0, 0, -100}, 0.3, -0.2, 0.4);
    // Camera-relative point straight ahead projects to the image centre; right/up offsets keep their sign.
    const Vec3 ahead = c.positionNed() + Vec3{1, 0, 0};
    const Quat q = Quat::fromEuler(0.4, -0.2, 0.3);
    const Vec3f pa = c.relative(c.positionNed() + q.rotate({500, 0, 0}));
    const Vec3f ndc = c.viewProj().transformPoint(pa);
    CHECK(ndc.x == doctest::Approx(0.0).epsilon(1e-5));
    CHECK(ndc.y == doctest::Approx(0.0).epsilon(1e-5));
    CHECK(c.viewProj().transformPoint(c.relative(c.positionNed() + q.rotate({500, 50, 0}))).x > 0.1f);
    CHECK(c.viewProj().transformPoint(c.relative(c.positionNed() + q.rotate({500, 0, -50}))).y > 0.1f);
    (void)ahead;
    // Edge of the vertical field of view maps to NDC y = 1.
    const double t = std::tan(0.5);
    CHECK(c.viewProj().transformPoint(c.relative(c.positionNed() + q.rotate({100, 0, -100 * t}))).y ==
          doctest::Approx(1.0).epsilon(1e-4));
    // Inverse.
    const Mat4 id = c.viewProj() * c.viewProj().inverse();
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j) CHECK(id.at(i, j) == doctest::Approx(i == j ? 1.0 : 0.0).epsilon(1e-3));
}

TEST_CASE("camera: frustum planes agree with clip-space containment (random points, deterministic)") {
    Camera c;
    c.setLens(1.1f, 1.5f, 0.5f, 5000.0f);
    c.setPoseEuler({10, 20, -300}, 1.0, 0.15, -0.3);
    const Frustum f = c.frustum();
    Rng rng(42);
    int agree = 0, total = 0, inside = 0;
    for (int i = 0; i < 20000; ++i) {
        const Vec3f p{float(rng.uniform(-3000, 3000)), float(rng.uniform(-3000, 3000)), float(rng.uniform(-3000, 3000))};
        float clip[4];
        c.proj().transform(c.view().transformDir(p), clip);
        const bool inClip = clip[3] > 0 && std::fabs(clip[0]) <= clip[3] && std::fabs(clip[1]) <= clip[3] &&
                            std::fabs(clip[2]) <= clip[3];
        const bool inPlanes = f.sphereVisible(p, 0.0f);
        // Skip points within 1 m of a plane (float tolerance).
        float minD = 1e30f;
        for (const Plane& pl : f.planes) minD = std::min(minD, std::fabs(pl.distance(p)));
        if (minD < 1.0f) continue;
        ++total;
        agree += inClip == inPlanes;
        inside += inPlanes;
    }
    CHECK(agree == total);
    CHECK(inside > 100);
    CHECK(f.aabbVisible(c.forward() * 100.0f - Vec3f{1, 1, 1}, c.forward() * 100.0f + Vec3f{1, 1, 1}));
    CHECK_FALSE(f.aabbVisible(c.forward() * -100.0f - Vec3f{1, 1, 1}, c.forward() * -100.0f + Vec3f{1, 1, 1}));
    CHECK_FALSE(f.sphereVisible(c.forward() * 6000.0f, 10.0f));
    CHECK(f.sphereVisible(c.forward() * 6000.0f, 1500.0f));
}

namespace {
// Smallest resolvable separation at view distance w: depth quantum / |dD/dw|. The quantum is the larger of the
// integer step 2^-bits and the float32 spacing of the stored/computed window depth (bits == 0: float buffer).
double resolvable(DepthMode m, double n, double f, double w, int bits) {
    const double C = Camera::kLogDepthC;
    double D = 0, slope = 0;
    switch (m) {
        case DepthMode::Standard:
            D = 0.5 * (f + n) / (f - n) - f * n / ((f - n) * w) + 0.5;
            slope = f * n / ((f - n) * w * w);
            break;
        case DepthMode::Logarithmic:
            D = 0.5 * std::log2(1.0 + C * w) * 2.0 / std::log2(1.0 + C * f);
            slope = C / ((1.0 + C * w) * std::log(2.0) * std::log2(1.0 + C * f));
            break;
        case DepthMode::ReversedZ:
            D = n / w;
            slope = n / (w * w);
            break;
    }
    int e = 0;
    std::frexp(D, &e);
    const double ulp32 = std::ldexp(1.0, e - 24);
    const double quantum = bits ? std::max(std::ldexp(1.0, -bits), ulp32) : ulp32;
    return quantum / slope;
}
}  // namespace

TEST_CASE("camera: depth precision evidence for 0.2 m .. 30 km (standard vs logarithmic vs reversed-Z)") {
    Camera c;
    c.setLens(1.0f, 1.0f, 0.2f, 30000.0f);
    const double zs[] = {0.5, 2.0, 10.0, 100.0, 1000.0, 5000.0, 10000.0, 29700.0};
    std::printf("depth resolution [m], near 0.2 m, far 30 km\n%10s %14s %14s %14s\n", "z", "std D24", "log D24",
                "revZ D32F");
    for (double z : zs) {
        const double s = resolvable(DepthMode::Standard, 0.2, 30000.0, z, 24);
        const double l = resolvable(DepthMode::Logarithmic, 0.2, 30000.0, z, 24);
        const double r = resolvable(DepthMode::ReversedZ, 0.2, 30000.0, z, 0);
        std::printf("%10.1f %14.6g %14.6g %14.6g\n", z, s, l, r);
        CHECK(l / z < 2e-6 + 1e-6 / z);  // log D24: ~constant relative precision (~1e-6)
        CHECK(r / z < 2.5e-7);           // reversed float: 2^-23 relative
        if (z >= 5000.0) CHECK(s > 5.0); // standard D24 at 0.2 m near: metre-scale steps => z-fighting
    }
    // Camera::depthAt (float32 path used for documentation) is monotonic in every mode.
    for (DepthMode m : {DepthMode::Standard, DepthMode::Logarithmic, DepthMode::ReversedZ}) {
        c.setDepthMode(m);
        const float d1 = c.depthAt(10.0f), d2 = c.depthAt(1000.0f);
        CHECK((m == DepthMode::ReversedZ ? d1 > d2 : d1 < d2));
    }
    // Vertex-only log depth interpolates log(w) linearly in screen space; the error vs exact per-pixel log depth
    // depends on the depth ratio across a triangle edge (Outerra 2012). Report it for representative ratios.
    c.setDepthMode(DepthMode::Logarithmic);
    std::printf("vertex-only log depth: max relative distance error along an edge\n");
    for (double ratio : {1.25, 2.0, 4.0, 10.0, 100.0}) {
        const double w0 = 10.0, w1 = w0 * ratio;
        const double z0 = c.depthAt(float(w0)), z1 = c.depthAt(float(w1));
        double maxErr = 0.0;
        for (int i = 1; i < 200; ++i) {
            const double s = i / 200.0;  // screen-space parameter
            const double wTrue = 1.0 / ((1.0 - s) / w0 + s / w1);
            const double zLin = (1.0 - s) * z0 + s * z1;
            const double coef = static_cast<double>(c.logDepthCoef());
            const double wInterp = (std::exp2(2.0 * zLin / coef) - 1.0) / Camera::kLogDepthC;
            maxErr = std::max(maxErr, std::fabs(wInterp - wTrue) / wTrue);
        }
        std::printf("  w1/w0 = %6.2f : %.3f %%\n", ratio, 100.0 * maxErr);
        if (ratio <= 1.25) CHECK(maxErr < 0.02);
    }
}
