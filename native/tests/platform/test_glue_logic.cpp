// Host tests for the NDK-independent Android glue logic (platform/android/app/src/main/cpp/glue_logic.h).
#include <doctest/doctest.h>

#include "glue_logic.h"

using namespace trike;
using namespace trike::plat;

TEST_CASE("decodeMotion maps AMotionEvent actions to touch events") {
    const MotionPointer p[3] = {{7, 10.f, 20.f}, {9, 30.f, 40.f}, {11, 50.f, 60.f}};
    input::TouchEvent out[4];
    REQUIRE(decodeMotion(kActionDown, 0, p, 1, out, 4) == 1);
    CHECK(out[0].type == input::TouchType::Down);
    CHECK(out[0].id == 7);
    REQUIRE(decodeMotion(kActionPointerDown, 1, p, 2, out, 4) == 1);
    CHECK(out[0].id == 9);
    CHECK(out[0].x == doctest::Approx(30.0));
    REQUIRE(decodeMotion(kActionPointerUp, 1, p, 2, out, 4) == 1);
    CHECK(out[0].type == input::TouchType::Up);
    CHECK(out[0].id == 9);
    CHECK(decodeMotion(kActionMove, 0, p, 3, out, 4) == 3);
    CHECK(out[2].id == 11);
    CHECK(decodeMotion(kActionMove, 0, p, 3, out, 2) == 2);   // capped
    CHECK(decodeMotion(kActionCancel, 0, p, 1, out, 4) == 1);
    CHECK(out[0].type == input::TouchType::Cancel);
    CHECK(decodeMotion(kActionPointerDown, 5, p, 2, out, 4) == 0);  // bad index
    CHECK(decodeMotion(kActionDown, 0, p, 0, out, 4) == 0);
    CHECK(decodeMotion(99, 0, p, 1, out, 4) == 0);
}

TEST_CASE("gesture exclusion rects cover the edge controls within the 200 dp per-edge budget") {
    for (double dpi : {160.0, 320.0, 420.0, 560.0}) {
        for (auto wh : {std::pair<int, int>{1600, 720}, {2400, 1080}, {2340, 1080}, {3200, 1440}}) {
            const double W = wh.first, H = wh.second, dp = dpi / 160.0;
            input::TouchLayout l{};
            l.widthPx = W;
            l.heightPx = H;
            l.throttleZone = {W - 70.0 * dp, 0.3 * H, W - 10.0 * dp, 0.8 * H};   // right edge, tall
            l.brakeZone = {W - 120.0 * dp, H - 140.0 * dp, W - 30.0 * dp, H - 40.0 * dp};
            l.lookZone = {0.0, 0.35 * H, 0.45 * W, H};                             // left edge
            IRect r[kMaxExclusionRects];
            const int n = gestureExclusionRects(l, dpi, r);
            REQUIRE(n >= 2);
            double used[2] = {0.0, 0.0};
            bool rightThrottle = false, leftLook = false;
            for (int i = 0; i < n; ++i) {
                const IRect& q = r[i];
                CHECK(q.l >= 0);
                CHECK(q.t >= 0);
                CHECK(q.r <= wh.first);
                CHECK(q.b <= wh.second);
                CHECK(q.l < q.r);
                CHECK(q.t < q.b);
                CHECK((q.l == 0 || q.r == wh.first));
                used[q.l == 0 ? 0 : 1] += q.b - q.t;
                if (q.r == wh.first && q.t >= l.throttleZone.y0 - 1 && q.b <= l.throttleZone.y1 + 1) rightThrottle = true;
                if (q.l == 0) leftLook = true;
            }
            CHECK(rightThrottle);   // the throttle strip on the right edge is protected first
            CHECK(leftLook);
            CHECK(used[0] <= kMaxExclusionDp * dp + 2.0);
            CHECK(used[1] <= kMaxExclusionDp * dp + 2.0);
        }
    }
    input::TouchLayout empty{};
    empty.widthPx = 0;
    IRect r[kMaxExclusionRects];
    CHECK(gestureExclusionRects(empty, 320.0, r) == 0);
}

TEST_CASE("controls away from the window edges get no exclusion rect") {
    input::TouchLayout l{};
    l.widthPx = 2400;
    l.heightPx = 1080;
    l.throttleZone = {1000, 300, 1100, 700};   // not near an edge
    l.brakeZone = {1200, 300, 1300, 400};
    l.lookZone = {900, 100, 1500, 200};
    IRect r[kMaxExclusionRects];
    CHECK(gestureExclusionRects(l, 420.0, r) == 0);
}

TEST_CASE("thermal frame-rate cap has hysteresis and ignores errors") {
    FrameRateCap c;
    CHECK(c.update(kThermalNone) == 60);
    CHECK(c.update(kThermalModerate) == 60);
    CHECK(c.update(kThermalSevere) == 30);
    CHECK(c.update(kThermalModerate) == 30);   // stays capped above LIGHT
    CHECK(c.update(kThermalError) == 30);
    CHECK(c.update(kThermalLight) == 60);
    CHECK(c.update(kThermalError) == 60);
}

TEST_CASE("haptic limiter rate-limits one-shots and de-duplicates cancels") {
    HapticLimiter h(0.02);
    CHECK_FALSE(h.allow({false, 100, 10}, 0.0));
    CHECK(h.allow({true, 100, 10}, 0.0));
    CHECK_FALSE(h.allow({true, 100, 10}, 0.01));
    CHECK(h.allow({true, 100, 10}, 0.03));
    CHECK(h.allow({true, 0, 0}, 0.031));       // cancel while on
    CHECK_FALSE(h.allow({true, 0, 0}, 0.032)); // already off
    h.reset();
    CHECK(h.allow({true, 50, 5}, 0.033));
}

TEST_CASE("default quality tier from physical RAM") {
    constexpr uint64_t GiB = 1024ull * 1024ull * 1024ull;
    CHECK(defaultQualityForRam(0) == QualityTier::Medium);   // unknown -> Medium
    CHECK(defaultQualityForRam(2 * GiB) == QualityTier::Low);
    CHECK(defaultQualityForRam(static_cast<uint64_t>(2.8 * GiB)) == QualityTier::Low);
    CHECK(defaultQualityForRam(static_cast<uint64_t>(3.7 * GiB)) == QualityTier::Medium);
    CHECK(defaultQualityForRam(8 * GiB) == QualityTier::Medium);
}
