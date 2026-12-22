#include "doctest/doctest.h"
#include "input/haptics.h"
#include "input/touch.h"

#include <cmath>
#include <cstdio>

using namespace trike::input;

namespace {
TouchLayout testLayout() {
    TouchLayout l;
    l.widthPx = 2000; l.heightPx = 1000;
    l.throttleZone = {0, 500, 100, 1000};
    l.throttleTravelPx = 500;
    l.throttleHysteresis = 0.01;
    l.brakeZone = {1850, 850, 1990, 990};
    l.lookZone = {1000, 100, 1800, 800};
    l.lookRadiusPx = 100;
    l.buttonCount = 2;
    l.buttons[0] = {900, 0, 980, 80};
    l.buttons[1] = {1000, 0, 1080, 80};
    l.buttonSlopPx = 20;
    return l;
}
TouchState ev(TouchState s, const TouchLayout& l, TouchType t, int id, double x, double y) {
    return reduceTouch(s, l, {t, id, x, y});
}
}  // namespace

TEST_CASE("touch: default layout is sane") {
    const TouchLayout l = TouchLayout::makeDefault(2400, 1080, 400);
    CHECK(l.throttleZone.x1 > 0);
    CHECK(l.throttleZone.y1 - l.throttleZone.y0 <= 200 * 2.5 + 1e-9);
    CHECK(l.buttonCount == 4);
    CHECK(l.brakeZone.x0 > l.lookZone.x0);
}

TEST_CASE("touch: throttle relative drag with hysteresis and clamping") {
    const TouchLayout l = testLayout();
    TouchState s;
    s = ev(s, l, TouchType::Down, 3, 50, 900);
    s = ev(s, l, TouchType::Move, 3, 52, 900 - 250);    // up half the travel
    CHECK(s.throttleRaw == doctest::Approx(0.5));
    CHECK(s.throttle == doctest::Approx(0.49));
    s = ev(s, l, TouchType::Move, 3, 52, 900 - 247);    // finger tremor within hysteresis: output holds
    CHECK(s.throttle == doctest::Approx(0.49));
    s = ev(s, l, TouchType::Move, 3, 60, 900 - 1000);   // beyond the top, outside the zone: still captured, clamps
    CHECK(s.throttle == 1.0);
    s = ev(s, l, TouchType::Up, 3, 60, 0);
    CHECK(s.throttle == 1.0);                            // value persists after release
    s = ev(s, l, TouchType::Down, 4, 20, 600);           // new grab continues from the current value (no jump)
    CHECK(s.throttle == 1.0);
    s = ev(s, l, TouchType::Move, 4, 20, 600 + 2000);
    CHECK(s.throttle == 0.0);
}

TEST_CASE("touch: multi-pointer throttle + look + brake by id; zone capture; cancel") {
    const TouchLayout l = testLayout();
    TouchState s;
    s = ev(s, l, TouchType::Down, 0, 50, 900);      // throttle
    s = ev(s, l, TouchType::Down, 7, 1400, 400);    // look
    s = ev(s, l, TouchType::Down, 2, 1900, 900);    // brake
    CHECK(s.brake);
    s = ev(s, l, TouchType::Down, 5, 60, 800);      // second finger on throttle: ignored (zone taken)
    s = ev(s, l, TouchType::Move, 5, 60, 300);
    CHECK(s.throttle == 0.0);
    s = ev(s, l, TouchType::Move, 7, 1400 + 50, 400 - 200);  // right and up, beyond radius
    CHECK(s.lookActive);
    CHECK(std::hypot(s.lookX, s.lookY) == doctest::Approx(1.0));
    CHECK(s.lookX > 0); CHECK(s.lookY > 0);
    s = ev(s, l, TouchType::Move, 0, 50, 700);
    CHECK(s.throttleRaw == doctest::Approx(0.4));
    s = ev(s, l, TouchType::Move, 2, 0, 0);          // brake finger slides away: still held (captured)
    CHECK(s.brake);
    s = ev(s, l, TouchType::Up, 2, 0, 0);
    CHECK_FALSE(s.brake);
    s = ev(s, l, TouchType::Move, 99, 10, 10);       // unknown id ignored
    s = ev(s, l, TouchType::Up, 7, 1450, 200);
    CHECK(s.lookX == 0.0);
    CHECK_FALSE(s.lookActive);
    s = ev(s, l, TouchType::Down, 8, 1400, 400);
    s = ev(s, l, TouchType::Down, 9, 1900, 900);
    s = reduceTouch(s, l, {TouchType::Cancel, 0, 0, 0});
    CHECK_FALSE(s.brake);
    CHECK(s.lookX == 0.0);
    for (const auto& p : s.ptr) CHECK(p.id == -1);
    CHECK(s.throttleRaw == doctest::Approx(0.4));
}

TEST_CASE("touch: look stick radial deadzone hysteresis") {
    const TouchLayout l = testLayout();
    TouchState s;
    s = ev(s, l, TouchType::Down, 1, 1400, 400);
    s = ev(s, l, TouchType::Move, 1, 1408, 400);     // r = 0.08 < on (0.10)
    CHECK_FALSE(s.lookActive);
    s = ev(s, l, TouchType::Move, 1, 1412, 400);     // r = 0.12 > on
    CHECK(s.lookActive);
    CHECK(s.lookX > 0);
    s = ev(s, l, TouchType::Move, 1, 1408, 400);     // r = 0.08 > off (0.06): stays engaged
    CHECK(s.lookActive);
    CHECK(s.lookX == doctest::Approx((0.08 - 0.06) / 0.94));
    s = ev(s, l, TouchType::Move, 1, 1405, 400);     // r = 0.05 < off
    CHECK_FALSE(s.lookActive);
    CHECK(s.lookX == 0.0);
}

TEST_CASE("touch: buttons click on release inside slop, cancel when dragged out, full pointer table") {
    const TouchLayout l = testLayout();
    TouchState s;
    s = ev(s, l, TouchType::Down, 1, 940, 40);
    CHECK(s.buttonHeld == 1u);
    s = ev(s, l, TouchType::Move, 1, 995, 40);       // outside rect but within 20 px slop
    s = ev(s, l, TouchType::Up, 1, 995, 40);
    CHECK(s.buttonClicks[0] == 1u);
    CHECK(s.buttonHeld == 0u);
    s = ev(s, l, TouchType::Down, 2, 1040, 40);
    s = ev(s, l, TouchType::Move, 2, 1040, 300);     // dragged out: press cancelled
    CHECK(s.buttonHeld == 0u);
    s = ev(s, l, TouchType::Move, 2, 1040, 40);
    s = ev(s, l, TouchType::Up, 2, 1040, 40);
    CHECK(s.buttonClicks[1] == 0u);
    TouchState f;
    for (int i = 0; i < 12; ++i) f = ev(f, l, TouchType::Down, 100 + i, 500, 500);
    int used = 0;
    for (const auto& p : f.ptr) used += p.id >= 0;
    CHECK(used == kMaxPointers);
    CHECK(ev(f, l, TouchType::Down, -1, 0, 0).ptr[0].id == 100);
}

TEST_CASE("haptics: envelope behaviour, slew limit, Android amplitude mapping, determinism") {
    CHECK(HapticEnvelope::toAndroid(0.0, 0.04) == 0);
    CHECK(HapticEnvelope::toAndroid(0.03, 0.04) == 0);
    CHECK(HapticEnvelope::toAndroid(0.05, 0.04) == 14);
    CHECK(HapticEnvelope::toAndroid(1.0, 0.04) == 255);
    CHECK(HapticEnvelope::toAndroid(7.0, 0.04) == 255);
    CHECK(HapticEnvelope::toAndroid(std::nan(""), 0.04) == 0);

    auto settle = [](const HapticInput& in, uint64_t seed) {
        HapticEnvelope h(seed);
        double sum = 0; int n = 0;
        for (int i = 0; i < 240 * 6; ++i) {
            const HapticOutput o = h.update(in, 1.0 / 240.0);
            if (i > 240 * 2) { sum += o.amplitude; ++n; }
        }
        return sum / n;
    };
    HapticInput idle; idle.engineRunning = true; idle.firingHz = 47; idle.roughness = 0.05;
    HapticInput cruise = idle; cruise.firingHz = 180;
    HapticInput rough = cruise; rough.roughness = 0.6;
    HapticInput off;
    HapticInput taxiSlow = cruise; taxiSlow.onGround = true; taxiSlow.groundSpeed = 3; taxiSlow.surfaceRoughness = 0.8;
    HapticInput taxiFast = taxiSlow; taxiFast.groundSpeed = 14;
    const double aIdle = settle(idle, 1), aCruise = settle(cruise, 1), aRough = settle(rough, 1);
    const double aSlow = settle(taxiSlow, 1), aFast = settle(taxiFast, 1);
    std::printf("[input] haptics mean amplitude: idle %.3f cruise %.3f rough %.3f taxi3 %.3f taxi14 %.3f off %.3f\n",
                aIdle, aCruise, aRough, aSlow, aFast, settle(off, 1));
    CHECK(aIdle > aCruise);
    CHECK(aRough > aCruise * 1.5);
    CHECK(aFast > aSlow);
    CHECK(settle(off, 1) == 0.0);
    CHECK(settle(rough, 4) == settle(rough, 4));

    HapticEnvelope h(2);
    HapticInput kick = cruise; kick.touchdownImpulse = 3.0;
    double prev = 0; int sends = 0; double maxStep = 0;
    for (int i = 0; i < 240 * 3; ++i) {
        const HapticOutput o = h.update(i == 240 ? kick : cruise, 1.0 / 240.0);
        maxStep = std::fmax(maxStep, o.amplitude - prev);
        prev = o.amplitude;
        sends += o.send;
        CHECK(o.amplitude >= 0.0); CHECK(o.amplitude <= 1.0);
        CHECK(o.android >= 0); CHECK(o.android <= 255);
    }
    std::printf("[input] haptics: %d sends in 3 s at 25 Hz update, max up-step %.3f\n", sends, maxStep);
    CHECK(maxStep <= 8.0 / 25.0 + 1e-9);
    CHECK(sends <= 75);
    CHECK(sends >= 5);
}

#include "input/tilt.h"
#include <atomic>
#include <cstdlib>
#include <new>
namespace {
std::atomic<long> gAllocs{0};
}
void* operator new(std::size_t n) {
    gAllocs.fetch_add(1, std::memory_order_relaxed);
    if (void* p = std::malloc(n ? n : 1)) return p;
    throw std::bad_alloc();
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }

TEST_CASE("input per-event functions do not allocate") {
    TiltController tc;
    tc.calibrate(trike::Quat{});
    const TouchLayout l = TouchLayout::makeDefault(2400, 1080, 400);
    TouchState s;
    HapticEnvelope h(1);
    HapticInput hi; hi.engineRunning = true; hi.firingHz = 80;
    const long before = gAllocs.load();
    double acc = 0;
    for (int i = 0; i < 1000; ++i) {
        acc += tc.update({i * 0.005, trike::Quat::fromAxisAngle({0, 0, 1}, 0.001 * i), DisplayRotation::R90}).bar.barRoll;
        s = reduceTouch(s, l, {i % 50 == 0 ? TouchType::Down : TouchType::Move, 1, 30.0, 1000.0 - i * 0.3});
        acc += h.update(hi, 1.0 / 240).amplitude;
    }
    CHECK(gAllocs.load() == before);
    CHECK(std::isfinite(acc));
}
