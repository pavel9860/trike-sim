// Unit tests for render 7b CPU-side logic: gauge needle mapping against GT450/Rotax limits, altimeter hands, HUD
// warnings and touch layout, stroke font coverage and distances, weather map profiles, cloud noise determinism.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include "doctest/doctest.h"
#include "render/clouds/cloud_noise.h"
#include "render/clouds/weather_map.h"
#include "render/ui/gauges.h"
#include "render/ui/hud.h"
#include "sim/env/thermals.h"

using namespace trike;
using namespace trike::render;

TEST_CASE("7b gauges: needle angles at published limits") {
    using namespace ui;
    const GaugeSpec& asi = gaugeSpec(kAsi);
    CHECK(needleAngleDeg(asi, 0.0f) == doctest::Approx(-150.0f));
    CHECK(needleAngleDeg(asi, 177.0f) == doctest::Approx(115.5f));      // Vne red line
    CHECK(needleAngleDeg(asi, 48.0f) == doctest::Approx(-78.0f));       // stall, start of green arc
    CHECK(needleAngleDeg(asi, 260.0f) == doctest::Approx(150.0f));      // pegged
    CHECK(asi.redlines[0] == 177.0f);
    CHECK(asi.arcs[0].v0 == 48.0f);
    CHECK(asi.arcs[0].v1 == 128.0f);
    const GaugeSpec& rpm = gaugeSpec(kRpm);
    CHECK(needleAngleDeg(rpm, 5800.0f) == doctest::Approx(98.5714f).epsilon(1e-4));
    CHECK(rpm.arcs[1].v0 == 5500.0f);
    const GaugeSpec& vsi = gaugeSpec(kVsi);
    CHECK(needleAngleDeg(vsi, 0.0f) == doctest::Approx(-90.0f));        // 9 o'clock
    CHECK(needleAngleDeg(vsi, 5.0f) == doctest::Approx(80.0f));
    CHECK(needleAngleDeg(vsi, -5.0f) == doctest::Approx(-260.0f));
    CHECK(gaugeSpec(kCht).redlines[0] == 150.0f);
    CHECK(gaugeSpec(kEgt).redlines[0] == 800.0f);
    CHECK(gaugeSpec(kOilT).redlines[0] == 140.0f);
    CHECK(gaugeSpec(kOilP).redlines[0] == 0.8f);
    CHECK(gaugeSpec(kOilP).redlines[1] == 7.0f);
    for (int i = 0; i < kGaugeCount; ++i) {
        const GaugeSpec& s = gaugeSpec(i);
        CHECK(s.vMax > s.vMin);
        for (int a = 0; a < s.nArcs; ++a) {
            CHECK(s.arcs[a].v0 >= s.vMin);
            CHECK(s.arcs[a].v1 <= s.vMax);
            CHECK(s.arcs[a].v1 > s.arcs[a].v0);
        }
    }
    float h100 = 0, h1000 = 0;
    altimeterHands(2650.0f, h100, h1000);
    CHECK(h100 == doctest::Approx(234.0f));
    CHECK(h1000 == doctest::Approx(95.4f));
    altimeterHands(-50.0f, h100, h1000);
    CHECK(h100 == doctest::Approx(342.0f));
}

TEST_CASE("7b gauges: needle lag is first order with tau 0.15 s") {
    ui::GaugePanel g;
    ui::GaugeValues v;
    v.iasKmh = 100.0f;
    g.setValues(v);
    g.update(0.15f);
    CHECK(g.shown().iasKmh == doctest::Approx(100.0f * (1.0f - std::exp(-1.0f))).epsilon(1e-4));
    for (int i = 0; i < 120; ++i) g.update(1.0f / 60.0f);
    CHECK(g.shown().iasKmh == doctest::Approx(100.0f).epsilon(1e-3));
}

TEST_CASE("7b hud: warnings and touch layout") {
    ui::HudInputs in;
    in.engineRunning = true;
    in.rpm = 4500.0f;
    in.fuelL = 40.0f;
    in.iasKmh = 110.0f;
    CHECK(ui::hudWarnings(in) == 0u);
    in.iasKmh = 177.0f;
    CHECK((ui::hudWarnings(in) & ui::kWarnVne) != 0u);
    in.engineRunning = false;
    CHECK((ui::hudWarnings(in) & ui::kWarnEngineOff) != 0u);
    in.stallWarning = true;
    in.fuelL = 5.0f;
    CHECK(ui::hudWarnings(in) == (ui::kWarnStall | ui::kWarnEngineOff | ui::kWarnVne | ui::kWarnLowFuel));
    for (int h : {480, 720, 1080}) {
        const int w = h * 16 / 9;
        const ui::TouchLayout t = ui::touchLayout(w, h);
        CHECK(t.throttle[0] > 0.5f * float(w));
        CHECK(t.throttle[2] < float(w));
        CHECK(t.throttle[3] < float(h));
        CHECK(t.look[0] - t.look[2] > 0.0f);
        CHECK(t.brake[0] + t.brake[2] < t.throttle[0]);
    }
}

TEST_CASE("7b font: glyph coverage and stroke distances") {
    const char* needed = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ.,-+/:%^<>()= x";
    for (const char* p = needed; *p; ++p) {
        INFO("glyph ", *p);
        REQUIRE(ui::Font::strokes(*p) != nullptr);
        const char* s = ui::Font::strokes(*p);
        size_t pts = 0;
        for (const char* q = s; *q; ++q) {
            if (*q == ' ') continue;
            ++pts;
            CHECK(((*q >= '0' && *q <= '9') || (*q >= 'a' && *q <= 'c')));
        }
        CHECK(pts % 2 == 0);
    }
    CHECK(ui::Font::strokeDistance('I', 4.0f, 6.0f) == doctest::Approx(0.0f));
    CHECK(ui::Font::strokeDistance('-', 4.0f, 9.0f) == doctest::Approx(3.0f));
    CHECK(ui::Font::strokeDistance('0', 4.0f, 6.0f) == doctest::Approx(4.0f));
    CHECK(ui::Batch::textWidth(12.0f, "ABC") == doctest::Approx(28.0f));
}

TEST_CASE("7b clouds: weather map profiles and single-cloud footprint") {
    using clouds::WeatherMap;
    CHECK(WeatherMap::coverageProfile(0.0f) == doctest::Approx(1.0f));
    CHECK(WeatherMap::coverageProfile(1.0f) == 0.0f);
    CHECK(WeatherMap::domeProfile(0.0f) == doctest::Approx(1.0f));
    CHECK(WeatherMap::domeProfile(0.99f) > 0.3f);
    CumulusCloud c;
    c.posNed = {1000.0, -500.0, -1200.0};
    c.baseMsl = 1200.0;
    c.topMsl = 1800.0;
    c.radius = 600.0;
    c.lifetime = 1200.0;
    WeatherMap m;
    m.configure(256, 50.0f);
    const auto t0 = std::chrono::steady_clock::now();
    m.build(&c, 1, 600.0, 0.0, 0.0, 1e7);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    std::printf("[7b weather] 256^2 build with 1 cloud: %.2f ms\n", ms);
    CHECK(m.coverage(-500.0, -1000.0) > 0.9f);   // render x = east, z = -north
    CHECK(m.top(-500.0, -1000.0) > 0.85f);
    CHECK(m.coverage(-500.0 + 700.0, -1000.0) < 0.05f);
    CHECK(m.coverage(3000.0, 3000.0) == 0.0f);
}

TEST_CASE("7b clouds: noise volume is deterministic and tileable") {
    std::vector<uint8_t> a, b;
    clouds::generateCloudNoise(16, 4, 42, a);
    clouds::generateCloudNoise(16, 4, 42, b);
    REQUIRE(a.size() == size_t(16 * 16 * 16 * 4));
    CHECK(a == b);
    const float p0 = clouds::perlinTileable(0.3f, 1.7f, 2.2f, 4, 9), p1 = clouds::perlinTileable(4.3f, 1.7f, 2.2f, 4, 9);
    CHECK(p0 == doctest::Approx(p1).epsilon(1e-5));
    const float w0 = clouds::worleyTileable(0.3f, 1.7f, 2.2f, 4, 9), w1 = clouds::worleyTileable(0.3f, 5.7f, 2.2f, 4, 9);
    CHECK(w0 == doctest::Approx(w1).epsilon(1e-5));
}
