// Dashboard instruments drawn on the 3D panel of the trike: dials with scales and limit arcs, needles with
// thickness shadow, glass glare, compass, slip ball and the ignition / start switches.
// Instrument lag belongs to the simulation; the panel only damps the needles (first order, 0.15 s).
#pragma once
#include <cstdint>
#include <string>

#include "render/renderer.h"
#include "render/ui/font.h"

namespace trike::render::aircraft {
class AircraftRenderer;
}

namespace trike::render::ui {

enum GaugeId { kAsi, kAlt, kVsi, kRpm, kCht, kEgt, kOilT, kOilP, kFuel, kGaugeCount };

struct GaugeArc {
    float v0, v1;
    Color colour;
};

struct GaugeSpec {
    const char* name;
    const char* unit;
    float vMin, vMax;
    float a0, a1;  // needle angle at vMin / vMax, degrees clockwise from 12 o'clock
    float major, minor;  // tick spacing
    float labelScale;    // printed number = value * labelScale
    int nArcs;
    GaugeArc arcs[3];
    int nRed;
    float redlines[2];
};

// Limits: Pegasus GT450 flight envelope and Rotax 912 UL operator's manual figures.
const GaugeSpec& gaugeSpec(int id);
float needleAngleDeg(const GaugeSpec& s, float value);
// Two-hand altimeter: one turn per 1000 m and per 10 000 m [deg clockwise from 12 o'clock].
void altimeterHands(float altitudeM, float& hundredsDeg, float& thousandsDeg);

struct GaugeValues {
    float iasKmh{0}, altitudeM{0}, vsiMs{0}, rpm{0};
    float chtC{15}, egtC{15}, oilTC{15}, oilPBar{0}, fuelL{0};
    float headingDeg{0};
    float slip{0};  // ball position, -1 .. 1 (positive = right)
    bool ignA{false}, ignB{false}, starter{false};
};

class GaugePanel final : public IRenderFeature {
public:
    GaugePanel() = default;
    const char* name() const override { return "gauges"; }
    uint32_t passMask() const override { return passBit(Pass::Transparent); }
    bool nearObject() const override { return true; }
    bool init(Renderer& r, std::string* log) override;
    void draw(const FrameContext& ctx) override;
    void onContextLost() override;

    void setAircraft(aircraft::AircraftRenderer* a) { aircraft_ = a; }  // places the panel; required to draw
    void setValues(const GaugeValues& v) { target_ = v; }
    void update(float dt);
    void snap() { shown_ = target_; }  // needles jump to the values (first frame, tests)
    const GaugeValues& shown() const { return shown_; }

    const Font& font() const { return font_; }
    size_t lastInstances() const { return lastInstances_; }

private:
    static constexpr size_t kCapacity = 1400;
    void buildFaces();
    void buildNeedles();
    void buildGlass();

    aircraft::AircraftRenderer* aircraft_ = nullptr;
    GaugeValues target_, shown_;
    Font font_;
    Batch batch_{kCapacity};
    BatchRenderer gpu_;
    size_t lastInstances_ = 0;
};

}  // namespace trike::render::ui
