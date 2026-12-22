// Flight HUD: heading tape, airspeed / altitude / climb read-outs, warnings and the touch controls, batched into
// one instanced draw. All coordinates are output pixels, y down. Controls are drawn exactly in the rectangles of the
// application's input layout.
#pragma once
#include <cstdint>

#include "input/touch.h"
#include "render/renderer.h"
#include "render/ui/font.h"

namespace trike::render::ui {

// Default arrangement, used only while the application passes no input layout.
struct TouchLayout {
    float throttle[4]{};  // slider: x0, y0, x1, y1
    float brake[3]{};     // round button: centre x, y, radius
    float look[3]{};      // look stick: centre x, y, radius
};
TouchLayout touchLayout(int w, int h);  // w x h landscape

struct HudInputs {
    float iasKmh{0}, altitudeM{0}, vsMs{0}, headingDeg{0}, bankDeg{0};
    float rpm{0}, fuelL{0};  // engine rpm
    bool engineRunning{false}, stallWarning{false};
    float throttle{0};         // lever 0..1
    float lookX{0}, lookY{0};  // stick deflection -1..1, y up
    bool brake{false};
    bool paused{false};
    const input::TouchLayout* layout{nullptr};  // null: touchLayout(width, height); must outlive the frame
    const input::TouchState* touch{nullptr};    // held buttons and the floating look stick; may be null
    // Per layout button: caption (up to 9 characters, split at a space onto two lines when narrow; must stay valid
    // during the frame; null = not drawn) and latched state.
    const char* labels[input::kMaxButtons]{};
    uint32_t buttonsLit{0};         // bit per button
    const char* message{nullptr};   // centred line, null = none
};

enum : uint32_t { kWarnStall = 1u << 0, kWarnEngineOff = 1u << 1, kWarnVne = 1u << 2, kWarnLowFuel = 1u << 3 };
constexpr float kVneKmh = 177.0f;  // Pegasus GT450 never-exceed speed
constexpr float kLowFuelL = 10.0f;
uint32_t hudWarnings(const HudInputs& in);

class Hud final : public IRenderFeature {
public:
    const char* name() const override { return "hud"; }
    uint32_t passMask() const override { return passBit(Pass::UI); }
    bool init(Renderer& r, std::string* log) override;
    void draw(const FrameContext& ctx) override;
    void onContextLost() override { gpu_.reset(); }

    void setFont(const Font* f) { font_ = f; }  // required to draw
    void setInputs(const HudInputs& in) { in_ = in; }
    size_t lastInstances() const { return lastInstances_; }

private:
    static constexpr size_t kCapacity = 1000;
    void build(float w, float h);
    void label(float x, float y, float size, const char* s, Color c, Align a = Align::Centre);
    void button(const input::RectPx& r, const char* text, bool lit, bool held, float u);

    HudInputs in_;
    const Font* font_ = nullptr;
    Batch batch_{kCapacity};
    BatchRenderer gpu_;
    size_t lastInstances_ = 0;
};

}  // namespace trike::render::ui
