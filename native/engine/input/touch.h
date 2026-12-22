// Multi-touch reducer: a pure function (state, layout, event) -> state, no allocation.
// Coordinates are window pixels, y down. A pointer keeps the role of the zone it first touched.
#pragma once

namespace trike::input {

constexpr int kMaxPointers = 10;
constexpr int kMaxButtons = 8;

enum class TouchType { Down, Move, Up, Cancel };

struct TouchEvent {
    TouchType type{TouchType::Down};
    int id{-1};
    double x{0.0}, y{0.0};
};

struct RectPx {
    double x0{0.0}, y0{0.0}, x1{0.0}, y1{0.0};
    bool contains(double x, double y, double slop = 0.0) const {
        return x >= x0 - slop && x <= x1 + slop && y >= y0 - slop && y <= y1 + slop;
    }
};

struct TouchLayout {
    double widthPx{0.0}, heightPx{0.0};
    RectPx throttleZone{};
    double throttleTravelPx{1.0};     // drag distance for 0..1
    double throttleHysteresis{0.01};  // backlash that hides finger tremor
    RectPx brakeZone{};
    RectPx lookZone{};
    double lookRadiusPx{1.0};
    double lookOn{0.10}, lookOff{0.06};  // radial deadzone with hysteresis (fraction of radius)
    int buttonCount{0};
    RectPx buttons[kMaxButtons]{};
    double buttonSlopPx{0.0};

    // Look stick on the left, throttle strip and brake on the right, four buttons top left. The remaining four
    // button slots are free for the application (there is room for them top right).
    static TouchLayout makeDefault(double widthPx, double heightPx, double dpi);
    // Left-right mirror: throttle and brake on the left, look stick on the right.
    TouchLayout mirrored() const;
};

enum class PointerRole { None, Throttle, Brake, Look, Button };

struct Pointer {
    int id{-1};
    PointerRole role{PointerRole::None};
    int button{-1};
    double x0{0.0}, y0{0.0};  // touch-down point (look stick centre)
    double y{0.0};            // last y (throttle drag)
};

struct TouchState {
    Pointer ptr[kMaxPointers]{};
    double throttle{0.0};     // [0, 1], with hysteresis
    double throttleRaw{0.0};  // [0, 1]
    bool brake{false};
    bool lookActive{false};
    double lookX{0.0}, lookY{0.0};  // unit disc, right and up positive
    unsigned buttonHeld{0};         // bit i: button i pressed
    unsigned buttonClicks[kMaxButtons]{};  // running count of completed presses
};

TouchState reduceTouch(const TouchState& s, const TouchLayout& layout, const TouchEvent& e);

}  // namespace trike::input
