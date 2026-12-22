#include "input/touch.h"

#include <cmath>

#include "core/math.h"

namespace trike::input {
namespace {

void dragThrottle(TouchState& s, const TouchLayout& l, Pointer& p, double y) {
    const double travel = l.throttleTravelPx > 1.0 ? l.throttleTravelPx : 1.0;
    s.throttleRaw = clamp(s.throttleRaw + (p.y - y) / travel, 0.0, 1.0);
    p.y = y;
    const double r = s.throttleRaw, h = l.throttleHysteresis;
    if (r >= 1.0 || r <= 0.0) s.throttle = r;  // the end stops are always reachable
    else if (r > s.throttle + h) s.throttle = r - h;
    else if (r < s.throttle - h) s.throttle = r + h;
}

void moveLook(TouchState& s, const TouchLayout& l, const Pointer& p, double x, double y) {
    const double radius = l.lookRadiusPx > 1.0 ? l.lookRadiusPx : 1.0;
    const double dx = (x - p.x0) / radius, dy = (p.y0 - y) / radius;
    const double r = std::hypot(dx, dy);
    s.lookActive = r > (s.lookActive ? l.lookOff : l.lookOn);
    s.lookX = s.lookY = 0.0;
    if (s.lookActive) {
        const double m = (std::fmin(r, 1.0) - l.lookOff) / (1.0 - l.lookOff);
        s.lookX = dx / r * m;
        s.lookY = dy / r * m;
    }
}

bool roleTaken(const TouchState& s, PointerRole role, int button) {
    for (const Pointer& p : s.ptr)
        if (p.id >= 0 && p.role == role && (role != PointerRole::Button || p.button == button)) return true;
    return false;
}

void release(TouchState& s, Pointer& p) {
    const PointerRole role = p.role;
    const int button = p.button;
    p = Pointer{};
    if (role == PointerRole::Look) {
        s.lookActive = false;
        s.lookX = s.lookY = 0.0;
    } else if (role == PointerRole::Brake) {
        s.brake = roleTaken(s, PointerRole::Brake, -1);
    } else if (role == PointerRole::Button) {
        s.buttonHeld &= ~(1u << button);
    }
}

void down(TouchState& s, const TouchLayout& l, const TouchEvent& e) {
    Pointer* slot = nullptr;
    for (Pointer& p : s.ptr) {
        if (p.id == e.id) release(s, p);  // a lost Up: restart this pointer
        if (p.id < 0 && !slot) slot = &p;
    }
    if (!slot) return;
    *slot = {e.id, PointerRole::None, -1, e.x, e.y, e.y};
    for (int i = 0; i < l.buttonCount && i < kMaxButtons; ++i) {
        if (!l.buttons[i].contains(e.x, e.y)) continue;
        if (!roleTaken(s, PointerRole::Button, i)) {
            slot->role = PointerRole::Button;
            slot->button = i;
            s.buttonHeld |= 1u << i;
        }
        return;
    }
    if (l.throttleZone.contains(e.x, e.y)) {
        // roleTaken() cannot see this slot yet: its role is still None.
        if (!roleTaken(s, PointerRole::Throttle, -1)) slot->role = PointerRole::Throttle;
    } else if (l.brakeZone.contains(e.x, e.y)) {
        slot->role = PointerRole::Brake;
        s.brake = true;
    } else if (l.lookZone.contains(e.x, e.y)) {
        if (!roleTaken(s, PointerRole::Look, -1)) slot->role = PointerRole::Look;
    }
}

}  // namespace

TouchState reduceTouch(const TouchState& in, const TouchLayout& l, const TouchEvent& e) {
    TouchState s = in;
    if (e.type == TouchType::Cancel) {
        for (Pointer& p : s.ptr)
            if (p.id >= 0) release(s, p);
        return s;
    }
    if (e.id < 0 || !std::isfinite(e.x) || !std::isfinite(e.y)) return s;
    if (e.type == TouchType::Down) {
        down(s, l, e);
        return s;
    }
    for (Pointer& p : s.ptr) {
        if (p.id != e.id) continue;
        const bool inside = p.role != PointerRole::Button || l.buttons[p.button].contains(e.x, e.y, l.buttonSlopPx);
        if (!inside) {
            s.buttonHeld &= ~(1u << p.button);  // dragged out: the press is cancelled for good
            p.role = PointerRole::None;
        }
        if (e.type == TouchType::Up) {  // the lift-off position does not move a control
            if (p.role == PointerRole::Button) ++s.buttonClicks[p.button];
            release(s, p);
        } else if (p.role == PointerRole::Throttle) {
            dragThrottle(s, l, p, e.y);
        } else if (p.role == PointerRole::Look) {
            moveLook(s, l, p, e.x, e.y);
        }
        break;
    }
    return s;
}

TouchLayout TouchLayout::makeDefault(double w, double h, double dpi) {
    TouchLayout l;
    l.widthPx = w;
    l.heightPx = h;
    const double dp = (dpi > 0.0 ? dpi : 160.0) / 160.0;
    const double gap = std::fmin(8.0 * dp, 0.02 * h);
    const double u = h / 720.0;  // HUD scale: the heading tape spans 380 u at the top centre

    const double side = std::fmax(0.0, std::fmin(std::fmin(48.0 * dp, 0.13 * h), (0.5 * w - 190.0 * u - 5.0 * gap) / 4.0));
    l.buttonCount = 4;
    for (int i = 0; i < l.buttonCount; ++i) {
        const double x = gap + i * (side + gap);
        l.buttons[i] = {x, gap, x + side, gap + side};
    }
    l.buttonSlopPx = 12.0 * dp;

    const double brakeW = std::fmin(110.0 * dp, 0.18 * w), brakeH = std::fmin(80.0 * dp, 0.2 * h);
    l.brakeZone = {w - gap - brakeW, h - gap - brakeH, w - gap, h - gap};
    const double top = side + 3.0 * gap;
    const double thrH = std::fmin(200.0 * dp, l.brakeZone.y0 - gap - top);
    const double thrW = std::fmin(72.0 * dp, 0.12 * w);
    l.throttleZone = {w - thrW, l.brakeZone.y0 - gap - thrH, w, l.brakeZone.y0 - gap};
    l.throttleTravelPx = 0.9 * thrH;
    l.lookZone = {0.0, std::fmax(top, 0.35 * h), 0.4 * w, h};
    l.lookRadiusPx = std::fmin(60.0 * dp, 0.2 * h);
    return l;
}

TouchLayout TouchLayout::mirrored() const {
    TouchLayout m = *this;
    const double w = widthPx;
    auto flip = [w](const RectPx& r) { return RectPx{w - r.x1, r.y0, w - r.x0, r.y1}; };
    m.throttleZone = flip(throttleZone);
    m.brakeZone = flip(brakeZone);
    m.lookZone = flip(lookZone);
    for (int i = 0; i < buttonCount && i < kMaxButtons; ++i) m.buttons[i] = flip(buttons[i]);
    return m;
}

}  // namespace trike::input
