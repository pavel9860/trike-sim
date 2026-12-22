// Android glue logic without NDK dependencies, so it is unit-tested on the host (tests/platform).
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

#include "app/quality.h"
#include "input/touch.h"

namespace trike::plat {

// ---- touch: values of AMOTION_EVENT_ACTION_* ----
constexpr int kActionDown = 0, kActionUp = 1, kActionMove = 2, kActionCancel = 3;
constexpr int kActionPointerDown = 5, kActionPointerUp = 6;

struct MotionPointer {
    int id;
    float x, y;
};

// Returns the number of events written to out (at most cap).
inline int decodeMotion(int action, int actionIndex, const MotionPointer* p, int count, input::TouchEvent* out, int cap) {
    using input::TouchType;
    auto ev = [&](TouchType t, int i) {
        return input::TouchEvent{t, p[i].id, static_cast<double>(p[i].x), static_cast<double>(p[i].y)};
    };
    auto one = [&](TouchType t, int i) {
        if (i < 0 || i >= count || cap < 1) return 0;
        out[0] = ev(t, i);
        return 1;
    };
    switch (action) {
        case kActionDown: return one(TouchType::Down, 0);
        case kActionUp: return one(TouchType::Up, 0);
        case kActionPointerDown: return one(TouchType::Down, actionIndex);
        case kActionPointerUp: return one(TouchType::Up, actionIndex);
        case kActionMove:
        case kActionCancel: {
            const int n = std::min(count, cap);
            for (int i = 0; i < n; ++i) out[i] = ev(action == kActionMove ? TouchType::Move : TouchType::Cancel, i);
            return n;
        }
        default: return 0;
    }
}

// ---- system gesture exclusion ----
struct IRect {
    int l, t, r, b;
};
constexpr int kMaxExclusionRects = 6;
constexpr double kMaxExclusionDp = 200.0;  // Android honours at most this height per edge
constexpr double kEdgeDp = 40.0;           // the back gesture starts closer to the edge than this

// Rectangles at the left and right edges that cover the controls there, most important control first.
inline int gestureExclusionRects(const input::TouchLayout& l, double dpi, IRect* out) {
    if (!(l.widthPx > 0.0) || !(l.heightPx > 0.0) || !(dpi > 0.0)) return 0;
    const double dp = dpi / 160.0, edge = kEdgeDp * dp;
    double left[2] = {kMaxExclusionDp * dp, kMaxExclusionDp * dp};
    const input::RectPx zones[3] = {l.throttleZone, l.brakeZone, l.lookZone};
    int n = 0;
    for (const input::RectPx& z : zones) {
        if (!(z.x1 > z.x0) || !(z.y1 > z.y0)) continue;
        for (int side = 0; side < 2 && n < kMaxExclusionRects; ++side) {
            if (side == 0 ? z.x0 > edge : z.x1 < l.widthPx - edge) continue;
            const double y0 = std::max(0.0, z.y0), y1 = std::min(l.heightPx, z.y1);
            const double h = std::min(y1 - y0, left[side]);
            if (h < 8.0 * dp) continue;
            const double mid = 0.5 * (y0 + y1);  // the middle of a zone taller than the budget
            const int t = static_cast<int>(std::ceil(mid - 0.5 * h)), b = static_cast<int>(std::floor(mid + 0.5 * h));
            const int w = static_cast<int>(l.widthPx), e = std::min(w, static_cast<int>(edge));
            out[n++] = side == 0 ? IRect{0, t, e, b} : IRect{w - e, t, w, b};
            left[side] -= h;
        }
    }
    return n;
}

// ---- thermal: values of AThermalStatus ----
constexpr int kThermalError = -1, kThermalNone = 0, kThermalLight = 1, kThermalModerate = 2, kThermalSevere = 3;

// 30 fps from SEVERE until the phone is back at LIGHT.
class FrameRateCap {
public:
    int update(int status) {
        if (status >= kThermalSevere) capped_ = true;
        else if (status >= kThermalNone && status <= kThermalLight) capped_ = false;
        return capped_ ? 30 : 60;
    }

private:
    bool capped_{false};
};

// ---- vibrator ----
struct HapticCommand {
    bool send;
    int amplitude;   // 0 = cancel
    int durationMs;
};

// Keeps the number of vibrator service calls down.
class HapticLimiter {
public:
    explicit HapticLimiter(double minIntervalS) : min_(minIntervalS) {}
    bool allow(const HapticCommand& c, double t) {
        if (!c.send) return false;
        if (c.amplitude <= 0) {
            if (!on_) return false;
            on_ = false;
            return true;
        }
        if (on_ && t - last_ < min_) return false;
        on_ = true;
        last_ = t;
        return true;
    }
    void reset() { on_ = false; }

private:
    double min_, last_{0.0};
    bool on_{false};
};

// ---- quality ----
// The kernel reserves part of the installed RAM, so a "4 GB" phone reports about 3.7 GiB.
inline QualityTier defaultQualityForRam(uint64_t bytes) {
    constexpr uint64_t kLowBelow = 3ull * 1024 * 1024 * 1024;
    return bytes != 0 && bytes < kLowBelow ? QualityTier::Low : QualityTier::Medium;
}

}  // namespace trike::plat
