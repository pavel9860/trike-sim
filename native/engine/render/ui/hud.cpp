#include "render/ui/hud.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace trike::render::ui {
namespace {

constexpr Color kWhite{255, 255, 255, 255};
constexpr Color kSoft{232, 238, 244, 215};
constexpr Color kShade{8, 12, 18, 96};
constexpr Color kLine{255, 255, 255, 80};
constexpr Color kRed{232, 52, 40, 235};
constexpr Color kAmber{255, 184, 28, 240};
constexpr Color kAccent{86, 176, 255, 225};

input::RectPx rectOf(float x0, float y0, float x1, float y1) {
    return {static_cast<double>(x0), static_cast<double>(y0), static_cast<double>(x1), static_cast<double>(y1)};
}

}  // namespace

TouchLayout touchLayout(int w, int h) {
    const float fw = static_cast<float>(w), fh = static_cast<float>(h), u = fh / 720.0f;
    TouchLayout l;
    l.throttle[0] = fw - 84.0f * u;
    l.throttle[1] = 200.0f * u;
    l.throttle[2] = fw - 24.0f * u;
    l.throttle[3] = fh - 130.0f * u;
    l.brake[2] = 46.0f * u;
    l.brake[0] = l.throttle[0] - 14.0f * u - l.brake[2];
    l.brake[1] = fh - 80.0f * u;
    l.look[2] = 82.0f * u;
    l.look[0] = 150.0f * u;
    l.look[1] = fh - 140.0f * u;
    return l;
}

uint32_t hudWarnings(const HudInputs& in) {
    uint32_t w = 0;
    if (in.stallWarning) w |= kWarnStall;
    if (!in.engineRunning) w |= kWarnEngineOff;
    if (in.iasKmh >= kVneKmh) w |= kWarnVne;
    if (in.fuelL < kLowFuelL) w |= kWarnLowFuel;
    return w;
}

bool Hud::init(Renderer&, std::string* log) {
    return gpu_.init("ui_sdf", "float sceneShadow(vec3 p) { return 1.0; }\n", kCapacity, log);
}

// Text with a soft dark surround so that it reads against bright sky and ground.
void Hud::label(float x, float y, float size, const char* s, Color c, Align a) {
    batch_.text(*font_, x, y, size, s, {0, 0, 0, static_cast<uint8_t>(c.a * 9 / 20)}, a, 0.140f);
    batch_.text(*font_, x, y, size, s, c, a, 0.068f);
}

void Hud::button(const input::RectPx& r, const char* text, bool lit, bool held, float u) {
    const float x0 = static_cast<float>(r.x0), y0 = static_cast<float>(r.y0), x1 = static_cast<float>(r.x1),
                y1 = static_cast<float>(r.y1);
    const float cx = 0.5f * (x0 + x1), cy = 0.5f * (y0 + y1), hw = 0.5f * (x1 - x0) - 1.0f,
                hh = 0.5f * (y1 - y0) - 1.0f;
    if (hw <= 2.0f || hh <= 2.0f) return;
    const float radius = 0.26f * std::min(hw, hh) + 2.0f * u;
    batch_.rect(cx, cy, hw, hh, radius,
                held ? Color{205, 222, 245, 160} : (lit ? Color{38, 118, 200, 180} : Color{16, 22, 30, 118}));
    batch_.rect(cx, cy, hw, hh, radius, lit ? kAccent : kLine, std::max(1.0f, 1.4f * u));

    const float room = 2.0f * hw * 0.90f, biggest = std::min(15.0f * u, 0.42f * hh);
    const float oneLine = std::min(biggest, room / std::max(1.0f, Batch::textWidth(1.0f, text)));
    const char* space = std::strrchr(text, ' ');
    if (space && oneLine < 0.8f * biggest && space - text < 12) {  // two lines read better than tiny text
        char first[16] = {};
        std::memcpy(first, text, static_cast<size_t>(space - text));
        const float longest = std::max(Batch::textWidth(1.0f, first), Batch::textWidth(1.0f, space + 1));
        const float size = std::min({biggest, room / longest, 0.55f * hh});
        label(cx, cy - size * 0.75f, size, first, kWhite);
        label(cx, cy + size * 0.75f, size, space + 1, kWhite);
    } else {
        label(cx, cy, oneLine, text, kWhite);
    }
}

void Hud::build(float w, float h) {
    const float u = h / 720.0f, mid = 0.5f * w;
    const TouchLayout def = touchLayout(static_cast<int>(w), static_cast<int>(h));
    const input::TouchLayout* in = in_.layout;
    const input::RectPx thr = in ? in->throttleZone
                                 : rectOf(def.throttle[0], def.throttle[1], def.throttle[2], def.throttle[3]);
    const input::RectPx brk = in ? in->brakeZone
                                 : rectOf(def.brake[0] - def.brake[2], def.brake[1] - def.brake[2],
                                          def.brake[0] + def.brake[2], def.brake[1] + def.brake[2]);
    const uint32_t warn = hudWarnings(in_);
    char buf[24];

    // Heading tape, within +-190 u of the centre.
    {
        const float half = 180.0f * u, y = 30.0f * u, ppd = 3.4f * u;
        batch_.rect(mid, y, half + 8.0f * u, 21.0f * u, 14.0f * u, kShade);
        const float hdg = std::fmod(std::fmod(in_.headingDeg, 360.0f) + 360.0f, 360.0f);
        const float base = std::floor(hdg / 5.0f) * 5.0f;
        for (int i = -11; i <= 11; ++i) {
            const float a = base + 5.0f * static_cast<float>(i);
            const float x = mid + (a - hdg) * ppd;
            const float edge = std::fabs(x - mid) / half;
            if (edge > 1.0f) continue;
            const float fade = edge < 0.75f ? 1.0f : (1.0f - edge) * 4.0f;
            const int deg = (static_cast<int>(std::lround(a)) + 720) % 360;
            const bool major = deg % 30 == 0;
            batch_.line(x, y + 8.0f * u, x, y + (major ? 17.0f : 13.0f) * u, 0.9f * u, 0.9f * u, kSoft.alpha(fade));
            if (!major) continue;
            const char* card = deg == 0 ? "N" : (deg == 90 ? "E" : (deg == 180 ? "S" : (deg == 270 ? "W" : nullptr)));
            if (!card) std::snprintf(buf, sizeof buf, "%d", deg / 10);
            label(x, y - 5.0f * u, 14.0f * u, card ? card : buf, (card ? kAmber : kSoft).alpha(fade));
        }
        batch_.triangle(mid, y + 23.0f * u, 5.0f * u, 0.0f, kWhite);
        std::snprintf(buf, sizeof buf, "%03d", static_cast<int>(std::lround(hdg)) % 360);
        batch_.rect(mid, y + 42.0f * u, 30.0f * u, 12.0f * u, 6.0f * u, kShade);
        label(mid, y + 42.0f * u, 15.0f * u, buf, kWhite);
    }

    // Speed beside the throttle side, altitude with climb rate on the other.
    const bool thrLeft = static_cast<float>(thr.x0 + thr.x1) < w;
    const float leftX = thrLeft ? static_cast<float>(thr.x1) + 90.0f * u : 96.0f * u;
    const float rightX = thrLeft ? w - 110.0f * u : static_cast<float>(thr.x0) - 110.0f * u;
    const float readY = 0.36f * h;
    auto readout = [&](float cx, const char* value, const char* unit, Color c) {
        batch_.rect(cx, readY, 64.0f * u, 33.0f * u, 16.0f * u, kShade);
        label(cx, readY - 6.0f * u, 30.0f * u, value, c);
        label(cx, readY + 20.0f * u, 11.0f * u, unit, kSoft);
    };
    std::snprintf(buf, sizeof buf, "%d", static_cast<int>(std::lround(in_.iasKmh)));
    readout(leftX, buf, "KM/H", (warn & kWarnVne) ? kRed : ((warn & kWarnStall) ? kAmber : kWhite));
    std::snprintf(buf, sizeof buf, "%d", static_cast<int>(std::lround(in_.altitudeM)));
    readout(rightX, buf, "M", kWhite);
    {
        const float vs = std::fabs(in_.vsMs) < 0.05f ? 0.0f : in_.vsMs;
        std::snprintf(buf, sizeof buf, "%+.1f M/S", static_cast<double>(vs));
        label(rightX, readY + 50.0f * u, 14.0f * u, buf, vs < -2.5f ? kAmber : kSoft);
        const float t = std::max(-1.0f, std::min(1.0f, vs / 5.0f));
        const float bx = rightX + 75.0f * u;
        batch_.line(bx, readY - 32.0f * u, bx, readY + 32.0f * u, 2.0f * u, 2.0f * u, kShade);
        if (vs != 0.0f) batch_.line(bx, readY, bx, readY - 32.0f * u * t, 2.6f * u, 2.6f * u, vs > 0 ? kAccent : kAmber);
        batch_.line(bx - 5.0f * u, readY, bx + 2.0f * u, readY, u, u, kWhite);
    }
    batch_.rect(leftX, readY + 61.0f * u, 56.0f * u, 24.0f * u, 10.0f * u, kShade);
    std::snprintf(buf, sizeof buf, "RPM %d", static_cast<int>(std::lround(in_.rpm / 10.0f)) * 10);
    label(leftX, readY + 50.0f * u, 14.0f * u, buf, in_.rpm > 5800.0f ? kRed : kSoft);
    std::snprintf(buf, sizeof buf, "FUEL %d L", static_cast<int>(std::lround(in_.fuelL)));
    label(leftX, readY + 72.0f * u, 14.0f * u, buf, (warn & kWarnLowFuel) ? kAmber : kSoft);

    // Warnings, most urgent first, then the message line.
    float y = 102.0f * u;
    {
        struct W {
            uint32_t bit;
            const char* text;
            Color c;
        };
        const W list[] = {{kWarnStall, "STALL", kRed},
                          {kWarnVne, "OVERSPEED", kRed},
                          {kWarnEngineOff, "ENGINE OFF", kAmber},
                          {kWarnLowFuel, "LOW FUEL", kAmber}};
        for (const W& e : list) {
            if (!(warn & e.bit)) continue;
            const float tw = Batch::textWidth(17.0f * u, e.text);
            batch_.rect(mid, y, 0.5f * tw + 18.0f * u, 16.0f * u, 9.0f * u, {12, 12, 16, 170});
            batch_.rect(mid, y, 0.5f * tw + 18.0f * u, 16.0f * u, 9.0f * u, e.c, 2.0f * u);
            batch_.text(*font_, mid, y, 17.0f * u, e.text, e.c, Align::Centre, 0.085f);
            y += 39.0f * u;
        }
    }
    if (in_.message && *in_.message) {
        const float size = std::min(17.0f * u, 0.62f * w / std::max(1.0f, Batch::textWidth(1.0f, in_.message)));
        label(mid, y + 4.0f * u, size, in_.message, kWhite);
    }

    // Throttle: a tall pill filled from the bottom, the setting above it.
    {
        const float x0 = static_cast<float>(thr.x0), x1 = static_cast<float>(thr.x1), y0 = static_cast<float>(thr.y0),
                    y1 = static_cast<float>(thr.y1);
        const float cx = 0.5f * (x0 + x1), top = y0 + 22.0f * u, bottom = y1 - 3.0f * u;
        const float cy = 0.5f * (top + bottom), hh = std::max(4.0f, 0.5f * (bottom - top));
        const float hw = std::max(4.0f, std::min(0.36f * (x1 - x0), 24.0f * u));
        const float t = std::max(0.0f, std::min(1.0f, in_.throttle));
        batch_.rect(cx, cy, hw + 2.0f * u, hh + 2.0f * u, hw + 2.0f * u, {0, 0, 0, 62});
        batch_.rect(cx, cy, hw, hh, hw, {24, 30, 38, 132});
        if (t > 0.001f) batch_.fill(cx, cy, hw, hh, hw, t, {244, 246, 250, 232});
        batch_.rect(cx, cy, hw, hh, hw, kLine, 1.4f * u);
        std::snprintf(buf, sizeof buf, "%d%%", static_cast<int>(std::lround(t * 100.0f)));
        label(cx, y0 + 10.0f * u, 13.0f * u, buf, kWhite);
    }
    button(brk, "BRAKE", in_.brake, false, u);

    // Look stick: floats under the thumb, rests faintly in its zone.
    {
        float x = def.look[0], yc = def.look[1], radius = def.look[2], k = 0.55f, size = 0.7f;
        if (in) {
            radius = static_cast<float>(in->lookRadiusPx);
            x = static_cast<float>(0.5 * (in->lookZone.x0 + in->lookZone.x1));
            yc = static_cast<float>(in->lookZone.y1) - radius - 26.0f * u;
        }
        if (in_.touch)
            for (const input::Pointer& p : in_.touch->ptr)
                if (p.id >= 0 && p.role == input::PointerRole::Look) {
                    x = static_cast<float>(p.x0);
                    yc = static_cast<float>(p.y0);
                    k = size = 1.0f;
                }
        radius *= size;  // the resting ring is small and unobtrusive
        batch_.circle(x, yc, radius, {20, 26, 34, static_cast<uint8_t>(62.0f * k)});
        batch_.circle(x, yc, radius, kLine.alpha(k), 1.4f * u);
        const float lx = in_.touch ? static_cast<float>(in_.touch->lookX) : in_.lookX;
        const float ly = in_.touch ? static_cast<float>(in_.touch->lookY) : in_.lookY;
        batch_.circle(x + lx * radius * 0.66f, yc - ly * radius * 0.66f, radius * 0.36f,
                      {236, 242, 250, static_cast<uint8_t>(150.0f * k)});
        label(x, yc + radius + 11.0f * u, 11.0f * u, "LOOK", kSoft.alpha(k));
    }

    if (in_.paused) batch_.rect(mid, 0.5f * h, mid, 0.5f * h, 0.0f, {4, 8, 14, 110});
    if (in) {
        for (int i = 0; i < in->buttonCount && i < input::kMaxButtons; ++i) {
            const char* text = in_.labels[i];
            if (!text) continue;
            const bool held = in_.touch && ((in_.touch->buttonHeld >> i) & 1u);
            button(in->buttons[i], text, (in_.buttonsLit >> i) & 1u, held, u);
        }
    }
    if (in_.paused) label(mid, 0.5f * h, 40.0f * u, "PAUSED", kWhite);
}

void Hud::draw(const FrameContext& ctx) {
    lastInstances_ = 0;
    if (!font_) return;
    Renderer& r = ctx.renderer;
    const float w = static_cast<float>(r.width()), h = static_cast<float>(r.height());
    batch_.clear();
    batch_.setYDown(true);
    build(w, h);
    lastInstances_ = batch_.size();
    gpu_.upload(batch_);
    Mat4 m;
    m.at(0, 0) = 2.0f / w;
    m.at(1, 1) = -2.0f / h;
    m.at(0, 3) = -1.0f;
    m.at(1, 3) = 1.0f;
    gl::StateCache& st = ctx.state;
    st.depth(false, false, gl::DepthFunc::Always);
    st.blend(gl::Blend::Premultiplied);
    st.cull(gl::Cull::Off);
    gpu_.draw(st, 0, batch_.size(), m.m, false, font_->texture());
    r.countDraw(static_cast<long long>(batch_.size()) * 2);
}

}  // namespace trike::render::ui
