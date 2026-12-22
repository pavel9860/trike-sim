#include "render/ui/gauges.h"

#include <cmath>
#include <cstdio>

#include "render/aircraft/aircraft_renderer.h"
#include "render/clouds/cloud_renderer.h"

namespace trike::render::ui {
namespace {

constexpr float kDeg2Rad = 3.14159265f / 180.0f;
constexpr Color kGreen{40, 170, 80, 255}, kYellow{235, 190, 30, 255}, kRed{225, 45, 35, 255};
constexpr Color kWhite{236, 238, 240, 255}, kDim{150, 155, 165, 255}, kFace{13, 14, 17, 255};
constexpr float kNaN = -1e9f;

const GaugeSpec kSpecs[kGaugeCount] = {
    {"AIRSPEED", "KM/H", 0, 200, -150, 150, 40, 10, 1.0f, 2, {{48, 128, kGreen}, {128, 177, kYellow}, {}}, 1, {177, kNaN}},
    {"ALT", "M", 0, 1000, 0, 360, 100, 20, 0.01f, 0, {{}, {}, {}}, 0, {kNaN, kNaN}},
    {"VARIO", "M/S", -5, 5, -260, 80, 1, 0.5f, 1.0f, 0, {{}, {}, {}}, 0, {kNaN, kNaN}},
    {"RPM", "x1000", 0, 7000, -150, 150, 1000, 250, 0.001f, 2, {{1800, 5500, kGreen}, {5500, 5800, kYellow}, {}}, 1, {5800, kNaN}},
    {"CHT", "C", 0, 160, -135, 135, 40, 20, 1.0f, 2, {{70, 135, kGreen}, {135, 150, kYellow}, {}}, 1, {150, kNaN}},
    {"EGT", "C", 300, 900, -135, 135, 200, 100, 1.0f, 2, {{500, 750, kGreen}, {750, 800, kYellow}, {}}, 1, {800, kNaN}},
    {"OIL T", "C", 40, 160, -135, 135, 40, 20, 1.0f, 2, {{90, 110, kGreen}, {110, 140, kYellow}, {}}, 1, {140, kNaN}},
    {"OIL P", "BAR", 0, 8, -135, 135, 2, 1, 1.0f, 3, {{0.8f, 2, kYellow}, {2, 5, kGreen}, {5, 7, kYellow}}, 2, {0.8f, 7.0f}},
    {"FUEL", "L", 0, 65, -135, 135, 20, 10, 1.0f, 2, {{0, 10, kRed}, {10, 65, kGreen}, {}}, 0, {kNaN, kNaN}},
};

float approach(float x, float to, float k) { return x + (to - x) * k; }

}  // namespace

const GaugeSpec& gaugeSpec(int id) { return kSpecs[id < 0 || id >= kGaugeCount ? 0 : id]; }

float needleAngleDeg(const GaugeSpec& s, float value) {
    float t = (value - s.vMin) / (s.vMax - s.vMin);
    t = t < 0.0f ? 0.0f : (t > 1.0f ? 1.0f : t);
    return s.a0 + (s.a1 - s.a0) * t;
}

void altimeterHands(float altitudeM, float& hundredsDeg, float& thousandsDeg) {
    auto turn = [](float x, float period) {
        float f = std::fmod(x, period);
        if (f < 0.0f) f += period;
        return f / period * 360.0f;
    };
    hundredsDeg = turn(altitudeM, 1000.0f);
    thousandsDeg = turn(altitudeM, 10000.0f);
}

void GaugePanel::update(float dt) {
    const float k = dt > 0.0f ? 1.0f - std::exp(-dt / 0.15f) : 0.0f;
    GaugeValues& s = shown_;
    const GaugeValues& t = target_;
    s.iasKmh = approach(s.iasKmh, t.iasKmh, k);
    s.altitudeM = approach(s.altitudeM, t.altitudeM, k);
    s.vsiMs = approach(s.vsiMs, t.vsiMs, k);
    s.rpm = approach(s.rpm, t.rpm, k);
    s.chtC = approach(s.chtC, t.chtC, k);
    s.egtC = approach(s.egtC, t.egtC, k);
    s.oilTC = approach(s.oilTC, t.oilTC, k);
    s.oilPBar = approach(s.oilPBar, t.oilPBar, k);
    s.fuelL = approach(s.fuelL, t.fuelL, k);
    s.headingDeg = std::fmod(s.headingDeg + std::remainder(t.headingDeg - s.headingDeg, 360.0f) * k + 360.0f, 360.0f);
    s.slip = approach(s.slip, t.slip, k);
    s.ignA = t.ignA;
    s.ignB = t.ignB;
    s.starter = t.starter;
}

bool GaugePanel::init(Renderer&, std::string* log) {
    if (!font_.build(log)) return false;
    const std::string shadow = std::string(clouds::kCloudShadow) + aircraft::AircraftRenderer::shadowGlsl() +
                               "float sceneShadow(vec3 p) { return cloudShadow(p) * trikeShadow(p); }\n";
    if (!gpu_.init("ui_panel", shadow, kCapacity, log)) return false;
    gpu_.program().bindBlock("CloudShadow", clouds::kShadowUboBinding);
    gpu_.program().sampler("uCloudShadowMap", clouds::kUnitShadow);
    return true;
}

void GaugePanel::onContextLost() {
    font_.reset();
    gpu_.reset();
}

void GaugePanel::buildFaces() {
    const aircraft::DashLayout dl;
    char buf[16];
    for (int id = 0; id < kGaugeCount; ++id) {
        const GaugeSpec& s = kSpecs[id];
        const float x = dl.gauge[id][0], y = dl.gauge[id][1], r = dl.gauge[id][2];
        const bool big = id < 4;
        batch_.circle(x, y, r, kFace);
        batch_.circle(x, y, r * 0.985f, {48, 50, 56, 255}, r * 0.03f);
        auto polar = [&](float deg, float rad, float& px, float& py) {
            px = x + std::sin(deg * kDeg2Rad) * rad;
            py = y + std::cos(deg * kDeg2Rad) * rad;
        };
        for (int a = 0; a < s.nArcs; ++a)
            batch_.arc(x, y, r * 0.865f, r * (big ? 0.055f : 0.085f), needleAngleDeg(s, s.arcs[a].v0) * kDeg2Rad,
                       needleAngleDeg(s, s.arcs[a].v1) * kDeg2Rad, s.arcs[a].colour);
        const float step = big ? s.minor : s.major * 0.5f;
        const int nTicks = static_cast<int>(std::lround((s.vMax - s.vMin) / step));
        for (int i = 0; i <= nTicks; ++i) {
            const float v = s.vMin + step * static_cast<float>(i);
            const float deg = needleAngleDeg(s, v);
            if (id == kAlt && i == nTicks) break;
            const float m = std::fabs(std::remainder(v - s.vMin, s.major));
            const bool major = m < step * 0.25f;
            float x0, y0, x1, y1;
            polar(deg, r * (major ? 0.72f : 0.82f), x0, y0);
            polar(deg, r * 0.93f, x1, y1);
            const float w = r * (major ? 0.022f : 0.010f);
            batch_.line(x0, y0, x1, y1, w, w, major ? kWhite : kDim);
            const bool label = big && major && !(id == kAsi && i == 0 && s.vMin > 0);
            if (label && id != kVsi) {
                polar(deg, r * 0.55f, x0, y0);
                std::snprintf(buf, sizeof buf, "%d", static_cast<int>(std::lround(v * s.labelScale)));
                batch_.text(font_, x0, y0, r * 0.17f, buf, kWhite, Align::Centre, 0.09f);
            } else if (label && id == kVsi && static_cast<int>(std::lround(v)) % 2 != 0) {
                polar(deg, r * 0.54f, x0, y0);
                std::snprintf(buf, sizeof buf, "%d", std::abs(static_cast<int>(std::lround(v))));
                batch_.text(font_, x0, y0, r * 0.19f, buf, kWhite, Align::Centre, 0.09f);
            }
        }
        for (int i = 0; i < s.nRed; ++i) {
            float x0, y0, x1, y1;
            polar(needleAngleDeg(s, s.redlines[i]), r * 0.68f, x0, y0);
            polar(needleAngleDeg(s, s.redlines[i]), r * 0.95f, x1, y1);
            batch_.line(x0, y0, x1, y1, r * 0.032f, r * 0.032f, kRed);
        }
        if (big) {
            const float ny = id == kVsi ? 0.30f : (id == kAlt ? 0.25f : 0.24f);
            batch_.text(font_, x + (id == kVsi ? r * 0.20f : 0.0f), y + r * ny, r * 0.11f, s.name, kDim,
                        Align::Centre, 0.09f);
            batch_.text(font_, x + (id == kVsi ? r * 0.20f : 0.0f), y - r * (id == kAlt ? 0.25f : 0.28f), r * 0.11f,
                        s.unit, kDim, Align::Centre, 0.09f);
        } else {
            batch_.text(font_, x, y + r * 0.36f, r * 0.21f, s.name, kDim, Align::Centre, 0.10f);
        }
    }

    // Compass window.
    const float cx = dl.compass[0], cy = dl.compass[1];
    batch_.rect(cx, cy, 0.062f, 0.0165f, 0.007f, {150, 152, 158, 255});
    batch_.rect(cx, cy, 0.059f, 0.0140f, 0.005f, kFace);
    const float hdg = shown_.headingDeg;
    for (int d = -4; d <= 4; ++d) {
        const float a = (std::floor(hdg / 15.0f) + static_cast<float>(d)) * 15.0f;
        const float off = (a - hdg) * 0.0012f;
        if (std::fabs(off) > 0.047f) continue;
        const int deg = (static_cast<int>(std::lround(a)) % 360 + 360) % 360;
        batch_.line(cx + off, cy - 0.013f, cx + off, cy - 0.0085f, 0.0006f, 0.0006f, kDim);
        if (deg % 30 != 0) continue;
        const char* card = deg == 0 ? "N" : (deg == 90 ? "E" : (deg == 180 ? "S" : (deg == 270 ? "W" : nullptr)));
        if (!card) std::snprintf(buf, sizeof buf, "%d", deg / 10);
        batch_.text(font_, cx + off, cy + 0.0015f, 0.0105f, card ? card : buf, card ? kYellow : kWhite, Align::Centre,
                    0.10f);
    }
    batch_.line(cx, cy - 0.014f, cx, cy + 0.014f, 0.0008f, 0.0008f, kRed);

    // Slip ball in its curved tube.
    const float sx = dl.slip[0], sy = dl.slip[1], rr = 0.16f;
    batch_.arc(sx, sy + rr, rr, 0.0105f, 160.0f * kDeg2Rad, 200.0f * kDeg2Rad, {140, 143, 150, 255});
    batch_.arc(sx, sy + rr, rr, 0.0085f, 161.0f * kDeg2Rad, 199.0f * kDeg2Rad, {196, 204, 170, 255});
    const float slip = shown_.slip < -1.0f ? -1.0f : (shown_.slip > 1.0f ? 1.0f : shown_.slip);
    const float a = (180.0f - slip * 16.0f) * kDeg2Rad;
    batch_.circle(sx + rr * std::sin(a), sy + rr + rr * std::cos(a), 0.0080f, {16, 16, 18, 255});
    for (int side = -1; side <= 1; side += 2) {
        const float x = sx + static_cast<float>(side) * 0.0095f;
        batch_.line(x, sy - 0.010f, x, sy + 0.010f, 0.0007f, 0.0007f, {20, 20, 22, 255});
    }

    // Switch labels and the engine lamp.
    batch_.text(font_, dl.ignA[0], dl.ignA[1] - 0.031f, 0.0095f, "IGN A", kWhite, Align::Centre, 0.10f);
    batch_.text(font_, dl.ignB[0], dl.ignB[1] - 0.031f, 0.0095f, "IGN B", kWhite, Align::Centre, 0.10f);
    batch_.text(font_, dl.start[0], dl.start[1] - 0.035f, 0.0095f, "START", kWhite, Align::Centre, 0.10f);
    const bool running = shown_.rpm > 900.0f;
    batch_.circle(dl.start[0], dl.start[1] + 0.052f, 0.008f, running ? Color{60, 220, 90, 255} : Color{70, 40, 40, 255});
    batch_.circle(dl.start[0], dl.start[1] + 0.052f, 0.010f, {150, 152, 158, 255}, 0.002f);
}

void GaugePanel::buildNeedles() {
    const aircraft::DashLayout dl;
    char buf[16];
    auto hand = [&](float x, float y, float r, float deg, float len, float width, Color c) {
        const float dx = std::sin(deg * kDeg2Rad), dy = std::cos(deg * kDeg2Rad);
        const float ox = x + r * 0.035f, oy = y - r * 0.06f;  // shadow of the raised needle
        batch_.line(ox - dx * r * 0.18f, oy - dy * r * 0.18f, ox + dx * r * len, oy + dy * r * len, r * width,
                    r * width * 0.25f, {0, 0, 0, 130});
        batch_.line(x, y, x - dx * r * 0.24f, y - dy * r * 0.24f, r * width * 1.1f, r * width * 1.6f, {60, 62, 68, 255});
        batch_.line(x, y, x + dx * r * len, y + dy * r * len, r * width, r * width * 0.22f, c);
    };
    const float values[kGaugeCount] = {shown_.iasKmh, shown_.altitudeM, shown_.vsiMs, shown_.rpm, shown_.chtC,
                                       shown_.egtC,   shown_.oilTC,     shown_.oilPBar, shown_.fuelL};
    for (int id = 0; id < kGaugeCount; ++id) {
        const float x = dl.gauge[id][0], y = dl.gauge[id][1], r = dl.gauge[id][2];
        const bool big = id < 4;
        if (!big) {  // digital read-out under the small dials
            std::snprintf(buf, sizeof buf, id == kOilP ? "%.1f" : "%.0f", static_cast<double>(values[id]));
            batch_.text(font_, x, y - r * 0.55f, r * 0.27f, buf, kWhite, Align::Centre, 0.10f);
        }
        if (id == kAlt) {
            float h = 0.0f, k = 0.0f;
            altimeterHands(shown_.altitudeM, h, k);
            hand(x, y, r, k, 0.52f, 0.075f, kWhite);
            hand(x, y, r, h, 0.86f, 0.045f, kWhite);
        } else {
            hand(x, y, r, needleAngleDeg(kSpecs[id], values[id]), big ? 0.84f : 0.80f, big ? 0.045f : 0.070f,
                 big ? kWhite : Color{240, 130, 30, 255});
        }
        batch_.circle(x, y, r * 0.11f, {70, 72, 78, 255});
        batch_.circle(x - r * 0.025f, y + r * 0.03f, r * 0.04f, {190, 192, 198, 255});
    }

    auto collarShadow = [&](const float* at) {
        batch_.circle(at[0], at[1], 0.0145f, {40, 42, 46, 255});
    };
    auto toggle = [&](const float* at, bool on) {
        collarShadow(at);
        const float tip = on ? 0.022f : -0.022f;
        batch_.line(at[0] + 0.004f, at[1] - 0.006f, at[0] + 0.006f, at[1] + tip - 0.008f, 0.0055f, 0.0065f, {0, 0, 0, 120});
        batch_.line(at[0], at[1], at[0], at[1] + tip, 0.0048f, 0.0068f, {205, 208, 214, 255});
        batch_.circle(at[0] - 0.002f, at[1] + tip + 0.002f, 0.0025f, {250, 250, 252, 255});
        batch_.text(font_, at[0], at[1] + 0.036f, 0.0080f, on ? "ON" : "OFF", on ? Color{90, 220, 110, 255} : kDim,
                    Align::Centre, 0.11f);
    };
    toggle(dl.ignA, shown_.ignA);
    toggle(dl.ignB, shown_.ignB);
    collarShadow(dl.start);
    const float ang = (shown_.starter ? 50.0f : -40.0f) * kDeg2Rad;
    const float kx = std::sin(ang) * 0.015f, ky = std::cos(ang) * 0.015f;
    batch_.line(dl.start[0] + 0.004f - kx, dl.start[1] - 0.005f - ky, dl.start[0] + 0.004f + kx,
                dl.start[1] - 0.005f + ky, 0.0055f, 0.0055f, {0, 0, 0, 120});
    batch_.line(dl.start[0] - kx, dl.start[1] - ky, dl.start[0] + kx, dl.start[1] + ky, 0.0052f, 0.0052f,
                shown_.starter ? kRed : Color{200, 44, 36, 255});
    batch_.circle(dl.start[0] + kx * 0.6f, dl.start[1] + ky * 0.6f, 0.0022f, kWhite);
}

void GaugePanel::buildGlass() {
    const aircraft::DashLayout dl;
    for (int id = 0; id < kGaugeCount; ++id) {
        const float x = dl.gauge[id][0], y = dl.gauge[id][1], r = dl.gauge[id][2];
        batch_.glow(x - r * 0.22f, y + r * 0.52f, r * 0.68f, r * 0.27f, 0.45f, {190, 215, 245, 46});
        batch_.glow(x + r * 0.35f, y - r * 0.55f, r * 0.42f, r * 0.15f, 0.55f, {190, 215, 245, 24});
    }
}

void GaugePanel::draw(const FrameContext& ctx) {
    lastInstances_ = 0;
    if (!aircraft_) return;
    const aircraft::DashLayout dl;
    const Mat4 mc = aircraft_->carriageMatrix(ctx.camera);
    const Vec3f centre = mc.transformPoint(dl.centre), n = mc.transformDir(dl.normal);
    if (length(centre) > 12.0f || dot(n, centre) >= 0.0f) return;  // too far, or seen from behind

    batch_.clear();
    batch_.setYDown(false);
    buildFaces();
    const size_t nFaces = batch_.size();
    buildNeedles();
    const size_t nNeedles = batch_.size() - nFaces;
    buildGlass();
    const size_t nGlass = batch_.size() - nFaces - nNeedles;
    lastInstances_ = batch_.size();
    gpu_.upload(batch_);

    gl::StateCache& st = ctx.state;
    Renderer& r = ctx.renderer;
    st.depth(true, false, r.sceneDepthFunc());
    st.blend(gl::Blend::Premultiplied);
    st.cull(gl::Cull::Off);
    st.useProgram(gpu_.program().id());
    aircraft_->bindCloudShadow(st);
    aircraft_->bindSelfShadowUniforms(gpu_.program(), ctx.camera, true);
    gpu_.setNormal(n.x, n.y, n.z, 0.06f);

    auto plane = [&](float lift) {
        const Vec3f cols[4] = {mc.transformDir(dl.right), mc.transformDir(dl.up), n,
                               mc.transformPoint(dl.centre + dl.normal * lift)};
        Mat4 m;
        for (int c = 0; c < 4; ++c) {
            m.at(0, c) = cols[c].x;
            m.at(1, c) = cols[c].y;
            m.at(2, c) = cols[c].z;
        }
        return m;
    };
    const size_t counts[3] = {nFaces, nNeedles, nGlass};
    const float lifts[3] = {0.0015f, 0.0065f, 0.0100f};
    size_t first = 0;
    for (int i = 0; i < 3; ++i) {
        gpu_.draw(st, first, counts[i], plane(lifts[i]).m, true, font_.texture());
        r.countDraw(static_cast<long long>(counts[i]) * 2);
        first += counts[i];
    }
}

}  // namespace trike::render::ui
