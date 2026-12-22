#include "app/game.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>

#include "app/input_log.h"
#include "app/scene.h"
#include "app/session.h"
#include "audio/synth.h"

namespace trike {

namespace {

constexpr double kMaxFrameS = 0.25;      // longest hitch that is simulated
constexpr double kCrankLatchS = 4.0;     // one tap on START cranks at most this long
constexpr double kSelfSustainRpm = 1000.0;
constexpr double kRotateBar = 0.5;       // bar position that a level phone means at take-off speed
constexpr double kRotateFadeS = 7.0;     // the take-off share is given back no faster than this
constexpr double kStandingMs = 1.5;      // [m/s] slower than this counts as parked
constexpr double kHeadYawMax = 125.0 * kDeg, kHeadPitchMax = 50.0 * kDeg;
constexpr double kLowVibration = 0.45;

// Button slots. In flight / while paused:
enum Button { kBtnIgnA, kBtnIgnB, kBtnStart, kBtnTrim, kBtnVib, kBtnView, kBtnCal, kBtnPause };
enum PausedButton { kBtnRestart, kBtnEngine, kBtnWind, kBtnTime };

struct WindPreset {
    double speed, turbulence;
    const char* label;
};
constexpr WindPreset kWinds[] = {{0.0, 0.0, "CALM"}, {2.5, 0.6, "WIND 5kt"}, {4.0, 1.0, "WIND 8kt"}, {7.5, 1.0, "WIND 15kt"}};
struct TimePreset {
    double hour;
    const char* label;
};
constexpr TimePreset kTimes[] = {{7.0, "07:00"}, {11.0, "11:00"}, {14.0, "14:00"}, {19.0, "19:00"}};
constexpr double kTrims[] = {0.0, 0.5, 1.0};
constexpr const char* kTrimLabels[] = {"TRIM F", "TRIM M", "TRIM S"};
constexpr const char* kVibLabels[] = {"VIB OFF", "VIB LOW", "VIB FULL"};

template <class T, size_t N>
constexpr int count(const T (&)[N]) { return static_cast<int>(N); }

double surfaceRoughness(Surface s) {
    switch (s) {
        case Surface::Asphalt: return 0.08;
        case Surface::Urban: return 0.2;
        case Surface::Sand:
        case Surface::Dirt: return 0.45;
        case Surface::Grass: return 0.55;
        default: return 0.9;
    }
}

double ms(std::chrono::steady_clock::duration d) { return std::chrono::duration<double, std::milli>(d).count(); }

bool sameFlight(const GameConfig& a, const GameConfig& b) {
    return a.seed == b.seed && a.dataDir == b.dataDir && a.windSpeed10m == b.windSpeed10m &&
           a.windFromDeg == b.windFromDeg && a.turbulence == b.turbulence && a.timeOfDayH == b.timeOfDayH &&
           a.startInAir == b.startInAir && a.engineType == b.engineType;
}

AircraftState interpolate(const AircraftState& a, const AircraftState& b, double t) {
    auto mix = [t](const Vec3& p, const Vec3& q) { return p + (q - p) * t; };
    auto nlerp = [t](const Quat& p, const Quat& q) {  // 1/240 s apart: no need for slerp
        const double s = p.w * q.w + p.x * q.x + p.y * q.y + p.z * q.z < 0.0 ? -t : t, u = 1.0 - t;
        return Quat{u * p.w + s * q.w, u * p.x + s * q.x, u * p.y + s * q.y, u * p.z + s * q.z}.normalized();
    };
    AircraftState r = b;
    r.posNed = mix(a.posNed, b.posNed);
    r.velNed = mix(a.velNed, b.velNed);
    r.q_nb = nlerp(a.q_nb, b.q_nb);
    r.qWing = nlerp(a.qWing, b.qWing);
    r.wingPitchRel = lerp(a.wingPitchRel, b.wingPitchRel, t);
    r.wingRollRel = lerp(a.wingRollRel, b.wingRollRel, t);
    return r;
}

// One synthesiser per engine, built up front, so that changing the engine never touches a running audio callback.
audio::AudioConfig synthConfig(bool twoStroke) {
    audio::AudioConfig c;
    c.engine = twoStroke ? audio::EngineSoundConfig::rotax582() : audio::EngineSoundConfig::rotax912();
    return c;
}

}  // namespace

struct Game::Impl {
    app::Session session;
    app::Scene scene;
    app::InputRecorder recorder;
    app::InputPlayer player;
    app::IControlSource* source{nullptr};
    GameConfig boot{};  // as given by the platform; the menu may have changed the session since
    Startup startup{};
    bool simReady{false};

    // Player controls.
    input::TouchLayout layout{};
    input::TouchState touch{};
    unsigned clicks[input::kMaxButtons]{};
    input::TiltController tilt;
    input::BarCommand bar{};
    bool ignA{true}, ignB{true};
    int trim{1};
    double crankLeft{0.0};
    double rotate{0.0};        // current take-off share of the bar, see takeoffAssist()
    bool throttleIdle{true};
    int insets[4]{};
    int width{0}, height{0};
    float dpi{160.0f};

    // Clock.
    double last{0.0}, acc{0.0};
    bool haveLast{false};
    bool userPaused{false}, systemPaused{false};
    bool resetPending{false};

    CameraMode camera{CameraMode::Cockpit};
    double headYaw{0.0}, headPitch{0.0};
    ControlInput applied{};
    uint32_t frameEvents{0};
    double crashedFor{0.0};

    // Sound and vibration.
    audio::SoundSynth synth[2]{audio::SoundSynth(synthConfig(false)), audio::SoundSynth(synthConfig(true))};
    std::atomic<int> activeSynth{0};
    std::atomic<bool> audible{false};
    uint32_t touchdowns{0};
    VibrationLevel vibration{VibrationLevel::Full};
    input::HapticEnvelope haptics{1};
    input::HapticOutput hapticOut{};

    double simMs{0.0}, fps{0.0}, lastDraw{0.0};

    bool paused() const { return userPaused || systemPaused; }
    bool crashed() const { return session.aircraft().telemetry().crashed; }

    void pauseChanged() {
        haveLast = false;
        acc = 0.0;
        audible = simReady && !paused();
        if (paused()) hapticOut = {true, 0, 0, 0.0};
        else tilt.calibrateOnNextSample();  // the pose in which the player carries on is the neutral one
    }

    void makeLayout() {
        const double w = width - insets[0] - insets[2], h = height;
        // Throttle and brake on the left hand, look stick on the right.
        input::TouchLayout l = input::TouchLayout::makeDefault(w, h, static_cast<double>(dpi));
        for (int i = 0; i < 4; ++i) {  // the four free slots mirror the first four
            const input::RectPx& r = l.buttons[i];
            l.buttons[7 - i] = {w - r.x1, r.y0, w - r.x0, r.y1};
        }
        l.buttonCount = input::kMaxButtons;
        l = l.mirrored();
        l.widthPx = width;
        auto shift = [this](input::RectPx& r) { r.x0 += insets[0]; r.x1 += insets[0]; };
        shift(l.throttleZone);
        shift(l.brakeZone);
        shift(l.lookZone);
        for (input::RectPx& r : l.buttons) shift(r);
        layout = l;
    }

    void afterReset() {
        touch.throttle = touch.throttleRaw = session.throttleAtStart();
        crankLeft = 0.0;
        crashedFor = 0.0;
        rotate = 0.0;
        throttleIdle = true;
        tilt.calibrateOnNextSample();
        activeSynth = session.config().engineType == 582 ? 1 : 0;
        scene.setWorldChanged();
    }

    void reset() {
        session.reset();
        recorder.reset();
        afterReset();
    }

    void reconfigure(const GameConfig& c) {
        recorder.close();  // the log header describes one configuration
        player.close();
        session.reconfigure(c);
        afterReset();
    }

    // The carriage stands level on its wheels, so a bar held neutral leaves the wing nearly flat until about 130 km/h; a
    // pilot eases the bar out at 65 to 80 km/h. A phone gives no feel for that, so a level phone does it here. The full
    // range stays available: leaning the phone back lifts off sooner, leaning it forward keeps the wheels down longer.
    void takeoffAssist() {
        const Telemetry& t = session.aircraft().telemetry();
        if (!t.onGround) {
            // Given back with height, so that the change to trim speed never costs the height just gained.
            const double keep = kRotateBar * (1.0 - smoothstep(10.0, 60.0, t.agl));
            if (rotate > keep) rotate = std::fmax(keep, rotate - kRotateBar / kRotateFadeS * app::Session::kDt);
            return;
        }
        const bool taking = touch.throttle > 0.5 && !touch.brake && t.power.state == EngineState::Running;
        const double want = taking ? kRotateBar * smoothstep(9.0, 16.0, t.ias) : 0.0;
        rotate += clamp(want - rotate, -1.0 * app::Session::kDt, 0.5 * app::Session::kDt);
    }

    static bool parked(const Telemetry& t) { return t.onGround && t.gs < kStandingMs; }

    // Before a take-off the way the phone is held now becomes neutral: the pose while the app was loading means nothing.
    void neutralBeforeTakeoff() {
        const bool idle = touch.throttle < 0.3;
        if (throttleIdle && !idle && parked(session.aircraft().telemetry())) tilt.calibrateOnNextSample();
        throttleIdle = idle;
    }

    ControlInput playerInput() const {
        ControlInput c;
        c.throttle = touch.throttle;
        c.barPitch = bar.barPitch >= 0.0 ? rotate + bar.barPitch * (1.0 - rotate) : rotate + bar.barPitch * (1.0 + rotate);
        c.barRoll = bar.barRoll;
        c.steer = bar.steer;
        c.brake = touch.brake ? 1.0 : 0.0;
        c.trim = kTrims[trim];
        c.ignA = ignA;
        c.ignB = ignB;
        c.starter = crankLeft > 0.0 || (touch.buttonHeld & 1u << kBtnStart) != 0;
        return c;
    }

    void step() {
        app::PackedInput p;
        bool reset = false;
        if (player.active() && player.next(&p, &reset)) {
            if (reset) this->reset();
        } else {
            if (resetPending) this->reset();
            takeoffAssist();
            ControlInput c = playerInput();
            if (source) source->control(session.aircraft(), session.world(), session.steps(), &c);
            p = app::pack(c);
        }
        resetPending = false;
        recorder.input(p);
        applied = app::unpack(p);
        session.step(applied);
        const uint32_t ev = session.aircraft().telemetry().events;
        frameEvents |= ev;
        if (ev & kEvTouchdown) ++touchdowns;
        // The starter disengages once the engine turns fast enough to run by itself.
        crankLeft = session.aircraft().telemetry().power.rpm > kSelfSustainRpm ? 0.0 : std::fmax(0.0, crankLeft - app::Session::kDt);
    }

    void handleButtons() {
        for (int i = 0; i < input::kMaxButtons; ++i) {
            const unsigned n = touch.buttonClicks[i] - clicks[i];
            clicks[i] = touch.buttonClicks[i];
            for (unsigned k = 0; k < std::min(n, 6u); ++k) click(i);  // two taps within one slow frame both count
        }
    }

    void click(int i) {
        switch (i) {
            case kBtnVib: vibration = static_cast<VibrationLevel>((static_cast<int>(vibration) + 1) % 3); return;
            case kBtnView: camera = static_cast<CameraMode>((static_cast<int>(camera) + 1) % 3); return;
            case kBtnCal: tilt.calibrateOnNextSample(); return;
            case kBtnPause:
                userPaused = !userPaused;
                pauseChanged();
                return;
            default: break;
        }
        if (!paused()) {
            switch (i) {
                case kBtnIgnA: ignA = !ignA; break;
                case kBtnIgnB: ignB = !ignB; break;
                case kBtnStart:
                    if (session.aircraft().telemetry().power.state != EngineState::Running) crankLeft = kCrankLatchS;
                    if (parked(session.aircraft().telemetry())) tilt.calibrateOnNextSample();
                    break;
                case kBtnTrim: trim = (trim + 1) % count(kTrims); break;
                default: break;
            }
            return;
        }
        GameConfig c = session.config();
        switch (i) {
            case kBtnRestart:
                resetPending = true;
                userPaused = false;
                pauseChanged();
                return;
            case kBtnEngine: c.engineType = c.engineType == 912 ? 582 : 912; break;
            case kBtnWind: {
                const int k = (windIndex(c) + 1) % count(kWinds);
                c.windSpeed10m = kWinds[k].speed;
                c.turbulence = kWinds[k].turbulence;
                break;
            }
            case kBtnTime: c.timeOfDayH = kTimes[(timeIndex(c) + 1) % count(kTimes)].hour; break;
            default: return;
        }
        reconfigure(c);
    }

    static int windIndex(const GameConfig& c) {
        int best = 0;
        for (int i = 1; i < count(kWinds); ++i)
            if (std::fabs(kWinds[i].speed - c.windSpeed10m) < std::fabs(kWinds[best].speed - c.windSpeed10m)) best = i;
        return best;
    }
    static int timeIndex(const GameConfig& c) {
        int best = 0;
        for (int i = 1; i < count(kTimes); ++i)
            if (std::fabs(kTimes[i].hour - c.timeOfDayH) < std::fabs(kTimes[best].hour - c.timeOfDayH)) best = i;
        return best;
    }

    void moveHead(double dt) {
        // Expo on the stick, then a critically damped-looking first-order follow; springs back on release.
        const double x = touch.lookActive ? touch.lookX : 0.0, y = touch.lookActive ? touch.lookY : 0.0;
        const double k = 1.0 - std::exp(-dt / 0.12);
        headYaw += k * (x * (0.4 + 0.6 * std::fabs(x)) * kHeadYawMax - headYaw);
        headPitch += k * (y * (0.4 + 0.6 * std::fabs(y)) * kHeadPitchMax - headPitch);
    }

    void publishSound() {
        const Telemetry& t = session.aircraft().telemetry();
        const PowerOutput& p = t.power;
        const Vec3& pos = session.aircraft().state().posNed;
        audio::SoundParams s;
        s.engineRunning = p.state == EngineState::Running;
        s.cranking = p.state == EngineState::Cranking;
        s.firingHz = p.firingHz;
        s.load = p.load;
        s.roughness = p.roughness;
        s.propRpm = p.propRpm;
        s.bladePassHz = p.bladePassHz;
        s.tas = t.tas;
        s.onGround = t.onGround;
        s.groundSpeed = t.gs;
        s.surfaceRoughness = t.onGround ? surfaceRoughness(session.world().terrain().surface(pos.x, pos.y)) : 0.0;
        s.stallBuffet = smoothstep(0.1, 0.6, t.stallFraction);
        s.touchdownCount = touchdowns;
        s.touchdownSink = t.touchdownSink;
        s.cameraExternal = camera == CameraMode::Cockpit ? 0.0 : 1.0;
        s.headYaw = headYaw;
        synth[activeSynth].setParams(s);
    }

    void updateHaptics(double dt) {
        const Telemetry& t = session.aircraft().telemetry();
        const PowerOutput& p = t.power;
        const Vec3& pos = session.aircraft().state().posNed;
        input::HapticInput h;
        h.engineRunning = p.state == EngineState::Running;
        h.cranking = p.state == EngineState::Cranking;
        h.firingHz = p.firingHz;
        h.load = p.load;
        h.roughness = p.roughness;
        h.propVibration = p.vibration;
        h.onGround = t.onGround;
        h.groundSpeed = t.gs;
        h.surfaceRoughness = t.onGround ? surfaceRoughness(session.world().terrain().surface(pos.x, pos.y)) : 0.0;
        h.stallBuffet = smoothstep(0.1, 0.6, t.stallFraction);
        h.touchdownImpulse = frameEvents & kEvTouchdown ? t.touchdownSink : 0.0;
        input::HapticOutput o = haptics.update(h, dt);
        if (!o.send) return;
        if (vibration == VibrationLevel::Off) o = {true, 0, 0, 0.0};
        else if (vibration == VibrationLevel::Low && o.android > 0)
            o.android = std::max(1, static_cast<int>(o.android * kLowVibration));
        hapticOut = o;
    }

    const char* message() const {
        const Telemetry& t = session.aircraft().telemetry();
        if (t.crashed) return (session.events() & kEvDitch) ? "DITCHED - TAP TO RESTART" : "CRASHED - TAP TO RESTART";
        if (paused()) return "PAUSED";
        if (t.ias > session.aircraft().spec().vne) return "OVERSPEED - EASE THE BAR OUT";
        if (t.stallWarning && !t.onGround) return "STALL - PULL THE BAR IN";
        if (t.power.state == EngineState::Off && t.onGround && t.gs < 1.0)
            return ignA || ignB ? "PRESS START" : "IGNITION OFF";
        if (t.power.state == EngineState::Off && !t.onGround) return "ENGINE STOPPED";
        if (t.onGround && touch.throttle > 0.5 && touch.brake) return "RELEASE THE BRAKE";
        if (t.onGround && touch.throttle > 0.5 && t.ias > 24.0) return "TILT THE PHONE BACK TO LIFT OFF";
        return nullptr;
    }

    void labels(app::SceneFrame* f) const {
        const GameConfig& c = session.config();
        const bool running = session.aircraft().telemetry().power.state == EngineState::Running;
        if (!paused()) {
            f->buttons[kBtnIgnA] = {"IGN A", ignA};
            f->buttons[kBtnIgnB] = {"IGN B", ignB};
            f->buttons[kBtnStart] = {running ? "RUN" : "START", running || applied.starter};
            f->buttons[kBtnTrim] = {kTrimLabels[trim], false};
        } else {
            f->buttons[kBtnRestart] = {"RESTART", false};
            f->buttons[kBtnEngine] = {c.engineType == 582 ? "582" : "912", false};
            f->buttons[kBtnWind] = {kWinds[windIndex(c)].label, false};
            f->buttons[kBtnTime] = {kTimes[timeIndex(c)].label, false};
        }
        f->buttons[kBtnVib] = {kVibLabels[static_cast<int>(vibration)], vibration != VibrationLevel::Off};
        f->buttons[kBtnView] = {"VIEW", false};
        f->buttons[kBtnCal] = {"CENTER", false};
        f->buttons[kBtnPause] = {userPaused ? "RESUME" : "PAUSE", userPaused};
    }
};

Game::Game() : d_(std::make_unique<Impl>()) {}
Game::~Game() = default;

bool Game::initSim(const GameConfig& cfg, std::string* err) {
    Impl& d = *d_;
    d.simReady = false;
    d.audible = false;
    d.recorder.close();
    d.player.close();
    const auto t0 = std::chrono::steady_clock::now();
    if (!d.session.start(cfg, err)) return false;
    d.startup = {};
    d.startup.worldMs = d.startup.totalMs = ms(std::chrono::steady_clock::now() - t0);
    d.startup.worldFromCache = d.session.worldFromCache();
    d.boot = cfg;
    d.afterReset();
    d.simReady = true;
    d.pauseChanged();
    d.publishSound();
    return true;
}

bool Game::init(const GameConfig& cfg, int w, int h, float dpi, std::string* err) {
    Impl& d = *d_;
    if (!d.simReady || !sameFlight(cfg, d.boot)) {
        if (!initSim(cfg, err)) return false;
    }
    const auto t0 = std::chrono::steady_clock::now();
    d.width = w;
    d.height = h;
    d.dpi = dpi;
    d.makeLayout();
    if (!d.scene.init(d.session, cfg.quality, w, h, dpi, err)) return false;
    d.startup.glMs = ms(std::chrono::steady_clock::now() - t0);
    d.startup.totalMs = d.startup.worldMs + d.startup.glMs;
    return true;
}

void Game::resize(int w, int h) {
    d_->width = w;
    d_->height = h;
    d_->makeLayout();
    d_->scene.resize(w, h);
}

void Game::setSafeInsets(int l, int t, int r, int b) {
    const int v[4] = {l, t, r, b};
    std::copy(v, v + 4, d_->insets);
    if (d_->width > 0) d_->makeLayout();
}

void Game::shutdown() { d_->scene.shutdown(); }
void Game::onContextLost() { d_->scene.onContextLost(); }

void Game::onPause() {
    d_->systemPaused = true;
    for (const input::Pointer& p : d_->touch.ptr)  // fingers that are down now lift outside the app
        if (p.id >= 0) d_->touch = input::reduceTouch(d_->touch, d_->layout, {input::TouchType::Cancel, p.id, 0.0, 0.0});
    d_->pauseChanged();
}

void Game::onResume() {
    d_->systemPaused = false;
    d_->pauseChanged();
}

void Game::onBack() {
    d_->userPaused = !d_->userPaused;
    d_->pauseChanged();
}

bool Game::paused() const { return d_->paused(); }

void Game::frame(double now) {
    Impl& d = *d_;
    if (!d.simReady) return;
    d.handleButtons();
    d.neutralBeforeTakeoff();
    double dt = 0.0;
    d.frameEvents = 0;
    if (!d.paused()) {
        if (d.haveLast) dt = clamp(now - d.last, 0.0, kMaxFrameS);
        d.acc += dt * kStepsPerSecond;
        const int n = static_cast<int>(std::floor(d.acc + 1e-6));
        d.acc = std::fmax(0.0, d.acc - n);
        const auto t0 = std::chrono::steady_clock::now();
        for (int i = 0; i < n; ++i) d.step();
        d.simMs += 0.1 * (ms(std::chrono::steady_clock::now() - t0) - d.simMs);
        d.crashedFor = d.crashed() ? d.crashedFor + dt : 0.0;
        d.moveHead(dt);
        d.publishSound();
        d.updateHaptics(dt);
    }
    d.last = now;
    d.haveLast = true;

    const double wallDt = d.lastDraw > 0.0 ? now - d.lastDraw : 0.0;
    if (now > d.lastDraw && now - d.lastDraw < 1.0) d.fps += 0.05 * (1.0 / (now - d.lastDraw) - d.fps);
    d.lastDraw = now;
    if (!d.scene.ready()) return;
    app::SceneFrame f;
    f.pose = interpolate(d.session.previous(), d.session.aircraft().state(), d.acc);
    f.session = &d.session;
    f.controls = d.applied;
    f.camera = d.camera;
    f.headYaw = d.headYaw;
    f.headPitch = d.headPitch;
    f.simTime = simTime();
    f.dt = dt;
    f.wallDt = wallDt;
    f.paused = d.paused();
    f.layout = &d.layout;
    f.touch = &d.touch;
    f.message = d.message();
    d.labels(&f);
    d.scene.draw(d.session, f);
}

void Game::runSteps(int n) {
    for (int i = 0; i < n && d_->simReady; ++i) d_->step();
}

void Game::onTouch(const input::TouchEvent& e) {
    Impl& d = *d_;
    if (e.type == input::TouchType::Down && d.crashedFor > 1.0) {
        d.resetPending = true;
        d.crashedFor = 0.0;
        return;
    }
    d.touch = input::reduceTouch(d.touch, d.layout, e);
}

void Game::onAttitude(double tS, const Quat& q, input::DisplayRotation rotation, bool hasHeading) {
    d_->bar = d_->tilt.update({tS, q, rotation}).bar;
    if (!hasHeading) d_->bar.steer = 0.0;
}

void Game::renderAudio(float* out, int frames, int channels, int sampleRate) {
    if (!d_->audible) {
        std::memset(out, 0, sizeof(float) * static_cast<size_t>(frames) * static_cast<size_t>(channels));
        return;
    }
    audio::SoundSynth& s = d_->synth[d_->activeSynth];
    if (s.sampleRate() != sampleRate) s.setSampleRate(sampleRate);
    s.render(out, frames, channels);
}

input::HapticOutput Game::takeHaptic() {
    const input::HapticOutput o = d_->hapticOut;
    d_->hapticOut.send = false;
    return o;
}

void Game::setControlSource(app::IControlSource* s) { d_->source = s; }
void Game::requestReset() { d_->resetPending = true; }

bool Game::startRecording(const std::string& path) {
    if (!d_->simReady || !d_->recorder.open(path, d_->session.config())) return false;
    if (d_->session.steps() > 0) d_->resetPending = true;  // a log always begins at the start position
    return true;
}

void Game::stopRecording() { d_->recorder.close(); }

bool Game::startReplay(const std::string& path, std::string* err) {
    if (!d_->player.open(path, err)) return false;
    if (d_->session.steps() > 0) d_->reset();
    return true;
}

bool Game::replayFinished() const { return d_->player.finished(); }

bool Game::replayConfig(const std::string& path, GameConfig* out, std::string* err) {
    return app::InputPlayer::readConfig(path, out, err);
}

void Game::setCameraMode(CameraMode m) { d_->camera = m; }
Game::CameraMode Game::cameraMode() const { return d_->camera; }
void Game::setVibration(VibrationLevel v) { d_->vibration = v; }
void Game::setDynamicResolution(bool on) { d_->scene.setDynamicResolution(on); }
void Game::setFrameInterval(double s) { d_->scene.setFrameInterval(s); }

const World& Game::world() const { return d_->session.world(); }
const Aircraft& Game::aircraft() const { return d_->session.aircraft(); }
const input::TouchLayout& Game::touchLayout() const { return d_->layout; }
const GameConfig& Game::config() const { return d_->session.config(); }
uint64_t Game::simStep() const { return d_->session.steps(); }
double Game::simTime() const { return static_cast<double>(d_->session.steps()) * app::Session::kDt; }
uint32_t Game::eventsLatched() const { return d_->session.events(); }

Game::Stats Game::stats() const {
    Stats s;
    d_->scene.fillStats(&s);
    s.simMsPerFrame = d_->simMs;
    s.fps = d_->fps;
    return s;
}

Game::Startup Game::startup() const { return d_->startup; }

}  // namespace trike
