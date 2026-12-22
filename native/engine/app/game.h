// The game: fixed-step simulation, input mapping, rendering, sound and haptics behind one platform-neutral object.
//
// Threads: every method belongs to one owner thread, except renderAudio() (audio callback thread, between initSim()
// and destruction) and initSim(), which may run on a worker while the owner waits for it. frame() draws into the
// framebuffer that is bound when it is called.
#pragma once
#include <cstdint>
#include <memory>
#include <string>

#include "app/quality.h"
#include "input/haptics.h"
#include "input/tilt.h"
#include "input/touch.h"
#include "sim/fdm/aircraft.h"
#include "world/world.h"

namespace trike {

struct GameConfig {
    uint64_t seed{1};
    std::string dataDir;         // writable directory for the world cache; empty = no cache
    double windSpeed10m{4.0};    // [m/s] at 10 m
    double windFromDeg{270.0};
    double turbulence{1.0};      // 0 calm .. 1 nominal
    double timeOfDayH{14.0};
    bool startInAir{false};      // cruise above the airfield, engine running
    int engineType{912};         // 912 or 582
    QualityTier quality{QualityTier::Medium};
};

namespace app {

// Scripted pilot (autopilot, tests): overrides the control input of each simulation step.
struct IControlSource {
    virtual ~IControlSource() = default;
    virtual void control(const Aircraft& a, const World& w, uint64_t step, ControlInput* io) = 0;
};

}  // namespace app

class Game {
public:
    static constexpr int kStepsPerSecond = 240;

    enum class CameraMode { Cockpit, Chase, Orbit };
    enum class VibrationLevel { Off, Low, Full };

    struct Stats {
        int draws{0};
        long long tris{0};
        double renderCpuMs{0}, gpuMs{0}, simMsPerFrame{0};
        float renderScale{1.0f};
        double fps{0};
    };
    struct Startup {
        double worldMs{0}, glMs{0}, totalMs{0};
        bool worldFromCache{false};
    };

    Game();
    ~Game();
    Game(const Game&) = delete;
    Game& operator=(const Game&) = delete;

    // World, weather, aircraft and sound; no GL.
    bool initSim(const GameConfig& cfg, std::string* err);
    // initSim() unless it already ran with the same configuration (flight state is then kept), then GL resources.
    bool init(const GameConfig& cfg, int widthPx, int heightPx, float dpi, std::string* err);
    void resize(int widthPx, int heightPx);
    // Display cut-out and rounded-corner margins [px]; on-screen controls stay clear of them.
    void setSafeInsets(int left, int top, int right, int bottom);
    void shutdown();       // releases GL objects; needs the context current
    void onContextLost();  // the context is already gone: drops GL objects without calling GL

    void onPause();   // stops simulation, sound and haptics
    void onResume();  // the clock re-bases on the next frame
    void onBack();    // toggles pause
    bool paused() const;

    // Advances the simulation to `nowS` (monotonic seconds, at most 0.25 s of steps) and draws one frame if GL is up.
    void frame(double nowS);
    // Simulation only: n fixed steps with the control source, replay or touch/tilt input.
    void runSteps(int n);

    void onTouch(const input::TouchEvent& e);
    // Device attitude (Android rotation-vector quaternion, device to world). hasHeading: false when it comes from an
    // accelerometer only, so there is no nosewheel steering from yaw.
    void onAttitude(double tS, const Quat& q, input::DisplayRotation rotation, bool hasHeading);

    // Audio thread. Interleaved float; silence while paused.
    void renderAudio(float* out, int frames, int channels, int sampleRate);
    // Vibrator command produced since the last call; send == false if there is nothing to do.
    input::HapticOutput takeHaptic();

    void setControlSource(app::IControlSource* s);  // nullptr = player; not owned
    void requestReset();                            // back to the start position at the next step

    // Binary input log: header with the configuration, then the control changes and resets by step.
    bool startRecording(const std::string& path);
    void stopRecording();
    bool startReplay(const std::string& path, std::string* err);
    bool replayFinished() const;
    static bool replayConfig(const std::string& path, GameConfig* out, std::string* err);

    void setCameraMode(CameraMode m);
    CameraMode cameraMode() const;
    void setVibration(VibrationLevel v);
    void setDynamicResolution(bool on);
    void setFrameInterval(double s);  // frame interval that dynamic resolution keeps, default 1/60

    const World& world() const;
    const Aircraft& aircraft() const;
    const input::TouchLayout& touchLayout() const;
    const GameConfig& config() const;
    uint64_t simStep() const;
    double simTime() const;
    uint32_t eventsLatched() const;
    Stats stats() const;
    Startup startup() const;

private:
    struct Impl;
    std::unique_ptr<Impl> d_;
};

}  // namespace trike
