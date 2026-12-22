// Everything that is drawn: owns the renderer and its features and turns the state of a flight into a frame.
#pragma once
#include <memory>
#include <string>

#include "app/game.h"
#include "app/session.h"

namespace trike::app {

struct ButtonView {
    const char* label{""};
    bool lit{false};
};

struct SceneFrame {
    AircraftState pose;              // interpolated to the display time
    const Session* session{nullptr};
    ControlInput controls;
    Game::CameraMode camera{Game::CameraMode::Cockpit};
    double headYaw{0}, headPitch{0};  // [rad], right / up positive
    double simTime{0}, dt{0};         // [s]; dt = 0 while paused
    double wallDt{0.0};  // real time since the last drawn frame, also while paused [s]
    bool paused{false};
    const input::TouchLayout* layout{nullptr};
    const input::TouchState* touch{nullptr};
    ButtonView buttons[input::kMaxButtons];
    const char* message{nullptr};     // centre line, nullptr = none
};

class Scene {
public:
    Scene();
    ~Scene();
    bool init(Session& s, QualityTier q, int w, int h, float dpi, std::string* err);
    bool ready() const;
    void resize(int w, int h);
    void setWorldChanged();           // the flight was reset: temporal history is invalid
    void shutdown();
    void onContextLost();
    void draw(Session& s, const SceneFrame& f);
    void setDynamicResolution(bool on);
    void setFrameInterval(double s);  // what dynamic resolution aims for
    void fillStats(Game::Stats* out) const;

private:
    struct Impl;
    std::unique_ptr<Impl> d_;
};

}  // namespace trike::app
