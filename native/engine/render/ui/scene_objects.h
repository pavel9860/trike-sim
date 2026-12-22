// The scene objects of one flight: cloud layer, trike, airfield props, dashboard instruments and HUD, registered
// with a Renderer. Per frame: update(dt, inputs); place the camera with aircraft().chaseCamera() /
// cockpitCamera(); then between Renderer::beginFrame and endFrame: prepare(renderer, camera).
#pragma once
#include <cstdint>
#include <string>

#include "render/aircraft/aircraft_renderer.h"
#include "render/aircraft/prop_renderer.h"
#include "render/clouds/cloud_renderer.h"
#include "render/ui/gauges.h"
#include "render/ui/hud.h"
#include "sim/fdm/aircraft.h"

namespace trike::render::ui {

struct SceneInputs {
    bool cockpitView{false};  // informative: the head is hidden from the camera position itself
    // pose.propAngle is an offset: the spin is integrated from pose.propRpm.
    aircraft::AircraftPose pose{};
    GaugeValues gauges{};
    HudInputs hud{};
};

// Conversions from the simulation state to what is drawn.
aircraft::AircraftPose poseFrom(const AircraftState& s, const ControlInput& c, const PowerOutput& p);
void fillFromSim(SceneInputs& io, const AircraftState& s, const ControlInput& c, const Telemetry& t);

class SceneObjects {
public:
    SceneObjects(Quality quality, uint32_t seed) : clouds_(quality, seed) {}
    SceneObjects(const SceneObjects&) = delete;
    SceneObjects& operator=(const SceneObjects&) = delete;

    // Registers clouds, props, aircraft, gauges and HUD (in this draw order). Call again after a context loss.
    bool init(Renderer& r, std::string* log = nullptr);
    void setCloudField(const clouds::CloudFieldInput& f) { clouds_.setField(f); }
    void update(double dt, const SceneInputs& in);
    void prepare(Renderer& r, const Camera& camera);

    aircraft::AircraftRenderer& aircraft() { return aircraft_; }
    aircraft::PropRenderer& props() { return props_; }  // setProps() once per world, setWind() when it changes
    clouds::CloudRenderer& clouds() { return clouds_; }
    GaugePanel& gauges() { return gauges_; }
    Hud& hud() { return hud_; }

private:
    clouds::CloudRenderer clouds_;
    aircraft::PropRenderer props_;
    aircraft::AircraftRenderer aircraft_;
    GaugePanel gauges_;
    Hud hud_;
    double spin_ = 0.0;
};

}  // namespace trike::render::ui
