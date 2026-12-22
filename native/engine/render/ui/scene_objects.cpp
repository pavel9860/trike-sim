#include "render/ui/scene_objects.h"

#include <algorithm>
#include <cmath>

namespace trike::render::ui {

aircraft::AircraftPose poseFrom(const AircraftState& s, const ControlInput& c, const PowerOutput& p) {
    aircraft::AircraftPose a;
    a.q_nb = s.q_nb;
    a.positionNed = s.posNed;
    const Vec3 rel = (s.q_nb.conj() * s.qWing).normalized().toEuler();  // {roll, pitch, yaw}
    a.wingRoll = static_cast<float>(rel.x);
    a.wingPitch = static_cast<float>(rel.y);
    a.propRpm = static_cast<float>(p.propRpm);
    a.steer = static_cast<float>(c.steer * 25.0 * kDeg);  // nose wheel lock [low]
    return a;
}

void fillFromSim(SceneInputs& io, const AircraftState& s, const ControlInput& c, const Telemetry& t) {
    io.pose = poseFrom(s, c, t.power);
    const Vec3 e = s.q_nb.toEuler();
    double heading = e.z / kDeg;
    if (heading < 0.0) heading += 360.0;
    GaugeValues& g = io.gauges;
    g.iasKmh = static_cast<float>(t.ias * 3.6);
    g.altitudeM = static_cast<float>(t.altitude);
    g.vsiMs = static_cast<float>(t.vs);
    g.rpm = static_cast<float>(t.power.rpm);
    g.chtC = static_cast<float>(t.power.cht);
    g.egtC = static_cast<float>(t.power.egt);
    g.oilTC = static_cast<float>(t.power.oilT);
    g.oilPBar = static_cast<float>(t.power.oilP);
    g.fuelL = static_cast<float>(t.power.fuelL);
    g.headingDeg = static_cast<float>(heading);
    g.slip = static_cast<float>(clamp(t.beta / (8.0 * kDeg), -1.0, 1.0));  // full deflection at 8 deg [low]
    g.ignA = c.ignA;
    g.ignB = c.ignB;
    g.starter = c.starter;
    HudInputs& h = io.hud;
    h.iasKmh = g.iasKmh;
    h.altitudeM = g.altitudeM;
    h.vsMs = g.vsiMs;
    h.headingDeg = g.headingDeg;
    h.bankDeg = static_cast<float>(e.x / kDeg);
    h.rpm = g.rpm;
    h.fuelL = g.fuelL;
    h.engineRunning = t.power.state == EngineState::Running;
    h.stallWarning = t.stallWarning;
    h.throttle = static_cast<float>(c.throttle);
    h.brake = c.brake > 0.01;
}

bool SceneObjects::init(Renderer& r, std::string* log) {
    aircraft_.setClouds(&clouds_);
    props_.setClouds(&clouds_);
    gauges_.setAircraft(&aircraft_);
    hud_.setFont(&gauges_.font());
    if (!r.addFeature(&clouds_, log) || !r.addFeature(&props_, log) || !r.addFeature(&aircraft_, log) ||
        !r.addFeature(&gauges_, log) || !r.addFeature(&hud_, log))
        return false;
    r.addShadowCaster(&props_);
    return true;
}

void SceneObjects::update(double dt, const SceneInputs& in) {
    spin_ = std::fmod(spin_ + static_cast<double>(in.pose.propRpm) / 60.0 * 2.0 * kPi * dt, 2.0 * kPi);
    aircraft::AircraftPose pose = in.pose;
    pose.propAngle += static_cast<float>(spin_);
    aircraft_.setPose(pose);
    gauges_.setValues(in.gauges);
    gauges_.update(static_cast<float>(dt));
    hud_.setInputs(in.hud);
    clouds_.update(dt);
    props_.update(dt);
}

void SceneObjects::prepare(Renderer& r, const Camera& camera) {
    if (!debugOptions().skips("clouds")) clouds_.prepare(r, camera);
}

}  // namespace trike::render::ui
