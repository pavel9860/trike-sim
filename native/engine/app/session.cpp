#include "app/session.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <thread>

#include "app/sun.h"

namespace trike::app {

namespace {

constexpr double kAxisMax = 32767.0;
constexpr double kTakeoffWeight = 380.0;  // [kg] pilot, passenger seat half loaded, fuel
constexpr double kAirStartAgl = 300.0;    // [m]
constexpr double kAirStartRpm[2] = {4700.0, 5400.0};  // 912, 582

int16_t quantise(double v, double lo) { return static_cast<int16_t>(std::lround(clamp(v, lo, 1.0) * kAxisMax)); }

std::vector<Obstacle> obstacles(const World& w) {
    std::vector<Obstacle> out;
    out.reserve(w.buildings().size());
    for (const Building& b : w.buildings()) {
        const double width = std::sqrt(static_cast<double>(b.length) * static_cast<double>(b.width));
        out.push_back({static_cast<double>(b.n), static_cast<double>(b.e), width, static_cast<double>(b.height)});
    }
    // Trees shelter the approach only near the field; everywhere else the canopy is part of the surface roughness.
    const Airfield& af = w.airfield();
    for (const TreeInstance& t : w.trees()) {
        const double n = w.treeN(t), e = w.treeE(t);
        if (sq(n - af.n) + sq(e - af.e) > sq(900.0)) continue;
        const double h = World::treeHeight(t);
        out.push_back({n, e, 0.6 * h, h});
    }
    return out;
}

}  // namespace

bool PackedInput::operator==(const PackedInput& o) const {
    return flags == o.flags && std::equal(axis, axis + kAxes, o.axis);
}

PackedInput pack(const ControlInput& c) {
    PackedInput p;
    p.axis[0] = quantise(c.throttle, 0.0);
    p.axis[1] = quantise(c.barPitch, -1.0);
    p.axis[2] = quantise(c.barRoll, -1.0);
    p.axis[3] = quantise(c.steer, -1.0);
    p.axis[4] = quantise(c.brake, 0.0);
    p.axis[5] = quantise(c.trim, 0.0);
    p.flags = static_cast<uint8_t>((c.ignA ? 1 : 0) | (c.ignB ? 2 : 0) | (c.starter ? 4 : 0) | (c.handsOff ? 8 : 0) |
                                   (c.handsOffPitch ? 16 : 0));
    return p;
}

ControlInput unpack(const PackedInput& p) {
    ControlInput c;
    c.throttle = p.axis[0] / kAxisMax;
    c.barPitch = p.axis[1] / kAxisMax;
    c.barRoll = p.axis[2] / kAxisMax;
    c.steer = p.axis[3] / kAxisMax;
    c.brake = p.axis[4] / kAxisMax;
    c.trim = p.axis[5] / kAxisMax;
    c.ignA = (p.flags & 1) != 0;
    c.ignB = (p.flags & 2) != 0;
    c.starter = (p.flags & 4) != 0;
    c.handsOff = (p.flags & 8) != 0;
    c.handsOffPitch = (p.flags & 16) != 0;
    return c;
}

bool Session::start(const GameConfig& cfg, std::string* err) {
    started_ = false;
    WorldConfig wc;
    wc.seed = cfg.seed;
    wc.windFromRad = cfg.windFromDeg * kDeg;
    wc.threads = static_cast<int>(std::clamp(std::thread::hardware_concurrency(), 1u, 8u));
    const std::string path = cfg.dataDir.empty() ? "" : cfg.dataDir + "/world_" + std::to_string(cfg.seed) + ".bin";
    fromCache_ = !path.empty() && World::load(path.c_str(), wc, &world_);
    if (!fromCache_) {
        world_ = World::generate(wc);
        if (!path.empty()) world_.save(path.c_str());  // best effort: without a cache the next start is only slower
    }
    if (world_.terrain().heights().empty()) {
        if (err) *err = "world generation failed";
        return false;
    }
    env_.setObstacles(obstacles(world_));
    steps_ = 0;
    reconfigure(cfg);
    started_ = true;
    return true;
}

void Session::reconfigure(const GameConfig& cfg) {
    cfg_ = cfg;
    reset();
}

void Session::reset() {
    const Airfield& af = world_.airfield();
    EnvConfig ec;
    ec.seed = cfg_.seed;
    ec.windSpeed10m = cfg_.windSpeed10m;
    ec.windFromRad = cfg_.windFromDeg * kDeg;
    ec.freeWindSpeed = 1.9 * cfg_.windSpeed10m;  // geostrophic wind: stronger and veered (Ekman)
    ec.freeWindFromRad = ec.windFromRad + 18.0 * kDeg;
    ec.turbulenceScale = cfg_.turbulence;
    ec.wStar = 2.0 * clamp(cfg_.turbulence, 0.0, 1.0) * std::sqrt(std::fmax(0.0, std::sin(sunAngles(cfg_.timeOfDayH).elevation)));
    env_.init(ec, world_.terrain());

    const bool twoStroke = cfg_.engineType == 582;
    const AircraftSpec spec = quikGT450Loaded(twoStroke ? EngineType::Rotax582 : EngineType::Rotax912UL, kTakeoffWeight);
    const double hd = af.takeoffHeading, back = cfg_.startInAir ? 0.0 : 0.5 * af.length - 40.0;
    Vec3 p{af.n - back * std::cos(hd), af.e - back * std::sin(hd), 0.0};
    if (cfg_.startInAir) {
        p.z = -(world_.terrain().height(p.x, p.y) + kAirStartAgl);
        const double rpm = kAirStartRpm[twoStroke ? 1 : 0];
        ac_.initInFlight(spec, p, hd, 0.5, world_.terrain(), cfg_.seed, rpm);
        throttle0_ = ac_.powerplant().throttleForRpm(rpm, 3, ac_.telemetry().tas, kIsaSeaLevel);
    } else {
        ac_.init(spec, p, hd, world_.terrain(), cfg_.seed);
        throttle0_ = 0.0;
    }
    prev_ = ac_.state();
    air_ = {};
    events_ = 0;
}

void Session::step(const ControlInput& in) {
    prev_ = ac_.state();
    air_ = env_.sample(prev_.posNed, ac_.telemetry().tas, prev_.q_nb, kDt);
    ac_.step(kDt, in, air_);
    events_ |= ac_.telemetry().events;
    ++steps_;
}

}  // namespace trike::app
