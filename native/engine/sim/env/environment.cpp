#include "sim/env/environment.h"

namespace trike {
namespace {
constexpr double kLclPerKelvin = 125.0;  // Espy: cloud base ~125 m per K of temperature-dew point spread
constexpr double kWakeTurbulence = 1.5;  // added turbulence fraction per unit velocity deficit [low]
}  // namespace

void Environment::init(const EnvConfig& cfg, const ITerrain& terrain) {
    cfg_ = cfg;
    terrain_ = &terrain;
    time_ = 0.0;
    field_ = terrain.height(0.0, 0.0);
    qfe_ = qfeFromQnh(cfg.qnhPa, field_);
    dT_ = cfg.surfaceTempK - isaTemperature(geopotentialFromGeometric(field_));
    lcl_ = kLclPerKelvin * std::fmax(cfg.surfaceTempK - cfg.dewPointK, 0.0);

    MeanWindParams w;
    w.u10 = cfg.windSpeed10m;
    w.fromRad = cfg.windFromRad;
    w.zi = cfg.zi;
    w.veerRad = cfg.veerRad;
    w.freeSpeed = cfg.freeWindSpeed;
    w.freeFromRad = cfg.freeWindFromRad;
    wind_.init(w, &terrain);
    w20_ = wind_.openSpeed(20.0 * kFt);
    flow_.init(&terrain);

    const Vec3 drift = wind_.at(0.0, 0.0, 0.5 * cfg.zi);
    ThermalField::Config t;
    t.seed = cfg.seed;
    t.zi = cfg.zi;
    t.wStar = cfg.wStar;
    t.halfSize = cfg.thermalAreaHalfSize;
    t.driftN = drift.x;
    t.driftE = drift.y;
    thermals_.init(t, terrain);
    cumulus_ = cfg.wStar > 0.0 && lcl_ < cfg.zi;

    turb_.reset(cfg.seed, cfg.wingspan);
    updateRenderLists();
}

Vec3 Environment::meanWind(const Vec3& posNed) const {
    const double agl = -posNed.z - terrain_->height(posNed.x, posNed.y);
    const Vec3 v = wind_.at(posNed.x, posNed.y, agl);
    return v * (1.0 - wakes_.deficit(posNed.x, posNed.y, agl, v));
}

EnvSample Environment::sample(const Vec3& posNed, double airspeed, const Quat& qnb, double dt) {
    time_ += dt;
    thermals_.advance(time_, *terrain_);

    EnvSample s;
    const double n = posNed.x, e = posNed.y, z = -posNed.z;
    s.agl = z - terrain_->height(n, e);
    s.atm = atmosphere(z, dT_, qfe_, field_);

    const Vec3 base = wind_.at(n, e, s.agl);
    const double deficit = wakes_.deficit(n, e, s.agl, base);
    s.meanWindNed = base * (1.0 - deficit);
    const FlowDisturbance terrainFlow = flow_.at(n, e, z, s.agl, base);
    s.updraft = thermals_.updraftAt(n, e, s.agl, time_) + terrainFlow.updraft;

    const GustOutput g = turb_.step(airspeed, s.agl, w20_, cfg_.windFromRad, qnb, dt);
    const double k = cfg_.turbulenceScale * (1.0 + terrainFlow.turbulence + kWakeTurbulence * deficit);
    s.turbNed = g.velNed * k;
    s.gustRatesBody = g.ratesBody * k;
    s.windNed = s.meanWindNed + s.turbNed + Vec3{0.0, 0.0, -s.updraft};
    return s;
}

}  // namespace trike
