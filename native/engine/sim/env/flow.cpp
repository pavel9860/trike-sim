#include "sim/env/flow.h"

#include <algorithm>
#include <initializer_list>

namespace trike {
namespace {
constexpr double kCell = 150.0;          // terrain smoothing scale [m]
constexpr double kDecay = 200.0;         // e-folding height of the terrain-induced vertical wind [m] [low]
constexpr double kFadeLo = 800.0, kFadeHi = 1200.0;  // terrain effects vanish [m AGL]
constexpr double kMaxSlope = 0.6;        // attached flow limit [low]
constexpr double kRotorGain = 1.5;       // added turbulence fraction in a full rotor [low]

constexpr double kWakeLength = 20.0;     // wake reach in obstacle heights
constexpr double kWakeCap = 500.0;       // [m]
constexpr double kWakeDeficit = 0.6;     // near-wake velocity deficit fraction [low]
constexpr double kWakeDecay = 5.0;       // deficit halves at this many heights [low]
constexpr int kMaxCells = 256;

double reachOf(const Obstacle& o) { return std::fmin(kWakeLength * o.height, kWakeCap) + 0.5 * o.width + o.height; }
}  // namespace

void TerrainFlow::init(const ITerrain* terrain) {
    terrain_ = terrain;
    cache_ = {};
}

const TerrainFlow::Node& TerrainFlow::node(long i, long j) const {
    Node& c = cache_[static_cast<size_t>((i & 15) * 16 + (j & 15))];
    if (!c.valid || c.i != i || c.j != j) {
        const double n = static_cast<double>(i) * kCell, e = static_cast<double>(j) * kCell;
        const double h = terrain_->height(n, e);
        const double np = terrain_->height(n + kCell, e), nm = terrain_->height(n - kCell, e);
        const double ep = terrain_->height(n, e + kCell), em = terrain_->height(n, e - kCell);
        // Differences (not absolute sums) so that flat ground gives exact zeros.
        const double mean = h + ((np - h) + (nm - h) + (ep - h) + (em - h)) / 6.0;
        c = {i, j, mean, (np - nm) / (2.0 * kCell), (ep - em) / (2.0 * kCell), true};
    }
    return c;
}

TerrainFlow::Smooth TerrainFlow::smooth(double n, double e) const {
    const double fn = n / kCell, fe = e / kCell;
    const double in = std::floor(fn), ie = std::floor(fe);
    const long i = static_cast<long>(in), j = static_cast<long>(ie);
    const double a = fn - in, b = fe - ie;
    Smooth s{0.0, 0.0, 0.0};
    const double w[4] = {(1 - a) * (1 - b), (1 - a) * b, a * (1 - b), a * b};
    for (int k = 0; k < 4; ++k) {
        const Node& c = node(i + (k >> 1), j + (k & 1));
        s.h += w[k] * c.h;
        s.gn += w[k] * c.gn;
        s.ge += w[k] * c.ge;
    }
    return s;
}

FlowDisturbance TerrainFlow::at(double n, double e, double zMsl, double agl, const Vec3& wind) const {
    FlowDisturbance out;
    if (terrain_ == nullptr || agl >= kFadeHi) return out;
    const double speed = std::sqrt(wind.x * wind.x + wind.y * wind.y);
    if (speed <= 0.0) return out;
    const double fade = 1.0 - smoothstep(kFadeLo, kFadeHi, agl);
    const Smooth here = smooth(n, e);
    // Kinematic condition w = U . grad h: lift on windward slopes, sink in the lee, decaying with height.
    const double slope = clamp((wind.x * here.gn + wind.y * here.ge) / speed, -kMaxSlope, kMaxSlope);
    out.updraft = speed * slope * std::exp(-std::fmax(agl, 0.0) / kDecay) * fade;

    // Rotor: below a crest that drops steeply towards this point from upwind.
    const double strong = smoothstep(2.0, 7.0, speed);
    if (strong <= 0.0) return out;
    double rotor = 0.0;
    for (const double d : {150.0, 300.0, 500.0}) {
        const double hu = smooth(n - d * wind.x / speed, e - d * wind.y / speed).h;
        const double drop = hu - here.h;
        const double steep = smoothstep(0.15, 0.35, drop / d);
        if (steep <= 0.0) continue;
        rotor = std::fmax(rotor, steep * (1.0 - smoothstep(hu, hu + 0.5 * drop, zMsl)));
    }
    out.turbulence = kRotorGain * rotor * strong * fade;
    return out;
}

void ObstacleWakes::set(const std::vector<Obstacle>& obstacles) {
    obs_.clear();
    for (const Obstacle& o : obstacles)
        if (o.height > 0.0 && o.width > 0.0) obs_.push_back(o);
    start_.clear();
    item_.clear();
    nn_ = ne_ = 0;
    if (obs_.empty()) return;
    double nLo = 1e300, nHi = -1e300, eLo = 1e300, eHi = -1e300;
    for (const Obstacle& o : obs_) {
        const double r = reachOf(o);
        nLo = std::min(nLo, o.n - r);
        nHi = std::max(nHi, o.n + r);
        eLo = std::min(eLo, o.e - r);
        eHi = std::max(eHi, o.e + r);
    }
    n0_ = nLo;
    e0_ = eLo;
    cell_ = std::max({64.0, (nHi - nLo) / kMaxCells, (eHi - eLo) / kMaxCells});
    nn_ = static_cast<int>((nHi - nLo) / cell_) + 1;
    ne_ = static_cast<int>((eHi - eLo) / cell_) + 1;

    auto forCells = [&](const Obstacle& o, auto&& fn) {
        const double r = reachOf(o);
        const int i0 = static_cast<int>((o.n - r - n0_) / cell_), i1 = static_cast<int>((o.n + r - n0_) / cell_);
        const int j0 = static_cast<int>((o.e - r - e0_) / cell_), j1 = static_cast<int>((o.e + r - e0_) / cell_);
        for (int i = i0; i <= std::min(i1, nn_ - 1); ++i)
            for (int j = j0; j <= std::min(j1, ne_ - 1); ++j) fn(size_t(i) * size_t(ne_) + size_t(j));
    };
    start_.assign(size_t(nn_) * size_t(ne_) + 1, 0);
    for (const Obstacle& o : obs_) forCells(o, [&](size_t c) { ++start_[c + 1]; });
    for (size_t c = 1; c < start_.size(); ++c) start_[c] += start_[c - 1];
    item_.assign(size_t(start_.back()), 0);
    std::vector<int> fill(start_.begin(), start_.end() - 1);
    for (int k = 0; k < static_cast<int>(obs_.size()); ++k)
        forCells(obs_[size_t(k)], [&](size_t c) { item_[size_t(fill[c]++)] = k; });
}

// Self-similar wake of a surface-mounted obstacle in the spirit of Counihan, Hunt & Jackson (1974): deficit
// falling roughly as 1/x, wake depth growing slowly with x. Profile shapes and constants are engineering choices
// [low], not taken from the paper.
double ObstacleWakes::deficit(double n, double e, double agl, const Vec3& wind) const {
    if (obs_.empty()) return 0.0;
    const double fi = (n - n0_) / cell_, fj = (e - e0_) / cell_;
    if (!(fi >= 0.0 && fj >= 0.0 && fi < nn_ && fj < ne_)) return 0.0;
    const double speed = std::sqrt(wind.x * wind.x + wind.y * wind.y);
    if (speed <= 0.0) return 0.0;
    const double un = wind.x / speed, ue = wind.y / speed;
    const size_t c = size_t(static_cast<int>(fi)) * size_t(ne_) + size_t(static_cast<int>(fj));
    double keep = 1.0;
    for (int k = start_[c]; k < start_[c + 1]; ++k) {
        const Obstacle& o = obs_[size_t(item_[size_t(k)])];
        const double H = o.height;
        const double dn = n - o.n, de = e - o.e;
        const double x = dn * un + de * ue;  // downwind distance
        const double len = std::fmin(kWakeLength * H, kWakeCap);
        if (x <= -H || x >= len) continue;
        const double xi = std::fmax(x, 0.0) / H;
        const double depth = H * (1.0 + 0.3 * std::sqrt(xi));
        if (agl >= 1.5 * depth) continue;
        const double y = std::fabs(de * un - dn * ue);
        const double half = 0.5 * o.width, spread = H + 0.1 * std::fmax(x, 0.0);
        if (y >= half + spread) continue;
        const double d = kWakeDeficit / (1.0 + xi / kWakeDecay) * smoothstep(-H, H, x) *
                         (1.0 - smoothstep(0.75 * len, len, x)) * (1.0 - smoothstep(half, half + spread, y)) *
                         (1.0 - smoothstep(0.7 * depth, 1.5 * depth, agl));
        keep *= 1.0 - d;
    }
    return std::fmin(1.0 - keep, 0.8);
}

}  // namespace trike
