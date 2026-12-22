#include "sim/env/thermals.h"

#include <algorithm>

#include "core/rng.h"

namespace trike {
namespace allen {

double meanUpdraft(double z, double zi, double wStar) {
    const double x = z / zi;
    if (x <= 0.0 || x >= 1.0 / 1.1) return 0.0;
    return wStar * std::cbrt(x) * (1.0 - 1.1 * x);
}

double radius2(double z, double zi) {
    const double x = clamp(z / zi, 0.0, 1.0);
    return std::fmax(10.0, 0.102 * std::cbrt(x) * (1.0 - 0.25 * x) * zi);
}

double r1OverR2(double r2) { return r2 < 600.0 ? 0.0011 * r2 + 0.14 : 0.8; }

double peakFactor(double r1, double r2) {
    return 3.0 * (r2 * r2 * r2 - r2 * r2 * r1) / (r2 * r2 * r2 - r1 * r1 * r1);
}

namespace {
// Downdraft ring above zi/2, between r2 and 2 r2: its flux is this fraction of the core flux at full strength [low].
constexpr double kRingFlux = 0.65;
double ringStrength(double z, double zi) { return clamp(2.5 * (z / zi - 0.5), 0.0, 1.0); }

// Dimensionless radial shape (1 on the axis). A flat core to r1 and a smoothstep flank whose width keeps the flux
// of Allen's revolved trapezoid exactly (a C1 stand-in for Allen's fitted bell curves), minus the ring.
double shape(double r, double r2, double ratio, double pf, double ring) {
    if (r >= 2.0 * r2) return 0.0;
    const double r1 = ratio * r2;
    double s = 1.0;
    if (r > r1) {
        const double target = (r1 * r1 + r1 * r2 + r2 * r2) / 3.0;
        const double d = (std::sqrt(r1 * r1 + 1.2 * (target - r1 * r1)) - r1) / 0.6;
        s = 1.0 - smoothstep(r1, r1 + d, r);
    }
    if (ring > 0.0 && r > r2) {
        // Peak relative to wc chosen so that the ring flux is -ring * kRingFlux * core flux.
        s -= ring * kRingFlux * kPi / (6.0 * pf) * std::sin(kPi * (r - r2) / r2);
    }
    return s;
}
}  // namespace

double updraft(double r, double z, double zi, double wStar, double rGain, double wGain, double wEnv) {
    const double r2 = std::fmax(10.0, radius2(z, zi) * rGain);
    const double ratio = r1OverR2(r2);
    const double pf = peakFactor(ratio * r2, r2);
    const double wc = pf * meanUpdraft(z, zi, wStar) * wGain;
    return wEnv + shape(r, r2, ratio, pf, ringStrength(z, zi)) * (wc - wEnv);
}

}  // namespace allen

namespace {
constexpr int kMaxThermals = 20000;
constexpr int kSpawnTries = 32;
constexpr double kRampFraction = 0.15;  // growth and decay parts of the life cycle [low]
constexpr double kGainLo = 0.7, kGainHi = 1.3;

// Relative likelihood that a surface triggers a thermal [low].
double triggering(Surface s) {
    switch (s) {
        case Surface::Water: return 0.0;
        case Surface::Snow: return 0.15;
        case Surface::Forest: return 0.5;
        case Surface::Grass: return 0.75;
        case Surface::Crop: return 0.9;
        case Surface::Sand:
        case Surface::Dirt:
        case Surface::Asphalt:
        case Surface::Rock:
        case Surface::Urban: return 1.0;
    }
    return 0.75;
}

uint64_t mix(uint64_t x) {  // splitmix64 finaliser
    x += 0x9e3779b97f4a7c15ULL;
    x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ULL;
    x = (x ^ (x >> 27)) * 0x94d049bb133111ebULL;
    return x ^ (x >> 31);
}
}  // namespace

double Thermal::envelope(double t) const {
    if (!active) return 0.0;
    const double age = t - tBirth, ramp = kRampFraction * lifetime;
    return smoothstep(0.0, ramp, age) * smoothstep(0.0, ramp, lifetime - age);
}

double ThermalField::wrap(double x) const {
    const double period = 2.0 * c_.halfSize;
    return x - period * std::floor((x + c_.halfSize) / period);
}

int ThermalField::cellOf(double n, double e) const {
    const double scale = gridN_ / (2.0 * c_.halfSize);
    const int i = std::min(gridN_ - 1, std::max(0, static_cast<int>((n + c_.halfSize) * scale)));
    const int j = std::min(gridN_ - 1, std::max(0, static_cast<int>((e + c_.halfSize) * scale)));
    return i * gridN_ + j;
}

void ThermalField::link(int i) {
    const int c = cellOf(th_[size_t(i)].n, th_[size_t(i)].e);
    cell_[size_t(i)] = c;
    nextIn_[size_t(i)] = head_[size_t(c)];
    head_[size_t(c)] = i;
}

void ThermalField::unlink(int i) {
    int* p = &head_[size_t(cell_[size_t(i)])];
    while (*p != i) p = &nextIn_[size_t(*p)];
    *p = nextIn_[size_t(i)];
}

void ThermalField::spawn(int i, double tBirth, bool first, const ITerrain& terrain) {
    Thermal& t = th_[size_t(i)];
    t.generation = first ? 0u : t.generation + 1u;
    Rng rng(mix(c_.seed ^ mix((uint64_t(i) << 32) | t.generation)), 0x7e41ULL);
    t.lifetime = rng.uniform(kLifeMin, kLifeMax);
    t.tBirth = first ? -rng.uniform() * t.lifetime : tBirth;
    t.rGain = rng.uniform(kGainLo, kGainHi);
    t.wGain = rng.uniform(kGainLo, kGainHi);
    t.active = false;
    const double at = std::max(t.tBirth, 0.0);
    for (int k = 0; k < kSpawnTries && !t.active; ++k) {
        const double n = rng.uniform(-c_.halfSize, c_.halfSize), e = rng.uniform(-c_.halfSize, c_.halfSize);
        const TerrainSample s = terrain.sample(n, e);
        if (rng.uniform() < triggering(s.surface)) {
            t.active = true;
            t.n = wrap(n - c_.driftN * at);
            t.e = wrap(e - c_.driftE * at);
        }
    }
}

void ThermalField::init(const Config& c, const ITerrain& terrain) {
    c_ = c;
    c_.zi = std::fmax(c.zi, 100.0);
    c_.halfSize = std::fmax(c.halfSize, 500.0);
    time_ = 0.0;
    const double side = 2.0 * c_.halfSize;
    const double r2 = allen::radius2(0.4 * c_.zi, c_.zi);
    int count = 0;
    if (c_.wStar > 0.0)  // Allen: N = 0.6 X Y / (zi r2)
        count = static_cast<int>(std::min(double(kMaxThermals), std::round(0.6 * side * side / (c_.zi * r2))));
    // Cells are at least as wide as the largest influence radius (2 r2), so a 3x3 search is complete.
    const double reach = 2.0 * std::fmax(10.0, allen::radius2(c_.zi, c_.zi) * kGainHi);
    gridN_ = std::max(1, std::min(256, static_cast<int>(side / reach)));
    head_.assign(size_t(gridN_) * size_t(gridN_), -1);
    nextIn_.assign(size_t(count), -1);
    cell_.assign(size_t(count), 0);
    th_.assign(size_t(count), Thermal{});
    clouds_.clear();
    clouds_.reserve(size_t(count));
    for (int i = 0; i < count; ++i) {
        spawn(i, 0.0, true, terrain);
        link(i);
    }
    now_ = sums(0.0);
    next_ = sums(kTick);
}

void ThermalField::advance(double t, const ITerrain& terrain) {
    const double tick = std::floor(t / kTick) * kTick;
    if (tick <= time_) return;
    time_ = tick;
    for (int i = 0; i < static_cast<int>(th_.size()); ++i) {
        Thermal& th = th_[size_t(i)];
        if (time_ < th.tBirth + th.lifetime) continue;
        unlink(i);
        // A successor is born on the first tick after the death, so it appears with zero strength.
        while (time_ >= th.tBirth + th.lifetime)
            spawn(i, std::ceil((th.tBirth + th.lifetime) / kTick) * kTick, false, terrain);
        link(i);
    }
    now_ = sums(time_);
    next_ = sums(time_ + kTick);
}

ThermalField::Sums ThermalField::sums(double t) const {
    Sums s;
    for (const Thermal& th : th_) {
        const double a = th.envelope(t) * th.rGain * th.rGain;
        s.area += a;
        s.flux += a * th.wGain;
    }
    return s;
}

// Zero net flux over the area: each thermal contributes env * shape * (wc - we), so
// we = -sum(F) / (A - sum(F / wc)) with F = shape flux of a core of peak wc.
double ThermalField::sinkAt(double z, double t) const {
    const double wbar = allen::meanUpdraft(z, c_.zi, c_.wStar);
    if (wbar <= 0.0) return 0.0;
    const double a = clamp((t - time_) / kTick, 0.0, 1.0);
    const double flux = lerp(now_.flux, next_.flux, a), area = lerp(now_.area, next_.area, a);
    const double r2 = allen::radius2(z, c_.zi);
    const double pf = allen::peakFactor(allen::r1OverR2(r2) * r2, r2);
    const double net = 1.0 - allen::kRingFlux * allen::ringStrength(z, c_.zi);
    const double disc = kPi * r2 * r2 * net;
    const double total = 4.0 * c_.halfSize * c_.halfSize;
    const double free = std::fmax(total - disc * area / pf, 0.5 * total);
    return -wbar * disc * flux / free;
}

double ThermalField::updraftAt(double n, double e, double z, double t) const {
    if (th_.empty() || z <= 0.0 || z >= c_.zi) return 0.0;
    const double we = sinkAt(z, t);
    const double wbar = allen::meanUpdraft(z, c_.zi, c_.wStar);
    const double base = allen::radius2(z, c_.zi);
    const double ring = allen::ringStrength(z, c_.zi);
    const double qn = wrap(n - c_.driftN * t), qe = wrap(e - c_.driftE * t);
    const double period = 2.0 * c_.halfSize, half = c_.halfSize;
    double w = we;
    auto visit = [&](int i) {
        const Thermal& th = th_[size_t(i)];
        double dn = qn - th.n, de = qe - th.e;
        if (dn > half) dn -= period; else if (dn < -half) dn += period;
        if (de > half) de -= period; else if (de < -half) de += period;
        const double r2 = std::fmax(10.0, base * th.rGain);
        const double d2 = dn * dn + de * de;
        if (d2 >= 4.0 * r2 * r2) return;
        const double env = th.envelope(t);
        if (env <= 0.0) return;
        const double ratio = allen::r1OverR2(r2);
        const double pf = allen::peakFactor(ratio * r2, r2);
        w += env * allen::shape(std::sqrt(d2), r2, ratio, pf, ring) * (pf * wbar * th.wGain - we);
    };
    if (gridN_ < 3) {
        for (int i = 0; i < static_cast<int>(th_.size()); ++i) visit(i);
        return w;
    }
    const int c = cellOf(qn, qe), ci = c / gridN_, cj = c % gridN_;
    for (int di = -1; di <= 1; ++di) {
        const int i = (ci + di + gridN_) % gridN_;
        for (int dj = -1; dj <= 1; ++dj) {
            const int j = (cj + dj + gridN_) % gridN_;
            for (int k = head_[size_t(i * gridN_ + j)]; k >= 0; k = nextIn_[size_t(k)]) visit(k);
        }
    }
    return w;
}

size_t ThermalField::activeCount() const {
    return static_cast<size_t>(std::count_if(th_.begin(), th_.end(), [](const Thermal& t) { return t.active; }));
}

void ThermalField::updateLists(double lclAgl, bool cumulus, double groundMsl, double t) {
    clouds_.clear();  // capacity reserved in init(): no allocation
    if (!cumulus) return;
    const double r2 = allen::radius2(0.5 * c_.zi, c_.zi);
    const double base = groundMsl + lclAgl;
    const double depth = 200.0 + 0.5 * std::fmax(c_.zi - lclAgl, 0.0);  // [low] visual cloud depth
    for (const Thermal& th : th_) {
        const double env = th.envelope(t);
        if (env <= 0.0) continue;
        CumulusCloud c;
        c.posNed = {wrap(th.n + c_.driftN * t), wrap(th.e + c_.driftE * t), -base};
        c.baseMsl = base;
        c.radius = (60.0 + r2) * th.rGain * std::sqrt(env);  // [low]
        c.topMsl = base + depth * th.wGain * env;
        c.age = t - th.tBirth;
        c.lifetime = th.lifetime;
        c.strength = env;
        clouds_.push_back(c);
    }
}

}  // namespace trike
