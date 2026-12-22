#include "world/world.h"

#include <algorithm>
#include <cmath>

#include "world/builder.h"
#include "world/detmath.h"

namespace trike {
namespace {
using Clock = std::chrono::steady_clock;
double msSince(Clock::time_point t0) { return std::chrono::duration<double, std::milli>(Clock::now() - t0).count(); }
}  // namespace

World World::generate(const WorldConfig& cfg, GenStats* stats) {
    const auto start = Clock::now();
    GenStats st;
    World w;
    w.cfg_ = cfg;
    w.macro_ = std::make_shared<const MacroShape>(cfg.seed);
    Heightfield& t = w.terrain_;
    t.g_ = {kWorldSize, kWorldDx, kWorldN0, kWorldE0};

    Airfield& a = t.af_;
    a.paved = cfg.pavedRunway;
    a.takeoffHeading = std::fmod(cfg.windFromRad, 2.0 * kPi);
    if (a.takeoffHeading < 0.0) a.takeoffHeading += 2.0 * kPi;
    a.heading = std::fmod(a.takeoffHeading, kPi);
    wdet::sinCos(a.heading, &a.axisE, &a.axisN);

    WorldBuilder b{w, t, *w.macro_, cfg.seed, std::max(cfg.threads, 1), kWorldSize, t.h_,
                   {}, {}, {}, {}, {}, {}, {}, {}, 0};
    b.buildTerrain(st);
    auto t0 = Clock::now();
    b.buildRivers();
    st.msHydro += msSince(t0);
    t0 = Clock::now();
    b.buildVillages();
    b.buildRoads();
    b.placeProps();
    st.msObjects = msSince(t0);
    t0 = Clock::now();
    b.buildLandcover();
    st.msLandcover = msSince(t0);
    t0 = Clock::now();
    b.placeTrees();
    b.finish();
    st.msObjects += msSince(t0);

    st.msTotal = msSince(start);
    st.peakBytes = b.peakBytes + w.memoryBytes();
    const auto mm = std::minmax_element(t.h_.begin(), t.h_.end());
    st.minHeight = *mm.first;
    st.maxHeight = *mm.second;
    if (stats) *stats = st;
    return w;
}

void WorldBuilder::finish() {
    for (Building& bd : w.buildings_) {
        // Sit on the lowest corner so no wall floats.
        const double hh = 0.5 * static_cast<double>(std::max(bd.length, bd.width)), bn = bd.n, be = bd.e;
        double base = t.height(bn, be);
        for (int k = 0; k < 4; ++k)
            base = std::min(base, t.height(bn + ((k & 1) ? hh : -hh), be + ((k & 2) ? hh : -hh)));
        bd.baseH = static_cast<float>(base);
    }
    w.checksum_ = WorldIoChecksum(w);
}

double World::outerHeight(double n, double e) const {
    const GridSpec& g = terrain_.g_;
    const double cn = clamp(n, g.n0, g.n0 + g.extent()), ce = clamp(e, g.e0, g.e0 + g.extent());
    const double dist = len2(n - cn, e - ce);
    if (dist == 0.0 || !macro_) return terrain_.height(cn, ce);
    const double blend = 1.0 - smoothstep(0.0, 2500.0, dist);
    double v = macro_->height(n, e);
    if (blend > 0.0) v += blend * (terrain_.height(cn, ce) - macro_->height(cn, ce));
    return v;
}

}  // namespace trike
