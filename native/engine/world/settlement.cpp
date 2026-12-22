// Village stage: site selection, gentle pads, streets of oriented buildings and the airfield sheds.
#include <algorithm>
#include <cmath>

#include "core/rng.h"
#include "world/builder.h"
#include "world/detmath.h"

namespace trike {
namespace {

struct Site { int r, c; float score; };

bool overlaps(const std::vector<Building>& all, size_t first, float n, float e, float len) {
    for (size_t i = first; i < all.size(); ++i) {
        const float dn = all[i].n - n, de = all[i].e - e, min = 0.52f * (all[i].length + len) + 1.0f;
        if (dn * dn + de * de < min * min) return true;
    }
    return false;
}

}  // namespace

void WorldBuilder::buildVillages() {
    Rng rng(seed, 0x76696c6cULL);
    urban.assign(h.size(), 0);
    const std::vector<uint8_t> seaDist = cellDistance(sea, n);

    // Candidate sites on a 200 m lattice; relief limits and spacing relax until enough are found.
    const size_t target = 3 + rng.next() % 3;
    std::vector<Site> chosen;
    const float limits[] = {0.12f, 0.18f, 0.26f, 0.40f};
    const double spacings[] = {3200.0, 2600.0, 2000.0, 1700.0};
    for (int pass = 0; pass < 4 && chosen.size() < std::max<size_t>(3, pass < 2 ? target : 3); ++pass) {
        std::vector<Site> cand;
        for (int r = 30; r < n - 30; r += 10)
            for (int c = 30; c < n - 30; c += 10) {
                const size_t i = idx(r, c);
                const double home = len2(north(r), east(c));
                if (home < 1900.0 || home > 8000.0 || h[i] < 6.0f || h[i] > 460.0f || riverDist[i] < 17 || seaDist[i] < 20) continue;
                float slope = 0.0f;
                for (int a = -10; a <= 10; a += 2)
                    for (int b = -10; b <= 10; b += 2)
                        if (a * a + b * b <= 100) slope = std::max(slope, slopeAt(r + a, c + b));
                if (slope > limits[pass]) continue;
                // Prefer flat spots not too far from a river valley (water and farmland).
                const float score = slope + 0.05f * static_cast<float>(rng.uniform()) +
                                    0.0006f * static_cast<float>(std::min<int>(riverDist[i], 100));
                cand.push_back({r, c, score});
            }
        std::sort(cand.begin(), cand.end(), [](const Site& a, const Site& b) {
            return a.score != b.score ? a.score < b.score : (a.r != b.r ? a.r < b.r : a.c < b.c);
        });
        for (const Site& s : cand) {
            if (chosen.size() >= target) break;
            bool far = true;
            for (const Site& o : chosen)
                if (len2((s.r - o.r) * kWorldDx, (s.c - o.c) * kWorldDx) < spacings[pass]) far = false;
            if (far) chosen.push_back(s);
        }
    }

    for (const Site& s : chosen) {
        const double vn = north(s.r), ve = east(s.c);
        // Least-squares plane through the neighbourhood, gradient limited, blended in as the village pad.
        constexpr int kR = 16;
        double sum = 0, sx = 0, sy = 0, sxx = 0, syy = 0;
        int cnt = 0;
        for (int a = -kR; a <= kR; ++a)
            for (int b = -kR; b <= kR; ++b) {
                if (a * a + b * b > kR * kR) continue;
                const double z = h[idx(s.r + a, s.c + b)], y = a * kWorldDx, x = b * kWorldDx;
                sum += z; sx += x * z; sy += y * z; sxx += x * x; syy += y * y;
                ++cnt;
            }
        const double mean = sum / cnt, ge = clamp(sx / sxx, -0.07, 0.07), gn = clamp(sy / syy, -0.07, 0.07);
        for (int a = -kR - 2; a <= kR + 2; ++a)
            for (int b = -kR - 2; b <= kR + 2; ++b) {
                const size_t i = idx(s.r + a, s.c + b);
                const double k = 1.0 - smoothstep(150.0, 360.0, len2(a, b) * kWorldDx);
                if (k <= 0.0 || sea[i] || t.water_[i] > kDry) continue;
                const double plane = mean + gn * a * kWorldDx + ge * b * kWorldDx;
                h[i] = static_cast<float>(lerp(h[i], plane, k * 0.92));
            }

        // Streets: a main street along the contour (random when flat) with side lanes and parallels.
        double dn = -ge, de = gn;
        if (len2(dn, de) < 0.015) wdet::sinCos(rng.uniform(0.0, 2.0 * kPi), &de, &dn);
        const double inv = 1.0 / std::sqrt(dn * dn + de * de);
        dn *= inv;
        de *= inv;
        const uint32_t village = static_cast<uint32_t>(w.villages_.size());
        const size_t first = w.buildings_.size();
        auto add = [&](double pn, double pe, double heading, float len, float wid, float ht, BuildingType type) {
            const float fn = static_cast<float>(pn), fe = static_cast<float>(pe);
            if (overlaps(w.buildings_, first, fn, fe, len)) return false;
            const size_t i = sampleAt(fn, fe);
            if (t.water_[i] > kDry || sea[i] || riverDist[i] < 6) return false;
            urban[i] = 1;
            w.buildings_.push_back({fn, fe, 0.0f, static_cast<float>(heading), len, wid, ht, village, type});
            return true;
        };
        const double mainHeading = wdet::atan2(de, dn);
        add(vn - de * 26.0, ve + dn * 26.0, mainHeading, 26.0f, 13.0f, 15.0f, BuildingType::Church);
        struct Street { double on, oe, sn, se, half; };
        const double lane = rng.uniform(62.0, 80.0), cross = rng.uniform(-60.0, 60.0);
        const Street lanes[] = {{0, 0, dn, de, rng.uniform(170.0, 230.0)},
                                  {cross * dn, cross * de, -de, dn, rng.uniform(110.0, 170.0)},
                                  {-de * lane, dn * lane, dn, de, rng.uniform(80.0, 150.0)},
                                  {de * lane, -dn * lane, dn, de, rng.uniform(60.0, 130.0)}};
        for (const Street& st : lanes) {
            Road street{{}, 5.0f, 2};
            for (double al = -st.half; al <= st.half + 1.0; al += st.half / 4.0)
                street.v.push_back({static_cast<float>(vn + st.on + st.sn * al), static_cast<float>(ve + st.oe + st.se * al)});
            streets.push_back(std::move(street));
            const double heading = wdet::atan2(st.se, st.sn);
            for (double al = -st.half; al <= st.half; al += 8.0) {
                const double pn = vn + st.on + st.sn * al, pe = ve + st.oe + st.se * al;
                if (std::fabs(al) < 0.7 * st.half) urban[sampleAt(pn, pe)] = 1;
            }
            for (int side = -1; side <= 1; side += 2)
                for (double al = -st.half + rng.uniform(0.0, 9.0); al <= st.half; al += rng.uniform(14.0, 22.0)) {
                    if (rng.uniform() < 0.18) continue;
                    const double off = side * rng.uniform(11.0, 15.0);
                    const bool barn = std::fabs(al) > 0.75 * st.half && rng.uniform() < 0.5;
                    const float len = static_cast<float>(barn ? rng.uniform(15.0, 24.0) : rng.uniform(9.0, 15.0));
                    const float wid = static_cast<float>(barn ? rng.uniform(9.0, 12.0) : rng.uniform(7.0, 9.5));
                    const float ht = static_cast<float>(barn ? rng.uniform(5.5, 7.5) : rng.uniform(6.0, 10.0));
                    add(vn + st.on + st.sn * al - st.se * off, ve + st.oe + st.se * al + st.sn * off,
                        heading + rng.uniform(-0.09, 0.09), len, wid, ht, barn ? BuildingType::Barn : BuildingType::House);
                }
        }
        w.villages_.push_back({vn, ve, static_cast<int32_t>(first),
                               static_cast<int32_t>(w.buildings_.size() - first)});
    }

    // Two hangars beside the runway, inside the flat pad (the clubhouse and tower are props).
    const Airfield& a = t.af_;
    auto shed = [&](double along, double across, float len, float wid, float ht, BuildingType type) {
        w.buildings_.push_back({static_cast<float>(along * a.axisN - across * a.axisE),
                                static_cast<float>(along * a.axisE + across * a.axisN), 0.0f,
                                static_cast<float>(a.heading), len, wid, ht, kNoVillage, type});
    };
    shed(-95.0, -78.0, 19.0f, 15.0f, 5.6f, BuildingType::Hangar);
    shed(-66.0, -78.0, 19.0f, 15.0f, 5.6f, BuildingType::Hangar);
}

}  // namespace trike
