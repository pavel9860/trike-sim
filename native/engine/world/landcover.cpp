// Landcover stage: water, shore, rock and snow from the terrain; forest from noise, relief and rivers; farmland as
// irregular fields (anisotropic Voronoi cells aligned with the contours).
#include <algorithm>
#include <cmath>

#include "world/builder.h"
#include "world/parallel.h"

namespace trike {
namespace {

constexpr double kParcel = 210.0;  // mean field spacing [m]

struct FieldSeed {
    float n, e;    // position
    float ax, ay;  // long-axis unit vector (north, east)
    float stretch;
    uint32_t id;
};

}  // namespace

void WorldBuilder::buildLandcover() {
    const std::vector<uint8_t> seaDist = cellDistance(sea, n);

    // Field seeds on a jittered lattice, each with its own frame along the local contour.
    const int lat = static_cast<int>((n - 1) * kWorldDx / kParcel) + 3;
    std::vector<FieldSeed> seeds(static_cast<size_t>(lat * lat));
    parallelRows(threads, lat, [&](int a) {
        for (int b = 0; b < lat; ++b) {
            const uint32_t k = static_cast<uint32_t>(a * lat + b);
            FieldSeed& f = seeds[k];
            f.n = static_cast<float>(kWorldN0 + (a - 1 + 0.1 + 0.8 * hash01(seed, k, 1)) * kParcel);
            f.e = static_cast<float>(kWorldE0 + (b - 1 + 0.1 + 0.8 * hash01(seed, k, 2)) * kParcel);
            f.id = hash32(seed, k, 3);
            const double fn = f.n, fe = f.e;
            const double gn = t.height(fn + 120.0, fe) - t.height(fn - 120.0, fe);
            const double ge = t.height(fn, fe + 120.0) - t.height(fn, fe - 120.0);
            // Flat land takes a regional direction from noise; slopes turn the fields along the contour.
            const double qn = macro.cover.simplex(fn / 2300.0, fe / 2300.0);
            const double qe = macro.cover.simplex(fn / 2300.0 + 31.0, fe / 2300.0 - 7.0);
            const double k2 = smoothstep(2.0, 14.0, std::sqrt(gn * gn + ge * ge));
            double ax = lerp(qn, -ge / (std::sqrt(gn * gn + ge * ge) + 1e-9), k2);
            double ay = lerp(qe, gn / (std::sqrt(gn * gn + ge * ge) + 1e-9), k2);
            const double len = std::sqrt(ax * ax + ay * ay);
            if (len < 1e-6) { ax = 1.0; ay = 0.0; } else { ax /= len; ay /= len; }
            f.ax = static_cast<float>(ax);
            f.ay = static_cast<float>(ay);
            f.stretch = static_cast<float>(1.1 + 0.8 * hash01(seed, k, 4));
        }
    });

    // Woodland and edge-jitter noise on a 40 m lattice (bilinear in between).
    const int half = (n - 1) / 2 + 1;
    std::vector<float> woodGrid(static_cast<size_t>(half * half)), jitGrid(woodGrid.size()), warpN(woodGrid.size()), warpE(woodGrid.size());
    parallelRows(threads, half, [&](int r) {
        for (int c = 0; c < half; ++c) {
            const double pn = north(2 * r), pe = east(2 * c);
            const size_t i = static_cast<size_t>(r * half + c);
            warpN[i] = static_cast<float>(17.0 * macro.cover.simplex(pn / 310.0, pe / 310.0));
            warpE[i] = static_cast<float>(17.0 * macro.cover.simplex(pn / 310.0 + 9.0, pe / 310.0 + 4.0));
            jitGrid[i] = static_cast<float>(macro.cover.fbm(pn / 130.0, pe / 130.0, 2));
            woodGrid[i] = static_cast<float>(macro.cover.warpedFbm(pn / 900.0, pe / 900.0, 4, 0.6) +
                                             0.22 * macro.cover.fbm(pn / 190.0 + 50.0, pe / 190.0, 3));
        }
    });
    auto upsample = [&](const std::vector<float>& g, int r, int c) {
        const int r0 = r / 2, c0 = c / 2, r1 = std::min(r0 + (r & 1), half - 1), c1 = std::min(c0 + (c & 1), half - 1);
        return 0.25f * (g[static_cast<size_t>(r0 * half + c0)] + g[static_cast<size_t>(r0 * half + c1)] +
                        g[static_cast<size_t>(r1 * half + c0)] + g[static_cast<size_t>(r1 * half + c1)]);
    };

    auto nearLake = [&](int r, int c) {
        for (int a = std::max(r - 1, 0); a <= std::min(r + 1, n - 1); ++a)
            for (int b = std::max(c - 1, 0); b <= std::min(c + 1, n - 1); ++b)
                if (lakeId[idx(a, b)]) return true;
        return false;
    };
    t.lc_.assign(h.size(), 0);
    t.tint_.assign(h.size(), 128);
    parcel.assign(h.size(), 0);
    parallelRows(threads, n, [&](int r) {
        for (int c = 0; c < n; ++c) {
            const size_t i = idx(r, c);
            const double pn = north(r), pe = east(c);
            auto set = [&](Surface s) { t.lc_[i] = static_cast<uint8_t>(s); };
            const float z = h[i];
            const double zd = z;
            if (t.water_[i] > kDry && z < t.water_[i]) { set(Surface::Water); continue; }
            // Slope over a 160 m base: stable class boundaries instead of per-sample speckle.
            const int ra = std::max(r - 4, 0), rb = std::min(r + 4, n - 1), ca = std::max(c - 4, 0), cb = std::min(c + 4, n - 1);
            const float sn = (h[idx(rb, c)] - h[idx(ra, c)]) / (static_cast<float>(rb - ra) * static_cast<float>(kWorldDx));
            const float se = (h[idx(r, cb)] - h[idx(r, ca)]) / (static_cast<float>(cb - ca) * static_cast<float>(kWorldDx));
            const float slope = std::sqrt(sn * sn + se * se);
            const double jit = static_cast<double>(upsample(jitGrid, r, c));

            // Field lookup with slightly warped coordinates so edges are not ruler straight.
            const float wn = static_cast<float>(pn) + upsample(warpN, r, c);
            const float we = static_cast<float>(pe) + upsample(warpE, r, c);
            const int a0 = static_cast<int>((static_cast<double>(wn) - kWorldN0) / kParcel) + 1, b0 = static_cast<int>((static_cast<double>(we) - kWorldE0) / kParcel) + 1;
            float best = 1e30f;
            uint32_t id = 0;
            for (int a = std::max(a0 - 1, 0); a <= std::min(a0 + 1, lat - 1); ++a)
                for (int b = std::max(b0 - 1, 0); b <= std::min(b0 + 1, lat - 1); ++b) {
                    const FieldSeed& f = seeds[static_cast<size_t>(a * lat + b)];
                    const float dn = wn - f.n, de = we - f.e;
                    const float u = std::fabs(dn * f.ax + de * f.ay) / f.stretch;
                    const float v = std::fabs(de * f.ax - dn * f.ay) * (0.5f + 0.5f * f.stretch);
                    const float d = std::max(u, v) + 0.12f * std::min(u, v);
                    if (d < best) { best = d; id = f.id; }
                }
            parcel[i] = id;

            if (z < 3.0f && seaDist[i] <= 14 && slope < 0.3f) { set(Surface::Sand); continue; }
            if (z > 1580.0f + 90.0f * static_cast<float>(jit) && slope < 1.0f) { set(Surface::Snow); continue; }
            if (slope > 0.70f - 0.12f * upsample(woodGrid, r, c) + 0.04f * static_cast<float>(jit) || (z > 1380.0f + 160.0f * static_cast<float>(jit) && slope > 0.24f)) {
                set(Surface::Rock);
                continue;
            }
            const double al = pn * t.af_.axisN + pe * t.af_.axisE, ac = -pn * t.af_.axisE + pe * t.af_.axisN;
            const double ragged = 45.0 * macro.cover.simplex(pn / 140.0, pe / 140.0);
            if (std::fabs(al) < 390.0 + ragged && std::fabs(ac) < 95.0 + ragged) {
                set(t.af_.paved && t.af_.contains(pn, pe) ? Surface::Asphalt : Surface::Grass);
                continue;
            }
            if (urban[i]) { set(Surface::Urban); continue; }
            // Muddy, reedy margins round the lakes.
            if (riverDist[i] <= 1 && nearLake(r, c) && jit > -0.15) { set(Surface::Dirt); continue; }

            // Woodland: patchy noise, favoured by slopes, altitude (below the tree line) and river banks.
            const double wood = static_cast<double>(upsample(woodGrid, r, c));
            double thr = 0.34;
            thr -= 0.44 * smoothstep(0.10, 0.34, slope);
            thr -= 0.20 * smoothstep(230.0, 480.0, zd) + 0.30 * smoothstep(480.0, 800.0, zd);
            thr += 1.20 * smoothstep(1180.0, 1420.0, zd);
            if (riverDist[i] <= 3) thr -= 0.35;
            if (z < 6.0f && seaDist[i] <= 25) thr += 0.3;
            thr += 1.0 - smoothstep(60.0, 220.0, padDistance(pn, pe));  // open ground round the field
            if (wood > thr) { set(Surface::Forest); continue; }

            const uint32_t kind = id % 100;
            if (z > 1380.0f) {  // gentle summits: alpine meadow broken by rock outcrops
                set(upsample(woodGrid, r, c) > 0.12f ? Surface::Rock : Surface::Grass);
                continue;
            }
            const bool arable = slope < 0.17f + 0.03f * static_cast<float>(jit) && z < 520.0f && riverDist[i] > 2;
            t.tint_[i] = static_cast<uint8_t>(92 + (id >> 8) % 73);
            if (!arable) set(Surface::Grass);
            else if (kind < (z < 260.0f ? 46u : 25u)) set(Surface::Crop);
            else if (kind < (z < 260.0f ? 57u : 29u)) set(Surface::Dirt);
            else set(Surface::Grass);
        }
    });

    // Every village building must stand on Urban, whatever the terrain rules said.
    for (const Building& b : w.buildings_) {
        if (b.village == kNoVillage) continue;
        t.lc_[sampleAt(b.n, b.e)] = static_cast<uint8_t>(Surface::Urban);
    }
}

}  // namespace trike
