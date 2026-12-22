// Tree stage: clustered forest stands, hedgerows along field edges, riparian lines, olive groves and roadside
// cypresses. Emitted tile by tile so neighbouring trees are neighbours in memory.
#include <algorithm>
#include <cmath>

#include "world/builder.h"
#include "world/segment_grid.h"

namespace trike {
namespace {

constexpr int kTile = 16;  // samples
constexpr double kForestTrees = 185000.0;

}  // namespace

void WorldBuilder::placeTrees() {
    const Airfield& a = t.af_;
    float lo = h[0], hi = h[0];
    for (float v : h) { lo = std::min(lo, v); hi = std::max(hi, v); }
    w.hMin_ = std::floor(lo);
    w.hScale_ = (std::ceil(hi) - w.hMin_) / 65535.0f;

    SegmentGrid roads(kWorldN0, kWorldE0, (n - 1) * kWorldDx);
    for (const Road& rd : w.roads_)
        for (size_t i = 0; i + 1 < rd.v.size(); ++i)
            roads.add({rd.v[i].n, rd.v[i].e, rd.v[i + 1].n, rd.v[i + 1].e, 0.5f * rd.width});

    // `add` keeps trees off built-up samples; gardens use `addAny`, which allows them.
    auto place = [&](double pn, double pe, TreeSpecies sp, double height, bool garden) {
        const double al = pn * a.axisN + pe * a.axisE, ac = -pn * a.axisE + pe * a.axisN;
        // Keep the field, its sheds and the approaches clear.
        if (std::fabs(al) < 1100.0 && std::fabs(ac) < 70.0 + 0.1 * std::fabs(al)) return;
        if (padDistance(pn, pe) < 25.0) return;
        const double qn = std::floor((pn - kWorldN0) * 2.0 + 0.5), qe = std::floor((pe - kWorldE0) * 2.0 + 0.5);
        if (qn < 0.0 || qe < 0.0 || qn > 40960.0 || qe > 40960.0) return;
        TreeInstance tr;
        tr.n = static_cast<uint16_t>(qn);
        tr.e = static_cast<uint16_t>(qe);
        const double sn = w.treeN(tr), se = w.treeE(tr);
        const Surface s = static_cast<Surface>(t.lc_[sampleAt(sn, se)]);
        if (s == Surface::Water || s == Surface::Asphalt || s == Surface::Snow || (s == Surface::Urban && !garden)) return;
        if (roads.within(static_cast<float>(sn), static_cast<float>(se), 2.5f)) return;
        const double q = (t.height(sn, se) - static_cast<double>(w.hMin_)) / static_cast<double>(w.hScale_);
        tr.z = static_cast<uint16_t>(clamp(q + 0.5, 0.0, 65535.0));
        tr.species = static_cast<uint8_t>(sp);
        tr.height = static_cast<uint8_t>(clamp(height * 4.0 + 0.5, 6.0, 160.0));
        w.trees_.push_back(tr);
    };
    auto add = [&](double pn, double pe, TreeSpecies sp, double height) { place(pn, pe, sp, height, false); };
    auto addAny = [&](double pn, double pe, TreeSpecies sp, double height) { place(pn, pe, sp, height, true); };

    size_t forest = 0;
    for (uint8_t v : t.lc_) forest += v == static_cast<uint8_t>(Surface::Forest);
    const double perSample = forest ? std::min(2.5, kForestTrees / static_cast<double>(forest)) : 0.0;
    w.trees_.reserve(static_cast<size_t>(kForestTrees * 1.5));

    auto speciesAt = [&](double z, double u) {
        if (z > 950.0) return u < 0.92 ? TreeSpecies::Conifer : TreeSpecies::Broadleaf;
        if (z > 520.0) return u < 0.5 ? TreeSpecies::Conifer : TreeSpecies::Broadleaf;
        if (u < 0.84) return TreeSpecies::Broadleaf;
        return u < 0.93 ? TreeSpecies::Conifer : TreeSpecies::Cypress;
    };
    auto heightFor = [](TreeSpecies sp, double u) {
        switch (sp) {
            case TreeSpecies::Conifer: return 10.0 + 11.0 * u;
            case TreeSpecies::Cypress: return 10.0 + 7.0 * u;
            case TreeSpecies::Poplar: return 13.0 + 10.0 * u;
            case TreeSpecies::Olive: return 3.0 + 2.5 * u;
            default: return 7.0 + 9.0 * u;
        }
    };

    for (int tr0 = 0; tr0 < n - 1; tr0 += kTile)
        for (int tc0 = 0; tc0 < n - 1; tc0 += kTile)
            for (int r = std::max(tr0, 1); r < std::min(tr0 + kTile, n - 1); ++r)
                for (int c = std::max(tc0, 1); c < std::min(tc0 + kTile, n - 1); ++c) {
                    const size_t i = idx(r, c);
                    const Surface s = static_cast<Surface>(t.lc_[i]);
                    if (s == Surface::Water || s == Surface::Urban) continue;
                    const uint32_t key = static_cast<uint32_t>(i);
                    uint32_t k = 0;
                    auto rnd = [&]() { return hash01(seed, key, 1000 + k++); };
                    const double pn = north(r), pe = east(c);
                    const double z = h[i];
                    if (s == Surface::Forest) {
                        const double clump = 1.0 + 0.9 * macro.cover.simplex(pn / 75.0, pe / 75.0);
                        const double thin = 1.0 - 0.6 * smoothstep(1100.0, 1420.0, z);
                        const double want = perSample * clump * thin + rnd();
                        // One dominant species per stand.
                        const double stand = 0.5 + 0.9 * macro.cover.simplex(pn / 420.0 + 77.0, pe / 420.0);
                        for (int q = 0; q < static_cast<int>(want); ++q) {
                            const TreeSpecies sp = speciesAt(z, clamp(stand + 0.25 * (rnd() - 0.5), 0.0, 0.999));
                            const double ht = heightFor(sp, rnd()) * (1.0 - 0.45 * smoothstep(1000.0, 1420.0, z));
                            add(pn + 18.0 * (rnd() - 0.5), pe + 18.0 * (rnd() - 0.5), sp, ht);
                        }
                        continue;
                    }
                    if (s == Surface::Rock || s == Surface::Sand || s == Surface::Snow) continue;
                    if (riverDist[i] >= 1 && riverDist[i] <= 3 && rnd() < 0.30) {
                        const TreeSpecies sp = rnd() < 0.35 ? TreeSpecies::Poplar : TreeSpecies::Broadleaf;
                        add(pn + 16.0 * (rnd() - 0.5), pe + 16.0 * (rnd() - 0.5), sp, heightFor(sp, rnd()));
                        continue;
                    }
                    if (z > 520.0 || s == Surface::Asphalt) continue;
                    // Hedgerows: some of the field boundaries, one side each.
                    for (int side = 0; side < 2; ++side) {
                        const size_t j = side ? i + static_cast<size_t>(n) : i + 1;
                        if (parcel[j] == parcel[i]) continue;
                        if (hash01(seed, std::min(parcel[i], parcel[j]), std::max(parcel[i], parcel[j])) > (len2(pn, pe) < 2200.0 ? 0.55 : 0.30)) continue;
                        const double mn = pn + (side ? 10.0 : 0.0), me = pe + (side ? 0.0 : 10.0);
                        for (int q = 0; q < 2; ++q) {
                            if (rnd() > 0.7) continue;
                            const double u = rnd();
                            const TreeSpecies sp = u < 0.86 ? TreeSpecies::Broadleaf : u < 0.93 ? TreeSpecies::Poplar : TreeSpecies::Cypress;
                            const double along = (q - 0.5) * 9.0 + 4.0 * (rnd() - 0.5), off = 3.0 * (rnd() - 0.5);
                            add(mn + (side ? off : along), me + (side ? along : off), sp, 0.75 * heightFor(sp, rnd()));
                        }
                    }
                    // Olive groves fill a few dry, low fields in loose rows.
                    if (s == Surface::Grass && z < 330.0 && (parcel[i] >> 16) % 100 < 9) {
                        for (int q = 0; q < 2; ++q)
                            if (rnd() < 0.8) add(pn - 5.0 + 10.0 * q + 3.0 * (rnd() - 0.5), pe - 5.0 + 10.0 * q + 3.0 * (rnd() - 0.5),
                                                 TreeSpecies::Olive, heightFor(TreeSpecies::Olive, rnd()));
                    } else if (rnd() < (len2(pn, pe) < 2200.0 ? 0.012 : 0.0035)) {  // solitary trees and small copses
                        const int m = 1 + static_cast<int>(rnd() * rnd() * 7.0);
                        for (int q = 0; q < m; ++q)
                            add(pn + 24.0 * (rnd() - 0.5), pe + 24.0 * (rnd() - 0.5), TreeSpecies::Broadleaf,
                                heightFor(TreeSpecies::Broadleaf, rnd()));
                    }
                }

    // Gardens: trees between and around the houses.
    for (size_t b = 0; b < w.buildings_.size(); ++b) {
        const Building& bd = w.buildings_[b];
        if (bd.village == kNoVillage) continue;
        const uint32_t key = static_cast<uint32_t>(b);
        for (uint32_t q = 0; q < 5; ++q) {
            const double pn = static_cast<double>(bd.n) + 56.0 * (hash01(seed, key, 2000 + 4 * q) - 0.5);
            const double pe = static_cast<double>(bd.e) + 56.0 * (hash01(seed, key, 2001 + 4 * q) - 0.5);
            bool clear = true;
            for (const Building& o : w.buildings_) {
                const double reach = 0.5 * static_cast<double>(o.length) + 3.0;
                if (len2(pn - static_cast<double>(o.n), pe - static_cast<double>(o.e)) < reach) clear = false;
            }
            if (!clear) continue;
            const double u = hash01(seed, key, 2002 + 4 * q);
            const TreeSpecies sp = u < 0.55 ? TreeSpecies::Broadleaf : u < 0.78 ? TreeSpecies::Cypress : TreeSpecies::Olive;
            addAny(pn, pe, sp, 0.7 * heightFor(sp, hash01(seed, key, 2003 + 4 * q)));
        }
    }

    // Cypress avenues on the road stretches near villages.
    for (const Road& rd : w.roads_) {
        if (rd.kind == 2) continue;
        for (size_t k = 0; k + 1 < rd.v.size(); ++k) {
            const double pn = rd.v[k].n, pe = rd.v[k].e;
            bool near = false;
            for (const Village& v : w.villages_) {
                const double d = len2(pn - v.n, pe - v.e);
                near = near || (d > 230.0 && d < 750.0);
            }
            const double dn = static_cast<double>(rd.v[k + 1].n) - pn, de = static_cast<double>(rd.v[k + 1].e) - pe;
            const double len = len2(dn, de);
            if (!near || len < 1.0) continue;
            const double side = k % 2 ? 1.0 : -1.0, off = 0.5 * static_cast<double>(rd.width) + 3.5;
            add(pn - side * off * de / len, pe + side * off * dn / len, TreeSpecies::Cypress,
                heightFor(TreeSpecies::Cypress, hash01(seed, static_cast<uint32_t>(k), 5)));
        }
    }

    // Counting sort into 320 m tiles (stable), so that neighbouring trees are neighbours in memory.
    constexpr int kTiles = 65, kQuanta = 640;
    auto tileOf = [](const TreeInstance& tr) { return (tr.n / kQuanta) * kTiles + tr.e / kQuanta; };
    std::vector<uint32_t> start(kTiles * kTiles + 1, 0);
    for (const TreeInstance& tr : w.trees_) ++start[static_cast<size_t>(tileOf(tr)) + 1];
    for (size_t k = 1; k < start.size(); ++k) start[k] += start[k - 1];
    std::vector<TreeInstance> sorted(w.trees_.size());
    for (const TreeInstance& tr : w.trees_) sorted[start[static_cast<size_t>(tileOf(tr))]++] = tr;
    w.trees_.swap(sorted);
}

}  // namespace trike
