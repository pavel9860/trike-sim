// Lakes: basins dug into gentle valley floors before routing, so that priority-flood fills each one to a level
// surface at its spill point and the river network flows through it.
#include <algorithm>
#include <cmath>

#include "core/rng.h"
#include "world/builder.h"

namespace trike {
namespace {
constexpr int kMinLakeCells = 14;
}

// Picks sites on coarse channels and digs irregular bowls into the fine grid.
void WorldBuilder::digLakes(const std::vector<float>& z, const hydro::FlowGraph& flow, int coarse) {
    Rng rng(seed, 0x6c616b65ULL);
    const size_t target = 3 + rng.next() % 3;  // a site may fail to hold water
    const float limits[] = {0.025f, 0.05f, 0.09f};
    std::vector<std::pair<int, int>> chosen;
    for (int pass = 0; pass < 3 && chosen.size() < target; ++pass) {
        std::vector<std::pair<uint32_t, int>> cand;
        for (int r = 20; r < coarse - 20; r += 2)
            for (int c = 20; c < coarse - 20; c += 2) {
                const size_t i = static_cast<size_t>(r * coarse + c);
                const float km2 = flow.area[i] * 1.0e-6f;
                if (km2 < 1.6f || km2 > 40.0f || z[i] < 18.0f || z[i] > 650.0f) continue;
                if (len2(north(2 * r), east(2 * c)) < 2800.0) continue;
                size_t j = i;
                for (int k = 0; k < 8; ++k) j = static_cast<size_t>(flow.rcv[j]);
                if (z[i] - z[j] > limits[pass] * 320.0f) continue;
                cand.emplace_back(hash32(seed, static_cast<uint32_t>(i), 901), static_cast<int>(i));
            }
        std::sort(cand.begin(), cand.end());
        for (const auto& s : cand) {
            if (chosen.size() >= target) break;
            const int r = 2 * (s.second / coarse), c = 2 * (s.second % coarse);
            bool far = true;
            for (const auto& o : chosen) far = far && len2(r - o.first, c - o.second) * kWorldDx > 2600.0;
            if (far) chosen.emplace_back(r, c);
        }
    }

    for (const auto& site : chosen) {
        const int r0 = site.first, c0 = site.second;
        const double radius = rng.uniform(130.0, 290.0), depth = rng.uniform(4.0, 8.0);
        const int reach = static_cast<int>((radius * 1.35 + 90.0) / kWorldDx) + 1;
        if (r0 - reach < 0 || c0 - reach < 0 || r0 + reach >= n || c0 + reach >= n) continue;
        auto shaped = [&](int r, int c) {
            const double wob = 1.0 + 0.34 * macro.detail.fbm(north(r) / 190.0 + 5.0, east(c) / 190.0, 3) * 1.6;
            return len2(r - r0, c - c0) * kWorldDx / wob;
        };
        float rim = 1e9f;
        for (int r = r0 - reach; r <= r0 + reach; ++r)
            for (int c = c0 - reach; c <= c0 + reach; ++c) {
                const double d = shaped(r, c);
                if (d >= radius && d < radius + 30.0) rim = std::min(rim, h[idx(r, c)]);
            }
        if (rim < 8.0f || h[idx(r0, c0)] - rim > 35.0f) continue;
        for (int r = r0 - reach; r <= r0 + reach; ++r)
            for (int c = c0 - reach; c <= c0 + reach; ++c) {
                const double d = shaped(r, c);
                float& v = h[idx(r, c)];
                if (d < radius) v = std::min(v, rim - static_cast<float>(0.5 + depth * (1.0 - (d * d) / (radius * radius))));
                else if (d < radius + 80.0) v = std::min(v, rim + static_cast<float>(0.4 + (d - radius) * 0.3));
            }
        lakeSites.push_back(static_cast<int32_t>(idx(r0, c0)));
    }
}

// After the flood: cells raised around each site form the lake; its level is the lowest filled height.
void WorldBuilder::findLakes(const std::vector<float>& bed) {
    lakeId.assign(h.size(), 0);
    for (const int32_t site : lakeSites) {
        if (h[static_cast<size_t>(site)] - bed[static_cast<size_t>(site)] < 0.3f || lakeId[static_cast<size_t>(site)]) continue;
        std::vector<int32_t> cells{site};
        const uint8_t id = static_cast<uint8_t>(w.lakes_.size() + 1);
        lakeId[static_cast<size_t>(site)] = id;
        float level = h[static_cast<size_t>(site)];
        for (size_t k = 0; k < cells.size() && cells.size() < 4000; ++k) {
            const int r = cells[k] / n, c = cells[k] % n;
            level = std::min(level, h[static_cast<size_t>(cells[k])]);
            for (int d = 0; d < 8; ++d) {
                const int rr = r + hydro::kDr[d], cc = c + hydro::kDc[d];
                if (rr < 1 || cc < 1 || rr >= n - 1 || cc >= n - 1) continue;
                const size_t j = idx(rr, cc);
                if (lakeId[j] || sea[j] || h[j] - bed[j] < 0.3f) continue;
                lakeId[j] = id;
                cells.push_back(static_cast<int32_t>(j));
            }
        }
        if (static_cast<int>(cells.size()) < kMinLakeCells) {
            for (const int32_t c : cells) lakeId[static_cast<size_t>(c)] = 0;
            continue;
        }
        double sn = 0.0, se = 0.0;
        for (const int32_t c : cells) {
            sn += north(c / n);
            se += east(c % n);
        }
        const double count = static_cast<double>(cells.size());
        w.lakes_.push_back({static_cast<float>(sn / count), static_cast<float>(se / count), level,
                            static_cast<float>(std::sqrt(count * kWorldDx * kWorldDx / kPi))});
    }
}

// Restores the dug beds, keeps the shore above the surface (the outflow channel is exempt) and fills the water.
void WorldBuilder::fillLakes() {
    for (int r = 1; r < n - 1; ++r)
        for (int c = 1; c < n - 1; ++c) {
            const size_t i = idx(r, c);
            if (const uint8_t id = lakeId[i]) {
                const float level = w.lakes_[id - 1u].level;
                h[i] = std::min(lakeBed[i], level - 0.5f);
                t.water_[i] = level;
                continue;
            }
            if (t.water_[i] > kDry) continue;
            for (int d = 0; d < 8; ++d) {
                const uint8_t id = lakeId[idx(r + hydro::kDr[d], c + hydro::kDc[d])];
                if (id) h[i] = std::max(h[i], w.lakes_[id - 1u].level + 0.2f);
            }
        }
}

}  // namespace trike
