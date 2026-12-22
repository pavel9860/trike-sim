// River stage: channels from the flow graph, monotone water levels, smoothed polylines, carved beds.
#include <algorithm>
#include <cmath>

#include "world/builder.h"

namespace trike {
namespace {

constexpr double kMaxSpacing = 1.45 * kWorldDx;
constexpr size_t kMinVertices = 10;

struct Pos { float n, e; };
struct Pending { int32_t cell, junction, parent; };

}  // namespace

std::vector<uint8_t> cellDistance(const std::vector<uint8_t>& mask, int size) {
    std::vector<uint8_t> d(mask.size());
    for (size_t i = 0; i < d.size(); ++i) d[i] = mask[i] ? 0 : 255;
    auto relax = [&](int r, int c, int rr, int cc) {
        if (rr < 0 || cc < 0 || rr >= size || cc >= size) return;
        uint8_t& v = d[static_cast<size_t>(r * size + c)];
        const int o = d[static_cast<size_t>(rr * size + cc)] + 1;
        if (o < v) v = static_cast<uint8_t>(o);
    };
    for (int r = 0; r < size; ++r)
        for (int c = 0; c < size; ++c) {
            relax(r, c, r, c - 1); relax(r, c, r - 1, c - 1); relax(r, c, r - 1, c); relax(r, c, r - 1, c + 1);
        }
    for (int r = size - 1; r >= 0; --r)
        for (int c = size - 1; c >= 0; --c) {
            relax(r, c, r, c + 1); relax(r, c, r + 1, c + 1); relax(r, c, r + 1, c); relax(r, c, r + 1, c - 1);
        }
    return d;
}

void WorldBuilder::buildRivers() {
    const size_t count = h.size();
    const std::vector<int32_t>& rcv = w.receivers_;
    const std::vector<float>& area = w.areaKm2_;
    const float thr = static_cast<float>(w.cfg_.riverAreaKm2);

    std::vector<uint8_t> channel(count, 0);
    for (size_t i = 0; i < count; ++i) channel[i] = !sea[i] && area[i] >= thr && static_cast<size_t>(rcv[i]) != i;

    std::vector<int32_t> mainDonor(count, -1), firstDonor(count, -1), nextDonor(count, -1);
    for (size_t i = 0; i < count; ++i) {
        if (!channel[i]) continue;
        const size_t r = static_cast<size_t>(rcv[i]);
        nextDonor[i] = firstDonor[r];
        firstDonor[r] = static_cast<int32_t>(i);
        if (mainDonor[r] < 0 || area[i] > area[static_cast<size_t>(mainDonor[r])]) mainDonor[r] = static_cast<int32_t>(i);
    }

    // Water levels, mouths first: follow the terrain but never drop below the downstream level.
    std::vector<float> level(count, 0.0f);
    std::vector<int32_t> order;
    for (size_t i = 0; i < count; ++i)
        if (channel[i] && sea[static_cast<size_t>(rcv[i])]) order.push_back(static_cast<int32_t>(i));
    std::vector<int32_t> mouths = order;
    for (size_t k = 0; k < order.size(); ++k) {
        const size_t i = static_cast<size_t>(order[k]), r = static_cast<size_t>(rcv[i]);
        level[i] = std::max(sea[r] ? 0.0f : level[r], lakeId[i] ? w.lakes_[lakeId[i] - 1u].level : h[i] - 0.6f);
        for (int32_t d = firstDonor[i]; d >= 0; d = nextDonor[static_cast<size_t>(d)]) order.push_back(d);
    }

    // Positions: cell centres with a small wander, then smoothed along the network (consistent at junctions).
    std::vector<Pos> pos(count), tmp(count);
    for (size_t i = 0; i < count; ++i) {
        const int r = static_cast<int>(i) / n, c = static_cast<int>(i) % n;
        const float jn = static_cast<float>(hash01(seed, static_cast<uint32_t>(i), 71) - 0.5) * 9.0f;
        const float je = static_cast<float>(hash01(seed, static_cast<uint32_t>(i), 72) - 0.5) * 9.0f;
        pos[i] = {static_cast<float>(north(r)) + jn, static_cast<float>(east(c)) + je};
    }
    for (int pass = 0; pass < 3; ++pass) {
        for (const int32_t ci : order) {
            const size_t i = static_cast<size_t>(ci), r = static_cast<size_t>(rcv[i]);
            const size_t d = mainDonor[i] >= 0 ? static_cast<size_t>(mainDonor[i]) : i;
            tmp[i] = sea[r] || d == i ? pos[i]
                                      : Pos{0.5f * pos[i].n + 0.25f * (pos[r].n + pos[d].n),
                                            0.5f * pos[i].e + 0.25f * (pos[r].e + pos[d].e)};
        }
        for (const int32_t ci : order) pos[static_cast<size_t>(ci)] = tmp[static_cast<size_t>(ci)];
    }

    // Main stems from the largest mouths, tributaries breadth first so parents are indexed before children.
    std::sort(mouths.begin(), mouths.end(), [&](int32_t a, int32_t b) {
        const float x = area[static_cast<size_t>(a)], y = area[static_cast<size_t>(b)];
        return x != y ? x > y : a < b;
    });
    std::vector<Pending> queue;
    for (const int32_t m : mouths) queue.push_back({m, rcv[static_cast<size_t>(m)], -1});

    auto vertex = [&](size_t i, float lv, float km2) {
        return RiverVertex{pos[i].n, pos[i].e, lv, km2, std::clamp(4.5f * std::sqrt(km2), 5.0f, 60.0f)};
    };
    for (size_t q = 0; q < queue.size(); ++q) {
        const Pending p = queue[q];
        std::vector<int32_t> cells;
        for (int32_t c = p.cell; c >= 0; c = mainDonor[static_cast<size_t>(c)]) cells.push_back(c);
        if (cells.size() < kMinVertices) continue;
        std::reverse(cells.begin(), cells.end());
        const int32_t self = static_cast<int32_t>(w.rivers_.size());
        for (const int32_t c : cells) {
            const size_t i = static_cast<size_t>(c);
            for (int32_t d = firstDonor[i]; d >= 0; d = nextDonor[static_cast<size_t>(d)])
                if (d != mainDonor[i]) queue.push_back({d, c, self});
        }
        River river;
        river.joinsRiver = p.parent;
        auto append = [&](const RiverVertex& v) {
            if (!river.v.empty()) {
                const RiverVertex a = river.v.back();
                const double len = len2(static_cast<double>(v.n - a.n), static_cast<double>(v.e - a.e));
                if (len >= kMaxSpacing)
                    river.v.push_back({0.5f * (a.n + v.n), 0.5f * (a.e + v.e), 0.5f * (a.level + v.level),
                                       0.5f * (a.areaKm2 + v.areaKm2), 0.5f * (a.width + v.width)});
            }
            river.v.push_back(v);
        };
        for (const int32_t c : cells) {
            const size_t i = static_cast<size_t>(c);
            append(vertex(i, level[i], area[i]));
        }
        const size_t j = static_cast<size_t>(p.junction);
        const float last = river.v.back().areaKm2;
        append(vertex(j, sea[j] ? 0.0f : level[j], std::max(sea[j] ? last : area[j], last)));
        w.rivers_.push_back(std::move(river));
    }

    // Carve beds and banks, then mark water.
    std::vector<uint8_t> onRiver(count, 0);
    std::vector<float>& water = t.water_;
    water.assign(count, kDry);
    auto stamp = [&](double pn, double pe, float lv, float km2, float width) {
        const double wd = width;
        const float bed = lv - std::min(3.2f, 0.9f + 0.3f * std::sqrt(km2));
        const double core = std::max(29.0, 0.5 * wd + 8.0), reach = core + 50.0;
        const int r0 = static_cast<int>((pn - reach - kWorldN0) / kWorldDx), c0 = static_cast<int>((pe - reach - kWorldE0) / kWorldDx);
        const int span = static_cast<int>(2.0 * reach / kWorldDx) + 2;
        for (int r = std::max(r0, 0); r <= std::min(r0 + span, n - 1); ++r)
            for (int c = std::max(c0, 0); c <= std::min(c0 + span, n - 1); ++c) {
                const double d = len2(north(r) - pn, east(c) - pe);
                if (d > reach) continue;
                const size_t i = idx(r, c);
                if (d <= core) {
                    h[i] = std::min(h[i], bed);
                    if (d <= std::max(17.0, 0.5 * wd)) water[i] = water[i] <= kDry ? lv : std::min(water[i], lv);
                } else {
                    h[i] = std::min(h[i], lv + 0.3f + static_cast<float>((d - core) * 0.45));
                }
            }
    };
    for (const River& river : w.rivers_)
        for (size_t k = 0; k < river.v.size(); ++k) {
            const RiverVertex& a = river.v[k];
            stamp(a.n, a.e, a.level, a.areaKm2, a.width);
            onRiver[sampleAt(a.n, a.e)] = 1;
            if (k + 1 == river.v.size()) continue;
            const RiverVertex& b = river.v[k + 1];
            stamp(0.5 * static_cast<double>(a.n + b.n), 0.5 * static_cast<double>(a.e + b.e), std::max(b.level, 0.5f * (a.level + b.level)), a.areaKm2, a.width);
        }
    fillLakes();
    // Carved banks (lake shores included) must not leave cliffs behind.
    const hydro::Grid fg{n, n, kWorldDx};
    hydro::talusLimit(fg, h, sea, std::vector<float>(count, 0.85f), 1);
    flattenPad(60.0);
    // Everything below sea level is sea; water levels on dry ground are dropped.
    for (size_t i = 0; i < count; ++i) {
        if (h[i] < 0.0f) water[i] = std::max(water[i], 0.0f);
        else if (water[i] > kDry && h[i] >= water[i]) water[i] = kDry;
    }
    for (size_t i = 0; i < count; ++i)
        if (lakeId[i]) onRiver[i] = 1;  // villages and roads keep clear of lakes as well
    riverDist = cellDistance(onRiver, n);
}

}  // namespace trike
