// Road stage: least-cost routes (A* on a 60 m lattice) joining the airfield and the villages, smoothed into
// centrelines, graded into the terrain, with bridges where they cross rivers.
#include <algorithm>
#include <cmath>
#include <functional>
#include <queue>

#include "world/builder.h"
#include "world/segment_grid.h"

namespace trike {
namespace {
constexpr int kStep = 3;  // samples per lattice cell
constexpr int kL = (kWorldSize - 1) / kStep + 1;
constexpr double kCell = kStep * kWorldDx;

// Chaikin corner cutting (end points kept) followed by resampling at most `spacing` apart.
std::vector<RoadVertex> smoothLine(std::vector<RoadVertex> p, int passes, float spacing) {
    for (int pass = 0; pass < passes && p.size() > 2; ++pass) {
        std::vector<RoadVertex> q{p.front()};
        for (size_t k = 0; k + 1 < p.size(); ++k) {
            q.push_back({0.75f * p[k].n + 0.25f * p[k + 1].n, 0.75f * p[k].e + 0.25f * p[k + 1].e});
            q.push_back({0.25f * p[k].n + 0.75f * p[k + 1].n, 0.25f * p[k].e + 0.75f * p[k + 1].e});
        }
        q.push_back(p.back());
        p.swap(q);
    }
    std::vector<RoadVertex> out{p.front()};
    float carry = 0.0f;
    for (size_t k = 0; k + 1 < p.size(); ++k) {
        const float dn = p[k + 1].n - p[k].n, de = p[k + 1].e - p[k].e, len = std::sqrt(dn * dn + de * de);
        float s = spacing - carry;
        for (; s < len; s += spacing) out.push_back({p[k].n + dn * s / len, p[k].e + de * s / len});
        carry = len - (s - spacing);
    }
    const RoadVertex last = p.back();
    if (out.size() > 1 && std::fabs(out.back().n - last.n) + std::fabs(out.back().e - last.e) < 3.0f) out.back() = last;
    else out.push_back(last);
    return out;
}

}  // namespace

void WorldBuilder::addRoad(std::vector<RoadVertex> line, float width, uint8_t kind, int passes) {
    if (line.size() < 2) return;
    w.roads_.push_back({smoothLine(std::move(line), passes, 10.0f), width, kind});
}

void WorldBuilder::buildRoads() {
    std::vector<float> cost(kL * kL);
    std::vector<int32_t> from(kL * kL);
    std::vector<uint8_t> used(kL * kL, 0), blocked(kL * kL, 0);
    auto sampleOf = [&](int i) { return idx((i / kL) * kStep, (i % kL) * kStep); };
    const Airfield& a = t.af_;
    auto field = [&](double al, double ac) {  // airfield frame -> world
        return RoadVertex{static_cast<float>(al * a.axisN - ac * a.axisE), static_cast<float>(al * a.axisE + ac * a.axisN)};
    };
    for (int i = 0; i < kL * kL; ++i) {
        const double pn = north((i / kL) * kStep), pe = east((i % kL) * kStep);
        const double al = pn * a.axisN + pe * a.axisE, ac = -pn * a.axisE + pe * a.axisN;
        const size_t s = sampleOf(i);
        blocked[static_cast<size_t>(i)] = sea[s] || lakeId[s] || (std::fabs(al) < 470.0 && std::fabs(ac) < 140.0);
    }
    // Buildings are expensive to drive through.
    std::vector<float> extra(kL * kL, 0.0f);
    auto node = [&](double pn, double pe) {
        const int r = std::clamp(static_cast<int>((pn - kWorldN0) / kCell + 0.5), 0, kL - 1);
        const int c = std::clamp(static_cast<int>((pe - kWorldE0) / kCell + 0.5), 0, kL - 1);
        return r * kL + c;
    };
    for (const Building& b : w.buildings_) extra[static_cast<size_t>(node(b.n, b.e))] = 90.0f;

    auto route = [&](int src, int dst) {
        std::fill(cost.begin(), cost.end(), 1e30f);
        std::fill(from.begin(), from.end(), -1);
        using Item = std::pair<float, int32_t>;
        std::priority_queue<Item, std::vector<Item>, std::greater<Item>> open;
        auto heur = [&](int i) {
            const float dr = static_cast<float>(i / kL - dst / kL), dc = static_cast<float>(i % kL - dst % kL);
            return 0.7f * static_cast<float>(kCell) * std::sqrt(dr * dr + dc * dc);
        };
        cost[static_cast<size_t>(src)] = 0.0f;
        open.push({heur(src), src});
        while (!open.empty()) {
            const Item it = open.top();
            open.pop();
            const int i = it.second;
            if (i == dst) break;
            if (it.first > cost[static_cast<size_t>(i)] + heur(i) + 0.5f) continue;
            const int r = i / kL, c = i % kL;
            const float z = h[sampleOf(i)];
            for (int k = 0; k < 8; ++k) {
                const int rr = r + hydro::kDr[k], cc = c + hydro::kDc[k];
                if (rr < 0 || cc < 0 || rr >= kL || cc >= kL) continue;
                const int j = rr * kL + cc;
                const size_t s = sampleOf(j);
                if (blocked[static_cast<size_t>(j)] && j != dst) continue;
                const float len = static_cast<float>(kCell) * ((k & 1) ? 1.41421356f : 1.0f);
                const float grade = std::fabs(h[s] - z) / len;
                float step = len * (1.0f + 110.0f * grade * grade + 40.0f * std::max(grade - 0.11f, 0.0f));
                if (riverDist[s] <= 1) step += 320.0f;
                if (used[static_cast<size_t>(j)]) step *= 0.55f;  // join existing roads
                const float g = cost[static_cast<size_t>(i)] + step + extra[static_cast<size_t>(j)];
                if (g < cost[static_cast<size_t>(j)]) {
                    cost[static_cast<size_t>(j)] = g;
                    from[static_cast<size_t>(j)] = i;
                    open.push({g + heur(j), j});
                }
            }
        }
        std::vector<int> nodes;
        if (from[static_cast<size_t>(dst)] >= 0)
            for (int i = dst; i >= 0; i = from[static_cast<size_t>(i)]) nodes.push_back(i);
        std::reverse(nodes.begin(), nodes.end());
        return nodes;
    };

    // Village streets first (they exist already), then the access lane from the gate to the car park.
    for (const Road& s : streets) addRoad(s.v, s.width, s.kind, 1);
    const size_t firstLink = w.roads_.size();
    addRoad({field(0.0, -175.0), field(0.0, -110.0), field(0.0, -101.0), field(-18.0, -101.0)}, 4.0f, 0, 0);

    // Minimum spanning tree from the airfield gate.
    struct Point { double n, e; };
    const RoadVertex gate = field(0.0, -175.0);
    std::vector<Point> linked{{static_cast<double>(gate.n), static_cast<double>(gate.e)}}, open;
    for (const Village& v : w.villages_) open.push_back({v.n, v.e});
    while (!open.empty()) {
        size_t bo = 0, bl = 0;
        double best = 1e30;
        for (size_t i = 0; i < open.size(); ++i)
            for (size_t j = 0; j < linked.size(); ++j) {
                const double d = len2(open[i].n - linked[j].n, open[i].e - linked[j].e);
                if (d < best) { best = d; bo = i; bl = j; }
            }
        const std::vector<int> nodes = route(node(linked[bl].n, linked[bl].e), node(open[bo].n, open[bo].e));
        if (!nodes.empty()) {
            // Keep every second lattice node: the corner cutting then gives sweeping curves instead of zigzags.
            std::vector<RoadVertex> line{{static_cast<float>(linked[bl].n), static_cast<float>(linked[bl].e)}};
            for (size_t k = 2; k + 1 < nodes.size(); k += 2)
                line.push_back({static_cast<float>(north((nodes[k] / kL) * kStep)), static_cast<float>(east((nodes[k] % kL) * kStep))});
            line.push_back({static_cast<float>(open[bo].n), static_cast<float>(open[bo].e)});
            const bool toField = bl == 0;
            addRoad(std::move(line), toField ? 4.5f : 6.0f, toField ? 0 : 1, 3);
            for (const int i : nodes) used[static_cast<size_t>(i)] = 1;
        }
        linked.push_back(open[bo]);
        open.erase(open.begin() + static_cast<std::ptrdiff_t>(bo));
    }

    softenPadSurroundings();
    gradeRoads(firstLink);
    buildBridges();
    clearRoadsOfBuildings();
}

// Smooths each road's long profile (limited to 12 %) and blends the ground towards it.
void WorldBuilder::gradeRoads(size_t first) {
    std::vector<float> target(h.size(), 0.0f), weight(h.size(), 0.0f);
    for (size_t k = first; k < w.roads_.size(); ++k) {
        const std::vector<RoadVertex>& v = w.roads_[k].v;
        std::vector<float> z(v.size()), s(v.size());
        for (size_t i = 0; i < v.size(); ++i) z[i] = static_cast<float>(t.height(v[i].n, v[i].e));
        for (int pass = 0; pass < 3; ++pass) {
            for (size_t i = 0; i < v.size(); ++i) {
                float sum = 0.0f;
                for (int d = -4; d <= 4; ++d)
                    sum += z[static_cast<size_t>(std::clamp<std::ptrdiff_t>(static_cast<std::ptrdiff_t>(i) + d, 0,
                                                                            static_cast<std::ptrdiff_t>(v.size()) - 1))];
                s[i] = sum / 9.0f;
            }
            z.swap(s);
        }
        for (size_t i = 1; i < v.size(); ++i) z[i] = std::clamp(z[i], z[i - 1] - 1.2f, z[i - 1] + 1.2f);
        for (size_t i = 0; i < v.size(); ++i) {
            const int r0 = static_cast<int>((static_cast<double>(v[i].n) - kWorldN0) / kWorldDx);
            const int c0 = static_cast<int>((static_cast<double>(v[i].e) - kWorldE0) / kWorldDx);
            for (int r = std::max(r0 - 2, 0); r <= std::min(r0 + 3, n - 1); ++r)
                for (int c = std::max(c0 - 2, 0); c <= std::min(c0 + 3, n - 1); ++c) {
                    const float d = static_cast<float>(len2(north(r) - static_cast<double>(v[i].n), east(c) - static_cast<double>(v[i].e)));
                    const float k2 = static_cast<float>(1.0 - smoothstep(14.0, 46.0, static_cast<double>(d)));
                    const size_t j = idx(r, c);
                    if (k2 > weight[j]) {
                        weight[j] = k2;
                        target[j] = z[i];
                    }
                }
        }
    }
    for (int r = 0; r < n; ++r)
        for (int c = 0; c < n; ++c) {
            const size_t i = idx(r, c);
            if (weight[i] <= 0.0f || sea[i] || lakeId[i] || t.water_[i] > kDry || riverDist[i] <= 2) continue;
            if (padDistance(north(r), east(c)) <= 0.0) continue;
            const float d = std::clamp(target[i] - h[i], -6.0f, 6.0f);
            h[i] += 0.85f * weight[i] * d;
        }
    flattenPad(60.0);
}

void WorldBuilder::buildBridges() {
    SegmentGrid rivers(kWorldN0, kWorldE0, (n - 1) * kWorldDx);
    for (const River& r : w.rivers_)
        for (size_t i = 0; i + 1 < r.v.size(); ++i)
            rivers.add({r.v[i].n, r.v[i].e, r.v[i + 1].n, r.v[i + 1].e, 0.5f * r.v[i].width});
    std::vector<float> levels;  // water level per river segment, same order
    for (const River& r : w.rivers_)
        for (size_t i = 0; i + 1 < r.v.size(); ++i) levels.push_back(r.v[i].level);

    for (const Road& road : w.roads_)
        for (size_t i = 0; i + 1 < road.v.size(); ++i) {
            const RoadVertex p = road.v[i], q = road.v[i + 1];
            const float dn = q.n - p.n, de = q.e - p.e;
            rivers.near(0.5f * (p.n + q.n), 0.5f * (p.e + q.e), 12.0f, [&](int k) {
                const Segment& s = rivers[k];
                const float rn = s.n1 - s.n0, re = s.e1 - s.e0, den = dn * re - de * rn;
                if (std::fabs(den) < 1e-3f) return;
                const float u = ((s.n0 - p.n) * re - (s.e0 - p.e) * rn) / den;
                const float v = ((s.n0 - p.n) * de - (s.e0 - p.e) * dn) / den;
                if (u < 0.0f || u >= 1.0f || v < 0.0f || v >= 1.0f) return;
                const float cn = p.n + u * dn, ce = p.e + u * de;
                for (const Bridge& b : w.bridges_)
                    if (std::fabs(b.n - cn) + std::fabs(b.e - ce) < 45.0f) return;
                const float sine = std::fabs(den) / std::sqrt((dn * dn + de * de) * (rn * rn + re * re));
                const float length = std::min(2.0f * s.halfWidth / std::max(sine, 0.4f) + 14.0f, 90.0f);
                const double heading = wdet::atan2(static_cast<double>(de), static_cast<double>(dn));
                w.bridges_.push_back({cn, ce, static_cast<float>(heading), length, road.width + 1.5f,
                                      levels[static_cast<size_t>(k)] + 2.0f});
            });
        }
}

// Removes village houses standing on a road and re-packs the per-village ranges.
void WorldBuilder::clearRoadsOfBuildings() {
    SegmentGrid grid(kWorldN0, kWorldE0, (n - 1) * kWorldDx);
    for (const Road& r : w.roads_)
        for (size_t i = 0; i + 1 < r.v.size(); ++i)
            grid.add({r.v[i].n, r.v[i].e, r.v[i + 1].n, r.v[i + 1].e, 0.5f * r.width});
    std::vector<Building> kept;
    for (size_t k = 0; k < w.villages_.size(); ++k) {
        Village& v = w.villages_[k];
        const int32_t first = static_cast<int32_t>(kept.size());
        std::vector<Building> dropped;
        for (int32_t b = v.firstBuilding; b < v.firstBuilding + v.buildingCount; ++b) {
            const Building& bd = w.buildings_[static_cast<size_t>(b)];
            (grid.within(bd.n, bd.e, 0.45f * bd.width + 0.5f) ? dropped : kept).push_back(bd);
        }
        // A village never shrinks below a hamlet.
        for (size_t i = 0; i < dropped.size() && static_cast<int32_t>(kept.size()) - first < 12; ++i) kept.push_back(dropped[i]);
        v.firstBuilding = first;
        v.buildingCount = static_cast<int32_t>(kept.size()) - first;
    }
    for (const Building& b : w.buildings_)
        if (b.village == kNoVillage) kept.push_back(b);
    w.buildings_.swap(kept);
}

}  // namespace trike
