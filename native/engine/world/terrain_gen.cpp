// Terrain stage: coarse stream-power erosion of the macro shape, upsampling with fine detail, airfield pad and the
// final flow routing.
#include <algorithm>
#include <cmath>

#include "world/builder.h"
#include "world/parallel.h"

namespace trike {
namespace {

using Clock = std::chrono::steady_clock;
double msSince(Clock::time_point t0) { return std::chrono::duration<double, std::milli>(Clock::now() - t0).count(); }

constexpr int kCoarse = (kWorldSize - 1) / 2 + 1;  // 40 m
constexpr int kErosionSteps = 14;

// Sea outlets: below-zero samples connected to the western edge.
std::vector<uint8_t> floodSea(const std::vector<float>& z, int size) {
    std::vector<uint8_t> sea(z.size(), 0);
    std::vector<int32_t> todo;
    auto visit = [&](int r, int c) {
        const size_t i = static_cast<size_t>(r * size + c);
        if (sea[i] || z[i] >= 0.0f) return;
        sea[i] = 1;
        todo.push_back(static_cast<int32_t>(i));
    };
    for (int r = 0; r < size; ++r) visit(r, 0);
    while (!todo.empty()) {
        const int i = todo.back();
        todo.pop_back();
        const int r = i / size, c = i % size;
        if (r > 0) visit(r - 1, c);
        if (r < size - 1) visit(r + 1, c);
        if (c > 0) visit(r, c - 1);
        if (c < size - 1) visit(r, c + 1);
    }
    return sea;
}

inline void catmull(float t, float w[4]) {
    const float t2 = t * t, t3 = t2 * t;
    w[0] = 0.5f * (-t3 + 2.0f * t2 - t);
    w[1] = 0.5f * (3.0f * t3 - 5.0f * t2 + 2.0f);
    w[2] = 0.5f * (-3.0f * t3 + 4.0f * t2 + t);
    w[3] = 0.5f * (t3 - t2);
}

}  // namespace

float WorldBuilder::slopeAt(int r, int c) const {
    const int r0 = std::max(r - 1, 0), r1 = std::min(r + 1, n - 1), c0 = std::max(c - 1, 0), c1 = std::min(c + 1, n - 1);
    const float dn = (h[idx(r1, c)] - h[idx(r0, c)]) / (static_cast<float>(r1 - r0) * static_cast<float>(kWorldDx));
    const float de = (h[idx(r, c1)] - h[idx(r, c0)]) / (static_cast<float>(c1 - c0) * static_cast<float>(kWorldDx));
    return std::sqrt(dn * dn + de * de);
}

double WorldBuilder::padDistance(double pn, double pe) const {
    const Airfield& a = t.af_;
    const double al = (pn - a.n) * a.axisN + (pe - a.e) * a.axisE, ac = -(pn - a.n) * a.axisE + (pe - a.e) * a.axisN;
    const double dx = std::max(std::fabs(al) - 430.0, 0.0), dy = std::max(std::fabs(ac) - 125.0, 0.0);
    return std::sqrt(dx * dx + dy * dy);
}

void WorldBuilder::flattenPad(double blend) {
    const double reach = 460.0 + blend;
    const float elev = static_cast<float>(t.af_.elevation);
    const int lo = static_cast<int>((-reach - kWorldN0) / kWorldDx), hi = static_cast<int>((reach - kWorldN0) / kWorldDx) + 1;
    const int clo = static_cast<int>((-reach - kWorldE0) / kWorldDx), chi = static_cast<int>((reach - kWorldE0) / kWorldDx) + 1;
    for (int r = std::max(lo, 0); r <= std::min(hi, n - 1); ++r)
        for (int c = std::max(clo, 0); c <= std::min(chi, n - 1); ++c) {
            const double d = padDistance(north(r), east(c));
            const float k = static_cast<float>(1.0 - smoothstep(0.0, blend, d));
            if (k >= 1.0f) h[idx(r, c)] = elev;
            else if (k > 0.0f) h[idx(r, c)] += k * (elev - h[idx(r, c)]);
        }
}

// Bounds the gradient within about 1 km of the pad. Runs after routing and leaves channels alone, so drainage and river
// beds are unaffected.
void WorldBuilder::softenPadSurroundings() {
    const float elev = static_cast<float>(t.af_.elevation);
    constexpr int kReach = 100;  // samples from the field centre
    const int rc = static_cast<int>(-kWorldN0 / kWorldDx), cc = static_cast<int>(-kWorldE0 / kWorldDx);
    for (int r = rc - kReach; r <= rc + kReach; ++r)
        for (int c = cc - kReach; c <= cc + kReach; ++c) {
            const size_t i = idx(r, c);
            const double d = padDistance(north(r), east(c));
            if (d <= 0.0 || d >= 1400.0 || riverDist[i] <= 3 || t.water_[i] > kDry) continue;
            const float rise = static_cast<float>(0.14 * d + smoothstep(1000.0, 1400.0, d) * 120.0);
            h[i] = std::clamp(h[i], elev - rise, elev + rise);
        }
}

void WorldBuilder::buildTerrain(GenStats& st) {
    auto t0 = Clock::now();
    // 1. Macro shape on the coarse grid.
    const hydro::Grid cg{kCoarse, kCoarse, 2.0 * kWorldDx};
    std::vector<float> z(cg.count()), mount(cg.count());
    parallelRows(threads, kCoarse, [&](int r) {
        for (int c = 0; c < kCoarse; ++c) {
            const size_t i = static_cast<size_t>(r * kCoarse + c);
            const double pn = kWorldN0 + r * cg.dx, pe = kWorldE0 + c * cg.dx;
            z[i] = static_cast<float>(macro.height(pn, pe));
            mount[i] = static_cast<float>(macro.mountain(pn, pe));
        }
    });
    st.msNoise += msSince(t0);

    // 2. Stream-power erosion with a little uplift under the mountains.
    t0 = Clock::now();
    const std::vector<uint8_t> coarseSea = floodSea(z, kCoarse);
    std::vector<float> maxSlope(cg.count()), erodibility(cg.count());
    for (size_t i = 0; i < z.size(); ++i) {
        // Spatially varying repose angle: a single limit would leave planar faces.
        const int r = static_cast<int>(i) / kCoarse, c = static_cast<int>(i) % kCoarse;
        const float rock = static_cast<float>(macro.detail.fbm(r * cg.dx / 420.0 + 13.0, c * cg.dx / 420.0, 3));
        maxSlope[i] = 0.36f + mount[i] * (0.36f + 0.28f * rock);
        // The home plateau resists incision so no ravine reaches the airfield.
        const double homeDist = len2(kWorldN0 + r * cg.dx, kWorldE0 + c * cg.dx);
        erodibility[i] = (0.42f + 0.9f * mount[i]) * static_cast<float>(0.25 + 0.75 * smoothstep(600.0, 1900.0, homeDist));
    }
    hydro::FlowGraph flow;
    std::vector<int32_t> scratch;
    for (int it = 0; it < kErosionSteps; ++it) {
        for (size_t i = 0; i < z.size(); ++i)
            if (!coarseSea[i]) z[i] += 7.0f * mount[i] * mount[i];
        hydro::priorityFloodFill(cg, z, coarseSea, 0.6f, seed + static_cast<uint64_t>(it));
        hydro::computeFlow(cg, z, coarseSea, flow, scratch, seed * 31 + static_cast<uint64_t>(it / 3));
        hydro::streamPowerStep(flow, z, coarseSea, 0.0035, &erodibility);
        if (it % 3 == 2 || it == kErosionSteps - 1) hydro::talusLimit(cg, z, coarseSea, maxSlope, 1);
    }
    st.msErosion = msSince(t0);

    // 3. Upsample to the full grid and add detail that grows with relief.
    t0 = Clock::now();
    h.assign(static_cast<size_t>(n) * static_cast<size_t>(n), 0.0f);
    parallelRows(threads, n, [&](int r) {
        float wr[4], wc[4];
        const int r0 = std::min(r / 2, kCoarse - 2);
        catmull(static_cast<float>(r - 2 * r0) * 0.5f, wr);
        for (int c = 0; c < n; ++c) {
            const int c0 = std::min(c / 2, kCoarse - 2);
            catmull(static_cast<float>(c - 2 * c0) * 0.5f, wc);
            float v = 0.0f;
            for (int a = 0; a < 4; ++a) {
                const int rr = std::clamp(r0 + a - 1, 0, kCoarse - 1);
                float row = 0.0f;
                for (int b = 0; b < 4; ++b)
                    row += wc[b] * z[static_cast<size_t>(rr * kCoarse + std::clamp(c0 + b - 1, 0, kCoarse - 1))];
                v += wr[a] * row;
            }
            const double pn = north(r), pe = east(c);
            const size_t ci = static_cast<size_t>(r0 * kCoarse + c0);
            const float sx = (z[ci + 1] - z[ci]) / static_cast<float>(cg.dx);
            const float sy = (z[ci + kCoarse] - z[ci]) / static_cast<float>(cg.dx);
            const double slope = std::min(0.6, static_cast<double>(std::sqrt(sx * sx + sy * sy)));
            const double massif = static_cast<double>(mount[ci]);
            // Gullies on steep ground, and broken relief on the high uplands that erosion leaves smooth.
            const double rough = std::max(smoothstep(0.1, 0.5, slope) * (0.35 + 0.65 * massif),
                                          0.8 * massif * smoothstep(900.0, 1400.0, static_cast<double>(v)));
            double d = 1.1 * macro.detail.fbm(pn / 170.0, pe / 170.0, 3);
            if (rough > 0.01) d += 30.0 * rough * (macro.detail.ridged(pe / 330.0, pn / 330.0, 4, 2.1, 0.5, 1.0, 1.8) - 0.9);
            d *= smoothstep(2.0, 14.0, std::fabs(static_cast<double>(v)));
            h[idx(r, c)] = v + static_cast<float>(d);
        }
    });
    st.msNoise += msSince(t0);

    // 4. Airfield pad, then routing on the full grid with one light carving step (gullies).
    t0 = Clock::now();
    t.af_.elevation = std::floor(static_cast<double>(h[sampleAt(0.0, 0.0)]) * 2.0 + 0.5) / 2.0;
    t.af_.elevation = std::max(t.af_.elevation, 12.0);
    flattenPad(650.0);
    digLakes(z, flow, kCoarse);
    sea = floodSea(h, n);
    const hydro::Grid fg{n, n, kWorldDx};
    lakeBed = h;
    hydro::priorityFloodFill(fg, h, sea, 0.5f, seed + 101);
    findLakes(lakeBed);
    hydro::computeFlow(fg, h, sea, flow, scratch, seed + 202);
    hydro::streamPowerStep(flow, h, sea, 0.0012);
    std::vector<float> fineSlope(fg.count(), 0.85f);
    hydro::talusLimit(fg, h, sea, fineSlope, 1);
    flattenPad(60.0);

    w.receivers_ = flow.rcv;
    w.areaKm2_.resize(fg.count());
    for (size_t i = 0; i < fg.count(); ++i) w.areaKm2_[i] = flow.area[i] * 1.0e-6f;
    peakBytes = fg.count() * (4 * 4 + 4 + 8 + 4) + cg.count() * 40;
    st.msHydro += msSince(t0);
}

}  // namespace trike
