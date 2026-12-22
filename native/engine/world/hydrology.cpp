#include "world/hydrology.h"

#include <algorithm>
#include <cmath>

namespace trike::hydro {
namespace {

inline uint32_t hashCell(uint64_t seed, uint32_t i) {
    uint64_t x = seed * 0x9e3779b97f4a7c15ULL + i;
    x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ULL;
    x = (x ^ (x >> 27)) * 0x94d049bb133111ebULL;
    return static_cast<uint32_t>(x ^ (x >> 31));
}
constexpr double kSqrt2 = 1.41421356237309504880;

}  // namespace

size_t priorityFloodFill(const Grid& g, std::vector<float>& z, const std::vector<uint8_t>& outlet, float jitter,
                         uint64_t seed) {
    const size_t n = g.count();
    if (n == 0) return 0;
    float lo = z[0], hi = z[0];
    for (float v : z) {
        lo = std::min(lo, v);
        hi = std::max(hi, v);
    }
    // Monotone bucket queue (intrusive lists). Order inside a bucket is irrelevant for correctness: every cell is
    // raised above the neighbour that discovered it.
    constexpr float kRes = 8.0f;  // buckets per metre
    const size_t nb = static_cast<size_t>((hi - lo) * kRes) + 2;
    std::vector<int32_t> head(nb, -1), next(n, -1);
    std::vector<uint8_t> closed(n, 0);
    std::vector<int32_t> pit;  // cells at or below the current level
    pit.reserve(1024);
    size_t cur = 0, raised = 0, pitPos = 0;
    auto bucketOf = [&](float v) { return std::min(static_cast<size_t>((v - lo) * kRes), nb - 1); };
    auto push = [&](int32_t i) {
        const size_t b = bucketOf(z[static_cast<size_t>(i)]);
        if (b <= cur) {
            pit.push_back(i);
        } else {
            next[static_cast<size_t>(i)] = head[b];
            head[b] = i;
        }
    };
    for (size_t i = 0; i < n; ++i)
        if (outlet[i]) {
            closed[i] = 1;
            const size_t b = bucketOf(z[i]);
            next[i] = head[b];
            head[b] = static_cast<int32_t>(i);
        }
    const int w = g.w, h = g.h;
    auto expand = [&](int32_t c) {
        const int r = c / w, col = c - r * w;
        const float zc = z[static_cast<size_t>(c)];
        for (int k = 0; k < 8; ++k) {
            const int rr = r + kDr[k], cc = col + kDc[k];
            if (rr < 0 || cc < 0 || rr >= h || cc >= w) continue;
            const int32_t j = rr * w + cc;
            const size_t sj = static_cast<size_t>(j);
            if (closed[sj]) continue;
            closed[sj] = 1;
            if (z[sj] <= zc) {
                const float u = static_cast<float>(hashCell(seed, static_cast<uint32_t>(j)) >> 24) / 256.0f;
                const float eps = 0.001f + 0.02f * jitter * u;
                z[sj] = zc + eps;
                ++raised;
            }
            push(j);
        }
    };
    for (; cur < nb; ++cur) {
        while (head[cur] >= 0 || pitPos < pit.size()) {
            int32_t c;
            if (pitPos < pit.size()) {
                c = pit[pitPos++];
            } else {
                c = head[cur];
                head[cur] = next[static_cast<size_t>(c)];
            }
            expand(c);
        }
        pit.clear();
        pitPos = 0;
    }
    return raised;
}

void computeFlow(const Grid& g, const std::vector<float>& z, const std::vector<uint8_t>& outlet, FlowGraph& f,
                 std::vector<int32_t>& scratch, uint64_t seed) {
    const size_t n = g.count();
    const int w = g.w, h = g.h;
    f.rcv.resize(n);
    f.dist.resize(n);
    f.area.assign(n, static_cast<float>(g.dx * g.dx));
    f.stack.clear();
    f.stack.reserve(n);
    const float orth = static_cast<float>(g.dx), diag = static_cast<float>(g.dx * kSqrt2);
    for (int r = 0; r < h; ++r)
        for (int c = 0; c < w; ++c) {
            const size_t i = static_cast<size_t>(r) * static_cast<size_t>(w) + static_cast<size_t>(c);
            int32_t best = static_cast<int32_t>(i);
            float bestScore = 0.0f, bestDist = orth;
            if (!outlet[i]) {
                uint32_t bits = hashCell(seed, static_cast<uint32_t>(i));
                for (int k = 0; k < 8; ++k) {
                    const int rr = r + kDr[k], cc = c + kDc[k];
                    bits = bits * 1664525u + 1013904223u;
                    if (rr < 0 || cc < 0 || rr >= h || cc >= w) continue;
                    const size_t j = static_cast<size_t>(rr) * static_cast<size_t>(w) + static_cast<size_t>(cc);
                    const float drop = z[i] - z[j];
                    if (drop <= 0.0f) continue;
                    const float d = (k & 1) ? diag : orth;
                    const float score = drop / d * (0.6f + static_cast<float>(bits >> 24) / 320.0f);
                    if (score > bestScore) {
                        bestScore = score;
                        best = static_cast<int32_t>(j);
                        bestDist = d;
                    }
                }
            }
            f.rcv[i] = best;
            f.dist[i] = bestDist;
        }
    // Donor lists (compressed), then a depth-first walk from every root.
    scratch.assign(2 * n + 1, 0);
    int32_t* start = scratch.data();      // n + 1 entries
    int32_t* donor = scratch.data() + n + 1;
    for (size_t i = 0; i < n; ++i)
        if (static_cast<size_t>(f.rcv[i]) != i) ++start[f.rcv[i]];
    for (size_t i = 1; i <= n; ++i) start[i] += start[i - 1];
    for (size_t i = n; i-- > 0;)
        if (static_cast<size_t>(f.rcv[i]) != i) donor[--start[f.rcv[i]]] = static_cast<int32_t>(i);
    std::vector<int32_t> todo;
    todo.reserve(4096);
    for (size_t i = 0; i < n; ++i) {
        if (static_cast<size_t>(f.rcv[i]) != i) continue;
        todo.push_back(static_cast<int32_t>(i));
        while (!todo.empty()) {
            const int32_t c = todo.back();
            todo.pop_back();
            f.stack.push_back(c);
            for (int32_t k = start[c]; k < start[c + 1]; ++k) todo.push_back(donor[k]);
        }
    }
    for (size_t k = f.stack.size(); k-- > 0;) {
        const size_t i = static_cast<size_t>(f.stack[k]), r = static_cast<size_t>(f.rcv[i]);
        if (r != i) f.area[r] += f.area[i];
    }
}

void steadyState(const FlowGraph& f, std::vector<float>& z, const std::vector<uint8_t>& outlet,
                 const std::vector<float>& ks, const std::vector<float>& smax, const std::vector<float>& slopeBias,
                 const std::vector<float>& step, double seaLevel) {
    for (const int32_t ci : f.stack) {
        const size_t i = static_cast<size_t>(ci), r = static_cast<size_t>(f.rcv[i]);
        if (r == i || outlet[i] || static_cast<double>(z[i]) < seaLevel) continue;
        const float s = std::min(ks[i] / std::sqrt(f.area[i]), smax[i]) + slopeBias[i];
        z[i] = z[r] + s * f.dist[i] + step[i];
    }
}

void streamPowerStep(const FlowGraph& f, std::vector<float>& z, const std::vector<uint8_t>& outlet, double kdt,
                     const std::vector<float>* scale) {
    for (const int32_t ci : f.stack) {
        const size_t i = static_cast<size_t>(ci), r = static_cast<size_t>(f.rcv[i]);
        if (r == i || outlet[i] || z[i] <= z[r]) continue;
        double F = kdt * static_cast<double>(std::sqrt(f.area[i])) / static_cast<double>(f.dist[i]);
        if (scale) F *= static_cast<double>((*scale)[i]);
        z[i] = static_cast<float>((static_cast<double>(z[i]) + F * static_cast<double>(z[r])) / (1.0 + F));
    }
}

void talusLimit(const Grid& g, std::vector<float>& z, const std::vector<uint8_t>& outlet,
                const std::vector<float>& maxSlope, int iterations) {
    // Two-pass chamfer sweeps (forward and backward raster order) propagate the limit across the whole grid.
    const int w = g.w, h = g.h;
    const float orth = static_cast<float>(g.dx), diag = static_cast<float>(g.dx * kSqrt2);
    auto relax = [&](int r, int c, int first) {
        const size_t i = static_cast<size_t>(r) * static_cast<size_t>(w) + static_cast<size_t>(c);
        if (outlet[i]) return;
        float v = z[i];
        for (int k = first; k < first + 4; ++k) {
            const int rr = r + kDr[k & 7], cc = c + kDc[k & 7];
            if (rr < 0 || cc < 0 || rr >= h || cc >= w) continue;
            const size_t j = static_cast<size_t>(rr) * static_cast<size_t>(w) + static_cast<size_t>(cc);
            v = std::min(v, z[j] + maxSlope[i] * ((k & 1) ? diag : orth));
        }
        z[i] = v;
    };
    for (int it = 0; it < iterations; ++it) {
        for (int r = 0; r < h; ++r)
            for (int c = 0; c < w; ++c) relax(r, c, 4);  // W, SW, S, SE: already visited
        for (int r = h - 1; r >= 0; --r)
            for (int c = w - 1; c >= 0; --c) relax(r, c, 0);
    }
}

}  // namespace trike::hydro
