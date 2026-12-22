#include "world/render_export.h"

#include <algorithm>
#include <cmath>

#include "world/parallel.h"

namespace trike {

size_t RenderExport::memoryBytes() const {
    size_t b = height16.size() * 2 + normalNE.size() + nodesPerSide.size() * sizeof(int) + outerHeights.size() * 4;
    for (const auto& l : minMax) b += l.size() * 4;
    return b;
}

RenderExport buildRenderExport(const World& w, int leafCells) {
    const Heightfield& t = w.terrain();
    const GridSpec& g = t.grid();
    const int n = g.size, threads = w.config().threads;
    RenderExport x;
    x.size = n;
    x.n0 = g.n0;
    x.e0 = g.e0;
    x.dx = g.dx;
    x.hMin = w.hMin();
    x.hScale = w.hScale();
    x.landcover = &t.landcover();
    x.tint = &t.tint();
    x.height16.resize(t.heights().size());
    x.normalNE.resize(2 * t.heights().size());
    parallelRows(threads, n, [&](int r) {
        for (int c = 0; c < n; ++c) {
            const size_t i = t.index(r, c);
            const float q = (t.heights()[i] - x.hMin) / x.hScale;
            x.height16[i] = static_cast<uint16_t>(std::clamp(q + 0.5f, 0.0f, 65535.0f));
            const int r0 = std::max(r - 1, 0), r1 = std::min(r + 1, n - 1);
            const int c0 = std::max(c - 1, 0), c1 = std::min(c + 1, n - 1);
            const float dn = (t.at(r1, c) - t.at(r0, c)) / (static_cast<float>(r1 - r0) * static_cast<float>(g.dx));
            const float de = (t.at(r, c1) - t.at(r, c0)) / (static_cast<float>(c1 - c0) * static_cast<float>(g.dx));
            const float k = 127.0f / std::sqrt(dn * dn + de * de + 1.0f);
            x.normalNE[2 * i] = static_cast<int8_t>(std::lround(-dn * k));
            x.normalNE[2 * i + 1] = static_cast<int8_t>(std::lround(-de * k));
        }
    });
    const int cells = n - 1;
    if (leafCells > 0 && cells % leafCells == 0) {
        x.leafCells = leafCells;
        int per = cells / leafCells;
        std::vector<float> level(2 * static_cast<size_t>(per) * static_cast<size_t>(per));
        for (int r = 0; r < per; ++r)
            for (int c = 0; c < per; ++c) {
                float lo = t.at(r * leafCells, c * leafCells), hi = lo;
                for (int i = 0; i <= leafCells; ++i)
                    for (int j = 0; j <= leafCells; ++j) {
                        const float v = t.at(r * leafCells + i, c * leafCells + j);
                        lo = std::min(lo, v);
                        hi = std::max(hi, v);
                    }
                level[2 * static_cast<size_t>(r * per + c)] = lo;
                level[2 * static_cast<size_t>(r * per + c) + 1] = hi;
            }
        for (;;) {
            x.nodesPerSide.push_back(per);
            x.minMax.push_back(level);
            if (per == 1) break;
            const int up = (per + 1) / 2;
            std::vector<float> nl(2 * static_cast<size_t>(up) * static_cast<size_t>(up));
            for (int r = 0; r < up; ++r)
                for (int c = 0; c < up; ++c) {
                    float lo = 1e30f, hi = -1e30f;
                    for (int i = 2 * r; i < std::min(2 * r + 2, per); ++i)
                        for (int j = 2 * c; j < std::min(2 * c + 2, per); ++j) {
                            lo = std::min(lo, level[2 * static_cast<size_t>(i * per + j)]);
                            hi = std::max(hi, level[2 * static_cast<size_t>(i * per + j) + 1]);
                        }
                    nl[2 * static_cast<size_t>(r * up + c)] = lo;
                    nl[2 * static_cast<size_t>(r * up + c) + 1] = hi;
                }
            level.swap(nl);
            per = up;
        }
    }
    x.outerHeights.resize(static_cast<size_t>(x.outerSize) * static_cast<size_t>(x.outerSize));
    const double stride = static_cast<double>(x.domainCells) / (x.outerSize - 1) * g.dx;
    parallelRows(threads, x.outerSize, [&](int r) {
        for (int c = 0; c < x.outerSize; ++c)
            x.outerHeights[static_cast<size_t>(r * x.outerSize + c)] = static_cast<float>(
                w.outerHeight(g.n0 - x.pad * g.dx + r * stride, g.e0 - x.pad * g.dx + c * stride));
    });
    return x;
}

}  // namespace trike
