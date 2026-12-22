#include "render/terrain/cdlod.h"
#include "render/terrain/parallel_for.h"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace trike::render {

void TerrainData::build(const World& w, int leafCells, uint64_t seed) {
    const auto t0 = std::chrono::steady_clock::now();
    leaf_ = leafCells;
    seed_ = seed;
    x_ = buildRenderExport(w, leafCells);
    dom_.playCells = x_.size - 1;
    dom_.domainCells = x_.domainCells;
    dom_.pad = x_.pad;
    dom_.outerSize = x_.outerSize;
    dom_.n0 = x_.n0;
    dom_.e0 = x_.e0;
    dom_.dx = x_.dx;
    // The far heights are point samples of rugged analytic mountains every 320 m: low-pass them (binomial, twice) so
    // the distance does not look like crumpled foil. The border blend in height() keeps the play area continuous.
    {
        const int n = dom_.outerSize;
        std::vector<float> tmp(x_.outerHeights.size());
        std::vector<float>& h = x_.outerHeights;
        for (int pass = 0; pass < 2; ++pass) {
            for (int r = 0; r < n; ++r)
                for (int c = 0; c < n; ++c)
                    tmp[size_t(r * n + c)] = 0.25f * (h[size_t(r * n + std::max(c - 1, 0))] + 2.0f * h[size_t(r * n + c)] +
                                                      h[size_t(r * n + std::min(c + 1, n - 1))]);
            for (int r = 0; r < n; ++r)
                for (int c = 0; c < n; ++c) {
                    const float v = 0.25f * (tmp[size_t(std::max(r - 1, 0) * n + c)] + 2.0f * tmp[size_t(r * n + c)] +
                                             tmp[size_t(std::min(r + 1, n - 1) * n + c)]);
                    float& d = h[size_t(r * n + c)];
                    d = (d < 0.0f) == (v < 0.0f) ? v : d;  // keep the coastline where it is
                }
        }
    }
    // Pyramid over the whole domain. Leaves inside the play area come from the export; outer leaves from the far
    // heights (one far cell per leaf), merged with the play border so that the border blend stays inside.
    minMax_.clear();
    int per = dom_.domainCells / leaf_;
    std::vector<float> l0(2 * size_t(per) * size_t(per));
    const int padN = dom_.pad / leaf_, playN = dom_.playCells / leaf_;
    land::parallelFor(per, [&](int y) {
        for (int x = 0; x < per; ++x) {
            float lo = 1e30f, hi = -1e30f;
            const int px = x - padN, py = y - padN;
            const bool play = px >= 0 && py >= 0 && px < playN && py < playN && !x_.minMax.empty();
            if (play) {
                const size_t i = 2 * (size_t(py) * size_t(playN) + size_t(px));
                lo = x_.minMax[0][i];
                hi = x_.minMax[0][i + 1];
            } else {
                for (int j = 0; j <= 4; ++j)
                    for (int i = 0; i <= 4; ++i) {
                        const float h = height(float(x * leaf_) + float(i * leaf_) / 4.0f,
                                               float(y * leaf_) + float(j * leaf_) / 4.0f);
                        lo = std::min(lo, h);
                        hi = std::max(hi, h);
                    }
                if (px >= -3 && py >= -3 && px < playN + 3 && py < playN + 3 && !x_.minMax.empty()) {
                    const size_t i = 2 * (size_t(std::clamp(py, 0, playN - 1)) * size_t(playN) +
                                          size_t(std::clamp(px, 0, playN - 1)));
                    lo = std::min(lo, x_.minMax[0][i]);
                    hi = std::max(hi, x_.minMax[0][i + 1]);
                }
            }
            l0[2 * size_t(y * per + x)] = lo;
            l0[2 * size_t(y * per + x) + 1] = hi;
        }
    });
    minMax_.push_back(std::move(l0));
    while (per > 1) {
        const int up = per / 2;
        const std::vector<float>& c = minMax_.back();
        std::vector<float> nl(2 * size_t(up) * size_t(up));
        for (int y = 0; y < up; ++y)
            for (int x = 0; x < up; ++x) {
                float lo = 1e30f, hi = -1e30f;
                for (int j = 2 * y; j < 2 * y + 2; ++j)
                    for (int i = 2 * x; i < 2 * x + 2; ++i) {
                        lo = std::min(lo, c[2 * size_t(j * per + i)]);
                        hi = std::max(hi, c[2 * size_t(j * per + i) + 1]);
                    }
                nl[2 * size_t(y * up + x)] = lo;
                nl[2 * size_t(y * up + x) + 1] = hi;
            }
        minMax_.push_back(std::move(nl));
        per = up;
    }
    buildMs_ = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

// q = domain coordinates minus pad, inside [0, playCells].
float TerrainData::inner(float qx, float qy) const {
    const int ix = int(std::floor(qx)), iy = int(std::floor(qy));
    const float fx = qx - float(ix), fy = qy - float(iy);
    const int n = x_.size;
    const int ix1 = std::min(ix + 1, n - 1), iy1 = std::min(iy + 1, n - 1);
    const auto h = [&](int c, int r) { return x_.hMin + float(x_.height16[size_t(r) * size_t(n) + size_t(c)]) * x_.hScale; };
    return (h(ix, iy) * (1.0f - fx) + h(ix1, iy) * fx) * (1.0f - fy) +
           (h(ix, iy1) * (1.0f - fx) + h(ix1, iy1) * fx) * fy;
}

float TerrainData::outer(float u, float v) const {
    const float stride = dom_.outerStride(), top = float(dom_.outerSize - 1);
    const float ox = std::min(std::max(u / stride, 0.0f), top), oy = std::min(std::max(v / stride, 0.0f), top);
    const int ix = int(ox), iy = int(oy);
    const float fx = ox - float(ix), fy = oy - float(iy);
    const int n = dom_.outerSize;
    const int ix1 = std::min(ix + 1, n - 1), iy1 = std::min(iy + 1, n - 1);
    const auto h = [&](int c, int r) { return x_.outerHeights[size_t(r) * size_t(n) + size_t(c)]; };
    return (h(ix, iy) * (1.0f - fx) + h(ix1, iy) * fx) * (1.0f - fy) +
           (h(ix, iy1) * (1.0f - fx) + h(ix1, iy1) * fx) * fy;
}

float TerrainData::height(float u, float v) const {
    const float pad = float(dom_.pad), cells = float(dom_.playCells);
    const float qx = u - pad, qy = v - pad;
    if (qx >= 0.0f && qy >= 0.0f && qx <= cells && qy <= cells) return inner(qx, qy);
    float h = outer(u, v);
    // Within one far cell of the play area, carry the border difference outwards so there is no step.
    const float cx = std::min(std::max(qx, 0.0f), cells), cy = std::min(std::max(qy, 0.0f), cells);
    const float d = std::max(std::fabs(qx - cx), std::fabs(qy - cy)), band = 2.0f * dom_.outerStride();
    if (d < band) h += (inner(cx, cy) - outer(cx + pad, cy + pad)) * (1.0f - d / band);
    return h;
}

void CdlodTree::build(const TerrainData& d, const CdlodSettings& s) {
    data_ = &d;
    s_ = s;
    levels_ = std::min(d.levels(), int(kMaxLevels));
    const float dx = float(d.domain().dx);
    for (int k = 0; k < levels_; ++k) {
        const int per = d.domain().domainCells / (s.leafCells << k);
        const float side = float(s.leafCells << k) * dx;
        float m = 0.0f;
        for (int y = 0; y < per; ++y)
            for (int x = 0; x < per; ++x) {
                float lo, hi;
                d.nodeMinMax(k, x, y, &lo, &hi);
                m = std::max(m, std::sqrt(2.0f * side * side + (hi - lo) * (hi - lo)));
            }
        diag_[size_t(k)] = m;
    }
    if (s_.enforceRangeCondition)
        for (int k = 0; k + 1 < levels_; ++k)
            s_.lodRange0 = std::max(s_.lodRange0, 1.001f * diag_[size_t(k)] / ((1.0f - s_.morphRatio) * float(1 << k)));
    float prev = 0.0f;
    for (int k = 0; k < levels_; ++k) {
        range_[size_t(k)] = s_.lodRange0 * float(1 << k);
        end_[size_t(k)] = range_[size_t(k)] * 0.9999f;
        start_[size_t(k)] = range_[size_t(k)] - s_.morphRatio * (range_[size_t(k)] - prev);
        prev = range_[size_t(k)];
    }
}

// Squared distance from the camera to the node box; false when the box is outside the frustum.
bool CdlodTree::visit(const Ctx& c, int level, int x, int y, float* dist2) const {
    const float size = float(s_.leafCells << level);
    const float dx = float(data_->domain().dx);
    float lo, hi;
    data_->nodeMinMax(level, x, y, &lo, &hi);
    const float x0 = float(double(x) * double(size) - c.u) * dx, x1 = x0 + size * dx;
    const float z1 = -float(double(y) * double(size) - c.v) * dx, z0 = z1 - size * dx;
    const float y0 = lo - float(c.h), y1 = hi - float(c.h);
    const float ex = std::max({x0, -x1, 0.0f}), ey = std::max({y0, -y1, 0.0f}), ez = std::max({z0, -z1, 0.0f});
    *dist2 = ex * ex + ey * ey + ez * ez;
    return !c.fr || c.fr->aabbVisible({x0, y0, z0}, {x1, y1, z1});
}

bool CdlodTree::selectNode(const Ctx& c, int level, int x, int y, bool root) const {
    float d2;
    const bool visible = visit(c, level, x, y, &d2);
    const float r = range_[size_t(level)];
    if (!root && d2 > r * r) return false;  // the parent covers this quadrant
    if (!visible) return true;
    const float size = float(s_.leafCells << level);
    const float step = size / float(s_.gridDim);
    const auto add = [&](float u0, float v0, float sz, bool half) {
        CdlodSelection& o = *c.out;
        if (o.count >= CdlodSelection::kMax) {
            o.overflow = true;
            return;
        }
        o.nodes[size_t(o.count++)] = {u0, v0, sz, step, uint8_t(level), half};
    };
    const float fine = level > 0 ? range_[size_t(level - 1)] : 0.0f;
    if (level == 0 || d2 > fine * fine) {
        add(float(x) * size, float(y) * size, size, false);
        return true;
    }
    // Children nearest first.
    const int nx = c.u > double((float(x) + 0.5f) * size) ? 1 : 0, ny = c.v > double((float(y) + 0.5f) * size) ? 1 : 0;
    for (int k = 0; k < 4; ++k) {
        const int i = (k & 1) ? 1 - nx : nx, j = (k & 2) ? 1 - ny : ny;
        if (!selectNode(c, level - 1, 2 * x + i, 2 * y + j, false)) {
            float cd;
            if (visit(c, level - 1, 2 * x + i, 2 * y + j, &cd))
                add((float(x) + 0.5f * float(i)) * size, (float(y) + 0.5f * float(j)) * size, 0.5f * size, true);
        }
    }
    return true;
}

void CdlodTree::select(double camU, double camV, double camH, const Frustum* fr, CdlodSelection& out) const {
    out.count = 0;
    out.overflow = false;
    if (!data_ || levels_ == 0) return;
    const Ctx c{camU, camV, camH, fr, &out};
    const int top = levels_ - 1, per = data_->domain().domainCells / (s_.leafCells << top);
    for (int y = 0; y < per; ++y)
        for (int x = 0; x < per; ++x) selectNode(c, top, x, y, true);
}

void CdlodTree::vertex(const TerrainData& d, const CdlodNode& n, int i, int j, double camU, double camV, double camH,
                       float* u, float* v, float* h, float* morph) const {
    const float pu = n.u0 + float(i) * n.step, pv = n.v0 + float(j) * n.step;
    const float hf = d.height(pu, pv);
    const float dx = float(d.domain().dx);
    const float rx = float(double(pu) - camU) * dx, ry = float(double(hf) - camH), rz = float(double(pv) - camV) * dx;
    const float dist = std::sqrt(rx * rx + ry * ry + rz * rz);
    const size_t k = n.level;
    const float m = std::min(std::max((dist - start_[k]) / (end_[k] - start_[k]), 0.0f), 1.0f);
    const float qu = pu - float(i & 1) * n.step, qv = pv - float(j & 1) * n.step;
    const float hc = d.height(qu, qv);
    *u = pu * (1.0f - m) + qu * m;
    *v = pv * (1.0f - m) + qv * m;
    *h = hf * (1.0f - m) + hc * m;
    *morph = m;
}

}  // namespace trike::render
