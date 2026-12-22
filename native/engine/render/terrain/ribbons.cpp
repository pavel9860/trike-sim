// Roads and the runway as ribbons draped on the rendered (bilinear) terrain.
#include <algorithm>
#include <cmath>

#include "render/terrain/structures.h"

namespace trike::render {
namespace {

constexpr float kCellM = 2560.0f, kSpacing = 7.0f;

const char* const kVS = R"GLSL(
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec4 aData;  // across [m], along [m], half width [m], kind
uniform vec3 uOrigin;
out vec3 vPos;
out vec4 vData;
out float vVis;
void main() {
    vPos = aPos + uOrigin;
    vData = aData;
    vVis = sunVisibility(relToDomain(vPos));
    // Coarser terrain levels far away may rise above the drape: lift with distance.
    vPos.y += clamp((length(vPos) - 900.0) * 0.0022, 0.0, 12.0);
    gl_Position = finalizeClip(uViewProj * vec4(vPos, 1.0));
}
)GLSL";

const char* const kFS = R"GLSL(
uniform mediump sampler2DArray uDetail;
uniform vec4 uRunway;  // half length [m]
in vec3 vPos;
in vec4 vData;
in float vVis;
layout(location = 0) out vec4 oColor;
void main() {
    float x = vData.x, y = vData.y, hw = vData.z;
    int kind = int(vData.w + 0.5);
    vec2 uv = vec2(x, y);
    float n1 = texture(uNoise, uv / 17.0).r, n2 = texture(uNoise, uv / 3.1).g;
    float fx = fwidth(x), fy = fwidth(y);
    float dist = length(vPos);
    float ax = abs(x);
    vec3 col;
    float alpha;
    float edge = ax + (n1 - 0.5) * 1.5 + (n2 - 0.5) * 0.5;
    if (kind == 0) {
        // Dirt track: two compacted ruts, grass along the crown, ragged edges.
        float det = texture(uDetail, vec3(uv / 3.0, 2.0)).g * 2.0;
        col = vec3(0.30, 0.215, 0.125) * det * (0.8 + 0.4 * n1);
        float rut = 1.0 - smoothstep(0.25, 0.65, abs(ax - 0.85));
        col *= 0.85 + 0.35 * rut;
        float crown = (1.0 - smoothstep(0.1, 0.45, ax + (n2 - 0.5) * 0.6)) * smoothstep(0.35, 0.65, n1);
        col = mix(col, vec3(0.10, 0.12, 0.04) * det, crown * 0.8);
        alpha = 1.0 - smoothstep(hw - 0.7, hw + 0.4, edge);
    } else if (kind == 1) {
        float det = texture(uDetail, vec3(uv / 2.5, 7.0)).g * 2.0;
        col = vec3(0.055, 0.056, 0.06) * mix(det, 1.0, 0.4) * (0.85 + 0.3 * n1);
        float dash = step(fract(y / 9.0), 0.45) * (1.0 - smoothstep(0.07 - fx, 0.09 + fx, ax));
        float side = 1.0 - smoothstep(0.06, 0.08 + fx, abs(ax - (hw - 0.35)));
        col = mix(col, vec3(0.6, 0.58, 0.5), max(dash, side) * (1.0 - smoothstep(300.0, 1500.0, dist)));
        float shoulder = smoothstep(hw - 0.1, hw + 0.15, ax);
        col = mix(col, vec3(0.26, 0.21, 0.13) * det, shoulder);
        alpha = 1.0 - smoothstep(hw + 0.2, hw + 0.8, edge);
    } else if (kind == 2) {
        float det = texture(uDetail, vec3(uv / 2.0, 7.0)).g * 2.0;
        col = vec3(0.20, 0.175, 0.145) * det * (0.8 + 0.4 * n1);
        alpha = 1.0 - smoothstep(hw - 0.2, hw + 0.4, edge);
    } else if (kind == 3) {
        // Mown grass strip: alternating stripes, worn touchdown zones, painted threshold bars.
        float det = texture(uDetail, vec3(uv / 5.0, 0.0)).g * 2.0;
        float stripe = step(0.5, fract(x / 9.0 + 0.25));
        col = vec3(0.125, 0.165, 0.045) * mix(det, 1.0, smoothstep(150.0, 600.0, dist)) * (0.86 + 0.26 * stripe);
        col *= 0.82 + 0.36 * n1;
        float wear = (1.0 - smoothstep(1.0, 5.0, ax + (n1 - 0.5) * 5.0)) * smoothstep(0.35, 0.8, abs(y) / uRunway.x);
        col = mix(col, vec3(0.20, 0.175, 0.085) * det, wear * 0.3);
        float end = uRunway.x - abs(y);
        float bar = smoothstep(2.0 - fy, 2.0 + fy, end) * (1.0 - smoothstep(9.0 - fy, 9.0 + fy, end))
                  * step(fract(x / 3.6 + 0.5), 0.45) * step(ax, hw - 2.5);
        col = mix(col, vec3(0.62, 0.62, 0.58), bar);
        alpha = 1.0 - smoothstep(hw - 0.5, hw + 0.8, ax + (n2 - 0.5));
        alpha *= 1.0 - smoothstep(uRunway.x - 0.5, uRunway.x + 6.0, abs(y));
    } else {
        float det = texture(uDetail, vec3(uv / 3.0, 7.0)).g * 2.0;
        col = vec3(0.075, 0.075, 0.078) * mix(det, 1.0, 0.45) * (0.85 + 0.3 * n1);
        float end = uRunway.x - abs(y);
        float centre = step(fract(y / 30.0), 0.55) * (1.0 - smoothstep(0.25, 0.25 + fx + 0.05, ax)) * step(35.0, end);
        float side = 1.0 - smoothstep(0.35, 0.35 + fx + 0.05, abs(ax - (hw - 1.0)));
        float keys = step(6.0, end) * step(end, 30.0) * step(fract(x / 3.6), 0.5) * step(1.0, ax) * step(ax, hw - 2.5);
        float aim = step(85.0, end) * step(end, 115.0) * step(3.0, ax) * step(ax, 7.0);
        float rubber = (1.0 - smoothstep(2.0, 7.0, ax + n1 * 3.0)) * smoothstep(0.4, 0.8, abs(y) / uRunway.x);
        col *= 1.0 - 0.35 * rubber * n2;
        col = mix(col, vec3(0.6), max(max(centre, side), max(keys, aim)));
        alpha = 1.0 - smoothstep(hw - 0.1, hw + 0.15, ax);
    }
    // Thin ribbons dissolve gently far away instead of aliasing.
    alpha *= 1.0 - smoothstep(5000.0, 9000.0, dist);
    vec3 n = vec3(0.0, 1.0, 0.0);
    float ndl = max(uSunDir.y, 0.0);
    float sh = min(vVis, shadowFactor(vPos, n, ndl)) * sceneShadow(vPos);
    vec4 c = shadeSurface(col, vPos, n, ndl, sh, 1.0);
    oColor = vec4(c.rgb, alpha);
#ifdef FRAG_DEPTH
    gl_FragDepth = logDepthFragment(dot(vPos, uCamFwd.xyz));
#endif
}
)GLSL";

struct Vertex {
    float x, y, z, across, along, half, kind;
};

struct Ribbons {
    const TerrainData& d;
    const World& w;
    std::vector<Vertex> v;
    std::vector<std::vector<uint32_t>> cells;
    std::vector<land::Range> ranges;
    int side;

    Ribbons(const TerrainData& td, const World& world) : d(td), w(world) {
        side = int(float(d.domain().playCells) * float(d.domain().dx) / kCellM) + 1;
        cells.resize(size_t(side) * size_t(side));
        ranges.resize(cells.size());
    }
    size_t cellOf(double n, double e) const {
        const int i = std::clamp(int((e - d.domain().e0) / double(kCellM)), 0, side - 1);
        const int j = std::clamp(int((n - d.domain().n0) / double(kCellM)), 0, side - 1);
        return size_t(j * side + i);
    }
    // Height of the drape: terrain, a bridge deck over water, or the water itself where a road fords it.
    float drape(double n, double e) const {
        for (const Bridge& b : w.bridges()) {
            const double dn = n - double(b.n), de = e - double(b.e);
            const double al = dn * std::cos(double(b.heading)) + de * std::sin(double(b.heading));
            const double ac = -dn * std::sin(double(b.heading)) + de * std::cos(double(b.heading));
            if (std::fabs(al) < 0.5 * double(b.length) + 3.0 && std::fabs(ac) < double(b.width) + 2.0) return b.deckH;
        }
        return d.height(float(d.domain().uOf(e)), float(d.domain().vOf(n)));
    }
    uint32_t add(size_t cell, double n, double e, float lift, float across, float along, float half, float kind) {
        const float h = drape(n, e) + lift;
        v.push_back({float(e), h, float(-n), across, along, half, kind});
        ranges[cell].grow(e, double(h), -n);
        ranges[cell].grow(e, double(h) + 14.0, -n);
        return uint32_t(v.size() - 1);
    }
};

}  // namespace

bool RibbonFeature::build(const World& w, const TerrainData& d, const land::Shared* shared, std::string* log) {
    shared_ = shared;
    if (!shared->build(program_, "ribbons", kVS, kFS, "", log)) return false;

    Ribbons r(d, w);
    // Roads: resampled centreline, three vertices across.
    for (const Road& road : w.roads()) {
        if (road.v.size() < 2) continue;
        const float half = 0.5f * road.width, outer = half + 0.9f, kind = float(road.kind);
        std::vector<std::pair<double, double>> pts;
        for (size_t i = 0; i + 1 < road.v.size(); ++i) {
            const RoadVertex a = road.v[i], b = road.v[i + 1];
            const double len = std::hypot(double(b.n - a.n), double(b.e - a.e));
            const int steps = std::max(1, int(std::ceil(len / double(kSpacing))));
            for (int k = 0; k < steps; ++k) {
                const double t = double(k) / steps;
                pts.emplace_back(double(a.n) + double(b.n - a.n) * t, double(a.e) + double(b.e - a.e) * t);
            }
        }
        pts.emplace_back(double(road.v.back().n), double(road.v.back().e));
        float along = 0.0f;
        uint32_t prev[3] = {};
        // Streets above dirt roads where they overlap.
        const float lift = 0.14f + 0.02f * kind;
        for (size_t i = 0; i < pts.size(); ++i) {
            const auto &p = pts[i], &a = pts[i > 0 ? i - 1 : i], &b = pts[std::min(i + 1, pts.size() - 1)];
            double tn = b.first - a.first, te = b.second - a.second;
            const double len = std::hypot(tn, te) + 1e-6;
            tn /= len;
            te /= len;
            if (i > 0) along += float(std::hypot(p.first - a.first, p.second - a.second));
            const size_t cell = r.cellOf(p.first, p.second);
            uint32_t cur[3];
            for (int k = 0; k < 3; ++k) {
                const float x = float(k - 1) * outer;
                cur[k] = r.add(cell, p.first - te * double(x), p.second + tn * double(x), lift, x, along, half, kind);
            }
            if (i > 0) {
                std::vector<uint32_t>& idx = r.cells[cell];
                for (int k = 0; k < 2; ++k) idx.insert(idx.end(), {prev[k], prev[k + 1], cur[k], prev[k + 1], cur[k + 1], cur[k]});
                for (int k = 0; k < 3; ++k) {
                    const Vertex& q = r.v[prev[k]];
                    r.ranges[cell].grow(double(q.x), double(q.y), double(q.z));
                }
            }
            std::copy(cur, cur + 3, prev);
        }
    }
    // The runway: a fine grid over strip, shoulders and short overrun.
    const Airfield& af = w.airfield();
    runwayHalf_ = float(0.5 * af.length);
    {
        const float halfW = float(0.5 * af.width), halfL = float(0.5 * af.length);
        const float outerW = halfW + 1.5f, outerL = halfL + 7.0f;
        const int nx = 6, ny = int(2.0f * outerL / 10.0f) + 1;
        const size_t cell = r.cellOf(af.n, af.e);
        std::vector<uint32_t> ids;
        for (int j = 0; j <= ny; ++j)
            for (int i = 0; i <= nx; ++i) {
                const float x = -outerW + 2.0f * outerW * float(i) / float(nx), y = -outerL + 2.0f * outerL * float(j) / float(ny);
                ids.push_back(r.add(cell, af.n + af.axisN * double(y) - af.axisE * double(x),
                                    af.e + af.axisE * double(y) + af.axisN * double(x), 0.12f, x, y, halfW,
                                    af.paved ? 4.0f : 3.0f));
            }
        for (int j = 0; j < ny; ++j)
            for (int i = 0; i < nx; ++i) {
                const uint32_t a = ids[size_t(j * (nx + 1) + i)], b = ids[size_t(j * (nx + 1) + i + 1)],
                               c = ids[size_t((j + 1) * (nx + 1) + i)], e = ids[size_t((j + 1) * (nx + 1) + i + 1)];
                r.cells[cell].insert(r.cells[cell].end(), {a, b, c, b, e, c});
            }
    }
    std::vector<uint32_t> indices;
    for (size_t i = 0; i < r.cells.size(); ++i) {
        r.ranges[i].first = int(indices.size());
        r.ranges[i].count = r.ranges[i].core = int(r.cells[i].size());
        indices.insert(indices.end(), r.cells[i].begin(), r.cells[i].end());
    }
    ranges_ = r.ranges;
    vbo_.create(GL_ARRAY_BUFFER, r.v.size() * sizeof(Vertex), r.v.data());
    ibo_.create(GL_ELEMENT_ARRAY_BUFFER, indices.size() * 4, indices.data());
    vao_.create();
    vao_.attrib(0, vbo_, 3, GL_FLOAT, false, sizeof(Vertex), 0);
    vao_.attrib(1, vbo_, 4, GL_FLOAT, false, sizeof(Vertex), 12);
    vao_.indices(ibo_);
    glBindVertexArray(0);
    program_.sampler("uDetail", land::kUnitDetail);
    return gl::check("ribbons build");
}

void RibbonFeature::draw(const FrameContext& ctx) {
    gl::StateCache& s = ctx.state;
    s.depth(true, false, ctx.renderer.sceneDepthFunc());
    s.blend(gl::Blend::Alpha);
    s.cull(gl::Cull::Off);
    shared_->use(s, program_);
    const Vec3f o = ctx.camera.relative({0, 0, 0});
    glUniform3f(program_.loc("uOrigin"), o.x, o.y, o.z);
    glUniform4f(program_.loc("uRunway"), runwayHalf_, 0, 0, 0);
    s.bindVertexArray(vao_.id());
    glEnable(GL_POLYGON_OFFSET_FILL);
    const float sign = ctx.renderer.quality().depth == DepthMode::ReversedZ ? 1.0f : -1.0f;
    glPolygonOffset(sign * 1.0f, sign * 4.0f);
    land::drawRanges(ranges_, ctx.camera, 9000.0f, 9000.0f, [&](int first, int count) {
        glDrawElements(GL_TRIANGLES, count, GL_UNSIGNED_INT, reinterpret_cast<const void*>(size_t(first) * 4));
        ctx.renderer.countDraw(count / 3);
        ++draws_;
    });
    glDisable(GL_POLYGON_OFFSET_FILL);
}

}  // namespace trike::render
