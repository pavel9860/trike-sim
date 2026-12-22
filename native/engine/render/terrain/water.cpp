#include "render/terrain/water.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "render/terrain/textures.h"

namespace trike::render {
namespace {

constexpr int kSegments = 96, kRings = 56;
constexpr float kRing0 = 18.0f, kRingQ = 1.16f;
constexpr float kTileM = 2560.0f;
constexpr float kMaxSheet = 3.3f;  // carved beds are at most 3.2 m deep

const char* const kFS = R"GLSL(
uniform sampler2D uWaterNormal;
uniform vec4 uWaterParams;  // x = time [s], y = wave strength, z = wind east, w = wind north [m/s]
in vec3 vPos;
in vec2 vUv;
in vec2 vFlow;
in float vLevel;
in float vSide;   // -1..1 across a river, 0 elsewhere
in float vRapid;  // white water
in float vDepthScale;
layout(location = 0) out vec4 oColor;
const vec3 kAbsorb = vec3(0.26, 0.057, 0.012) + vec3(0.12);  // pure water (Pope & Fry 1997) + turbidity [low]
const vec3 kScatter = vec3(0.012, 0.035, 0.040);              // single-scattering colour [low]
void main() {
    vec2 wp = vUv * uHScale.z;
    float depth = vLevel - heightAt(vUv);
    // Break up the 20 m grid shoreline.
    depth += (texture(uNoise, wp / 137.0).r - 0.5) * 1.1 + (texture(uNoise, wp / 39.0).g - 0.5) * 0.45;
#ifdef SEGMENTS
    // Beyond the terrain mesh this grid is all there is below the horizon: paint the land side as hazy land.
    float cells = uDomain.w * uDomain.z;
    if (depth < 0.0 && (vUv.x < 0.0 || vUv.y < 0.0 || vUv.x > cells || vUv.y > cells)) {
        vec3 ground = mix(vec3(0.095, 0.110, 0.050), vec3(0.20, 0.165, 0.095), texture(uNoise, wp / 3100.0).r);
        vec3 lit = ground / PI * (sunIlluminance() * max(uSunDir.y, 0.0) +
                                  skyIrradiance(vec3(0.0, 1.0, 0.0)));
        // Fade into the horizon sky so this plain has no visible end.
        vec3 haze = skyRadiance(normalize(vec3(vPos.x, 0.012 * length(vPos.xz), vPos.z))) * uSunDir.w;
        float fade = 0.35 + 0.6 * smoothstep(30000.0, 70000.0, length(vPos));
        oColor = finalizeColor(mix(applyAerialPerspective(lit, vPos), haze, fade), 1.0);
#ifdef FRAG_DEPTH
        gl_FragDepth = logDepthFragment(dot(vPos, uCamFwd.xyz));
#endif
        return;
    }
#endif
    depth = max(depth, 0.0);
    // Where the ground falls away beside a river the sheet must fade, not end in a straight edge.
    depth *= 1.0 - smoothstep(0.62, 0.98, abs(vSide) + (texture(uNoise, wp / 23.0).b - 0.5) * 0.3);
    float t = uWaterParams.x;
    float dist = length(vPos);
    vec2 drift = vFlow * t + uWaterParams.zw * (0.4 * t);
    vec4 n1 = texture(uWaterNormal, (wp - drift) / 23.0);
    vec4 n2 = texture(uWaterNormal, (vec2(wp.y, -wp.x) - 0.7 * drift) / 8.3);
    vec4 n3 = texture(uWaterNormal, (wp - 2.3 * drift) / 190.0 + 0.5);
    vec4 gust = texture(uNoise, (wp - drift * 1.7) / 900.0);
    float calm = 0.45 + 1.1 * gust.r;  // wind lanes and slicks
    vec2 s = ((n1.rg * 2.0 - 1.0) * n1.a + (n2.rg * 2.0 - 1.0) * n2.a * 0.6) * uWaterParams.y * calm;
    s += (n3.rg * 2.0 - 1.0) * (0.25 * uWaterParams.y);
    #ifndef SEGMENTS
    s *= 0.45;  // rivers and lakes are sheltered
#endif
    s *= 1.0 / (1.0 + dist * 0.0006);
    vec3 n = normalize(vec3(-s.x, 1.0, s.y));
    vec3 v = vPos / max(dist, 1e-3) * -1.0;
    float ndv = max(dot(n, v), 0.04);
    float F = 0.02 + 0.98 * pow(1.0 - ndv, 5.0);
    vec3 r = reflect(-v, n);
    r.y = max(r.y, 0.015);
    vec3 sky = skyRadiance(normalize(r)) * uSunDir.w;
    vec3 L = uSunDir.xyz;
    vec3 h = normalize(v + L);
    float ndh = max(dot(n, h), 0.0), ndl = max(dot(n, L), 0.0);
    // Rougher with distance: unresolved waves spread the sun glitter.
    float a2 = mix(0.004, 0.03, clamp(dist / 4000.0, 0.0, 1.0));
    float dd = ndh * ndh * (a2 - 1.0) + 1.0;
    float D = a2 / (PI * dd * dd);
    float Fs = 0.02 + 0.98 * pow(1.0 - max(dot(h, v), 0.0), 5.0);
    float shadow = sunVisibility(vUv) * sceneShadow(vPos);
    vec3 sunI = sunIlluminance() * shadow;
    vec3 spec = sunI * (D * Fs * ndl / (4.0 * ndv * max(ndl, 1e-3) + 1e-3));
    #ifdef SEGMENTS
    vec3 T = exp(-kAbsorb * (2.0 * depth));
#else
    vec3 T = exp(-kAbsorb * (7.0 * depth));  // silt makes inland water opaque within a metre or two
#endif
    vec3 up = kScatter * (sunI * max(L.y, 0.0) + skyIrradiance(vec3(0.0, 1.0, 0.0))) * (vec3(1.0) - T);
    float k = (1.0 - F) * dot(T, vec3(0.333));
    vec3 col = F * sky + min(spec, vec3(6.0)) + (1.0 - F) * up;
    float shore = smoothstep(0.0, 0.3, depth);
    float foam = (1.0 - smoothstep(0.1, 0.9, depth)) * smoothstep(0.52, 0.75, n1.b * 0.6 + n2.b * 0.4 + 0.15 * sin(t * 0.8 + depth * 6.0));
    #ifdef SEGMENTS
    foam *= shore * (1.0 - smoothstep(400.0, 2500.0, dist));
#else
    foam = 0.0;
#endif
    col = mix(col, vec3(0.8) / PI * (sunI * max(L.y, 0.0) + skyIrradiance(vec3(0.0, 1.0, 0.0))), foam);
#ifndef SEGMENTS
    if (vRapid > 0.0) {
        float churn = texture(uNoise, (wp - drift * 3.0) / 11.0).g * 0.65 + n2.b * 0.35;
        foam = vRapid * smoothstep(0.38, 0.72, churn);
        col = mix(col * 0.6, vec3(0.38) / PI * (sunI * max(L.y, 0.0) + skyIrradiance(vec3(0.0, 1.0, 0.0))), foam);
    }
#endif
    k = mix(k, 0.0, foam);
    col *= shore;
    k = mix(1.0, k, shore);
    vec4 ap = aerialPerspective(vPos);
    vec3 outc = col * ap.a + (1.0 - k) * ap.rgb * uSunDir.w;
    oColor = finalizeColor(outc, 1.0 - k);
#ifdef FRAG_DEPTH
    gl_FragDepth = logDepthFragment(dot(vPos, uCamFwd.xyz) * vDepthScale);
#endif
}
)GLSL";

const char* const kInlandVS = R"GLSL(
layout(location = 0) in vec3 aPos;   // domain u, v, water level [m]
layout(location = 1) in vec4 aFlow;  // surface drift [m/s] (east, north), side, rapid
out vec3 vPos;
out vec2 vUv;
out vec2 vFlow;
out float vLevel;
out float vSide;
out float vRapid;
out float vDepthScale;
void main() {
    vec3 p = domainToRel(aPos.xy, aPos.z);
    vPos = p;
    vUv = aPos.xy;
    vFlow = aFlow.xy;
    vSide = aFlow.z;
    vRapid = aFlow.w;
    vLevel = aPos.z;
    // Coarse distant terrain cuts into narrow channels. Moving a vertex along its view ray changes only its depth, so
    // the water stays where it is on screen and merely wins against the banks. Mirrors waterDepthLift().
    float d = length(p);
    float lift = 6.0 * smoothstep(700.0, 1400.0, d) + 8.0 * smoothstep(2000.0, 3000.0, d) + 20.0 * smoothstep(5000.0, 6500.0, d);
    vDepthScale = 1.0 - min(lift / max(-p.y, 60.0), 0.2);
    gl_Position = finalizeClip(uViewProj * vec4(p * vDepthScale, 1.0));
}
)GLSL";

const char* const kOceanVS = R"GLSL(
layout(location = 0) in vec2 aPolar;  // segment, ring
out vec3 vPos;
out vec2 vUv;
out vec2 vFlow;
out float vLevel;
out float vSide;
out float vRapid;
out float vDepthScale;
void main() {
    float a = aPolar.x * (2.0 * PI / float(SEGMENTS));
    float r = RING0 * (pow(RINGQ, aPolar.y) - 1.0) / (RINGQ - 1.0);
    vec3 p = vec3(r * cos(a), -uCamH, r * sin(a));
    vPos = p;
    vUv = relToDomain(p);
    vFlow = vec2(0.0);
    vSide = 0.0;
    vRapid = 0.0;
    vDepthScale = 1.0;
    vLevel = 0.0;
    gl_Position = finalizeClip(uViewProj * vec4(p, 1.0));
}
)GLSL";

}  // namespace

float waterDepthLift(float distance) {
    const auto step = [](float a, float b, float x) {
        const float t = std::clamp((x - a) / (b - a), 0.0f, 1.0f);
        return t * t * (3.0f - 2.0f * t);
    };
    return 6.0f * step(700.0f, 1400.0f, distance) + 8.0f * step(2000.0f, 3000.0f, distance) + 20.0f * step(5000.0f, 6500.0f, distance);
}

InlandMesh buildInlandMesh(const World& w, const TerrainData& d) {
    const TerrainDomain& dom = d.domain();
    InlandMesh m;
    const int tilesSide = int(float(dom.playCells) * float(dom.dx) / kTileM) + 1;
    std::vector<std::vector<uint32_t>> tileIdx(size_t(tilesSide) * size_t(tilesSide));
    m.ranges.assign(tileIdx.size(), {});
    const auto tileOf = [&](double n, double e) {
        const int i = std::clamp(int((e - dom.e0) / double(kTileM)), 0, tilesSide - 1);
        const int j = std::clamp(int((n - dom.n0) / double(kTileM)), 0, tilesSide - 1);
        return size_t(j * tilesSide + i);
    };
    const auto addVertex = [&](size_t tile, double n, double e, const InlandVertex& v) {
        m.verts.push_back(v);
        m.verts.back().u = float(dom.uOf(e));
        m.verts.back().v = float(dom.vOf(n));
        m.ranges[tile].grow(e, double(v.level), -n);
        m.ranges[tile].grow(e, double(v.level) + 40.0, -n);
        return uint32_t(m.verts.size() - 1);
    };

    const Heightfield& hf = w.terrain();
    const GridSpec& g = hf.grid();
    std::vector<uint8_t> sheet(size_t(g.size) * size_t(g.size), 0);  // cells covered by a lake sheet
    for (const Lake& lake : w.lakes()) {
        const double reach = 2.0 * double(lake.radius) + 2.0 * g.dx;
        const int r0 = std::max(int((double(lake.n) - reach - g.n0) / g.dx), 0),
                  r1 = std::min(int((double(lake.n) + reach - g.n0) / g.dx), g.size - 2);
        const int c0 = std::max(int((double(lake.e) - reach - g.e0) / g.dx), 0),
                  c1 = std::min(int((double(lake.e) + reach - g.e0) / g.dx), g.size - 2);
        const auto wet = [&](int r, int c) {
            return r >= 0 && c >= 0 && r < g.size && c < g.size && std::fabs(hf.water()[hf.index(r, c)] - lake.level) < 0.1f;
        };
        for (int r = r0; r <= r1; ++r)
            for (int c = c0; c <= c1; ++c) {
                // Cells touching the lake's wet samples or their neighbours (the shader fades the shore); never over
                // ground well below the surface, which would be a slab of water in mid air.
                bool near = false, drop = false;
                for (int j = -1; j <= 2; ++j)
                    for (int i = -1; i <= 2; ++i) near = near || wet(r + j, c + i);
                for (int k = 0; k < 4; ++k) {
                    const size_t i = hf.index(r + (k >> 1), c + (k & 1));
                    drop = drop || (hf.heights()[i] < lake.level - 1.5f && !wet(r + (k >> 1), c + (k & 1)));
                }
                if (!near || drop) continue;
                sheet[hf.index(r, c)] = 1;
                const size_t tile = tileOf(g.n0 + r * g.dx, g.e0 + c * g.dx);
                uint32_t q4[4];
                for (int k = 0; k < 4; ++k)
                    q4[k] = addVertex(tile, g.n0 + (r + (k >> 1)) * g.dx, g.e0 + (c + (k & 1)) * g.dx,
                                      {0.0f, 0.0f, lake.level, 0.0f, 0.0f, 0.0f, 0.0f});
                std::vector<uint32_t>& t = tileIdx[tile];
                t.insert(t.end(), {q4[0], q4[1], q4[2], q4[1], q4[3], q4[2]});
            }
    }

    // River segments inside a lake sheet are not drawn twice (two blended layers would show as patches).
    const auto inLake = [&](const RiverVertex& v) {
        const int r = std::clamp(int((double(v.n) - g.n0) / g.dx), 0, g.size - 2);
        const int c = std::clamp(int((double(v.e) - g.e0) / g.dx), 0, g.size - 2);
        return sheet[hf.index(r, c)] != 0;
    };

    std::vector<float> level, rapid;
    std::vector<uint8_t> flooded;
    for (const River& river : w.rivers()) {
        const size_t count = river.v.size();
        level.assign(count, 0.0f);
        rapid.assign(count, 0.0f);
        flooded.assign(count, 0);
        // A level sheet would float far above the ground on cascades: lower it onto the carved bed there.
        for (size_t i = 0; i < count; ++i) {
            const RiverVertex& p = river.v[i];
            flooded[i] = inLake(p);
            level[i] = p.level;
            if (!flooded[i] && p.level > 0.5f) {
                const float bed = d.height(float(dom.uOf(p.e)), float(dom.vOf(p.n)));
                level[i] = std::min(p.level, bed + kMaxSheet);
            }
        }
        for (size_t i = 0; i + 1 < count; ++i) {
            const RiverVertex &a = river.v[i], &b = river.v[i + 1];
            const float slope = std::fabs(level[i] - level[i + 1]) / (std::hypot(b.n - a.n, b.e - a.e) + 0.1f);
            const float t = std::clamp((slope - 0.06f) / 0.14f, 0.0f, 1.0f);
            rapid[i] = std::max(rapid[i], t);
            rapid[i + 1] = std::max(rapid[i + 1], t);
        }
        std::vector<uint8_t> kind(count > 0 ? count - 1 : 0, 1);
        for (size_t i = 0; i + 1 < count; ++i) {
            const RiverVertex &a = river.v[i], &b = river.v[i + 1];
            if (b.level < 0.05f && a.level < 0.05f) {  // the sea covers the estuary
                kind[i] = 3;
                continue;
            }
            if (flooded[i] && flooded[i + 1]) {
                kind[i] = 2;
                continue;
            }
            const size_t tile = tileOf(a.n, a.e);
            uint32_t q4[4];
            for (int end = 0; end < 2; ++end) {
                const size_t k = i + size_t(end);
                const RiverVertex& p = river.v[k];
                const RiverVertex &prev = river.v[k > 0 ? k - 1 : k], &next = river.v[std::min(k + 1, count - 1)];
                float tn = next.n - prev.n, te = next.e - prev.e;
                const float len = std::sqrt(tn * tn + te * te) + 1e-4f;
                tn /= len;
                te /= len;
                const float wide = std::max(0.5f * p.width, 14.0f) + 8.0f, narrow = std::max(0.4f * p.width, 2.5f) + 2.5f;
                const float half = wide + (narrow - wide) * rapid[k];
                const float speed = 0.8f + 2.5f * rapid[k];
                InlandVertex v{0.0f, 0.0f, level[k], te * speed, tn * speed, 1.0f, rapid[k]};
                // Right of the flow (N, E): (-te, tn).
                q4[2 * end] = addVertex(tile, p.n + te * half, p.e - tn * half, v);
                v.side = -1.0f;
                q4[2 * end + 1] = addVertex(tile, p.n - te * half, p.e + tn * half, v);
            }
            std::vector<uint32_t>& t = tileIdx[tile];
            t.insert(t.end(), {q4[0], q4[1], q4[2], q4[1], q4[3], q4[2]});
        }
        m.segments.push_back(std::move(kind));
        m.levels.push_back(level);
    }
    for (size_t i = 0; i < tileIdx.size(); ++i) {
        m.ranges[i].first = int(m.indices.size());
        m.ranges[i].count = m.ranges[i].core = int(tileIdx[i].size());
        m.indices.insert(m.indices.end(), tileIdx[i].begin(), tileIdx[i].end());
    }
    return m;
}

bool WaterFeature::build(const World& w, const TerrainData& d, const SceneQuality& q, const land::Shared* shared,
                         std::string* log) {
    shared_ = shared;
    char defs[128];
    std::snprintf(defs, sizeof defs, "#define SEGMENTS %d\n#define RING0 %.3f\n#define RINGQ %.4f\n", kSegments,
                  double(kRing0), double(kRingQ));
    if (!shared->build(ocean_, "water_ocean", kOceanVS, kFS, defs, log)) return false;
    if (!shared->build(inland_, "water_inland", kInlandVS, kFS, "", log)) return false;
    ocean_.sampler("uWaterNormal", land::kUnitDetail);
    inland_.sampler("uWaterNormal", land::kUnitDetail);
    if (!land::buildWaterNormal(normal_, d.seed() + 3)) return false;
    if (q.anisotropy > 1.0f) normal_.setAnisotropy(q.anisotropy);

    {
        std::vector<float> v;
        std::vector<uint16_t> idx;
        for (int ring = 0; ring <= kRings; ++ring)
            for (int s = 0; s <= kSegments; ++s) {
                v.push_back(float(s % kSegments));
                v.push_back(float(ring));
            }
        for (int ring = 0; ring < kRings; ++ring)
            for (int s = 0; s < kSegments; ++s) {
                const uint16_t a = uint16_t(ring * (kSegments + 1) + s), b = uint16_t(a + 1),
                               c = uint16_t(a + kSegments + 1), e = uint16_t(c + 1);
                const uint16_t t[6] = {a, b, c, b, e, c};
                idx.insert(idx.end(), t, t + 6);
            }
        oceanIndices_ = int(idx.size());
        oceanVbo_.create(GL_ARRAY_BUFFER, v.size() * 4, v.data());
        oceanIbo_.create(GL_ELEMENT_ARRAY_BUFFER, idx.size() * 2, idx.data());
        oceanVao_.create();
        oceanVao_.attrib(0, oceanVbo_, 2, GL_FLOAT, false, 8, 0);
        oceanVao_.indices(oceanIbo_);
    }

    // Inland water: triangles grouped by map tile.
    const InlandMesh mesh = buildInlandMesh(w, d);
    ranges_ = mesh.ranges;
    const std::vector<InlandVertex>& verts = mesh.verts;
    const std::vector<uint32_t>& indices = mesh.indices;
    if (!indices.empty()) {
        inlandVbo_.create(GL_ARRAY_BUFFER, verts.size() * sizeof(InlandVertex), verts.data());
        inlandIbo_.create(GL_ELEMENT_ARRAY_BUFFER, indices.size() * 4, indices.data());
        inlandVao_.create();
        inlandVao_.attrib(0, inlandVbo_, 3, GL_FLOAT, false, sizeof(InlandVertex), 0);
        inlandVao_.attrib(1, inlandVbo_, 4, GL_FLOAT, false, sizeof(InlandVertex), 12);
        inlandVao_.indices(inlandIbo_);
    }
    glBindVertexArray(0);
    return gl::check("water build");
}

void WaterFeature::draw(const FrameContext& ctx) {
    gl::StateCache& s = ctx.state;
    s.depth(true, false, ctx.renderer.sceneDepthFunc());
    s.blend(gl::Blend::Premultiplied);
    s.cull(gl::Cull::Off);
    const float wind = std::sqrt(windE_ * windE_ + windN_ * windN_);
    const auto uniforms = [&](gl::Program& p) {
        shared_->use(s, p);
        s.bindTexture(land::kUnitDetail, GL_TEXTURE_2D, normal_.id());
        glUniform4f(p.loc("uWaterParams"), ctx.params.timeSec, std::min(0.25f + 0.09f * wind, 1.2f), windE_, windN_);
    };
    const auto count = [&](int indices) {
        ctx.renderer.countDraw(indices / 3);
        stats_.triangles += indices / 3;
        ++draws_;
    };
    if (inlandVao_.id()) {
        uniforms(inland_);
        s.bindVertexArray(inlandVao_.id());
        land::drawRanges(ranges_, ctx.camera, 14000.0f, 14000.0f, [&](int first, int n) {
            glDrawElements(GL_TRIANGLES, n, GL_UNSIGNED_INT, reinterpret_cast<const void*>(size_t(first) * 4));
            count(n);
        });
    }
    // The sea lies west of the coast only; skip it when it cannot be on screen (looking steeply up).
    if (ctx.camera.forward().y < 0.9f) {
        uniforms(ocean_);
        s.bindVertexArray(oceanVao_.id());
        glDrawElements(GL_TRIANGLES, oceanIndices_, GL_UNSIGNED_SHORT, nullptr);
        count(oceanIndices_);
    }
}

}  // namespace trike::render
