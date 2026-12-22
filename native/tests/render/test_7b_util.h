// Shared helpers for the render 7b tests: environment cloud list, a plain shaded ground plane (receives cloud and
// aircraft shadows through the exported seams), frame rendering with the off-screen cloud hook, image statistics.
#pragma once
#include <cstdio>
#include <string>
#include <vector>
#include "gl_fixture.h"
#include "render/clouds/cloud_renderer.h"
#include "render/clouds/cloud_shaders.h"
#include "render/renderer.h"
#include "sim/env/environment.h"
#include "world/terrain.h"

namespace trike::render::test7b {

struct Rgb { double r = 0, g = 0, b = 0; double lum() const { return 0.2126 * r + 0.7152 * g + 0.0722 * b; } };

inline Rgb meanRect(const std::vector<uint8_t>& px, int w, int h, int x0, int y0, int x1, int y1) {
    Rgb m;
    long n = 0;
    for (int y = std::max(0, y0); y < std::min(h, y1); ++y)
        for (int x = std::max(0, x0); x < std::min(w, x1); ++x) {
            const uint8_t* p = &px[(size_t(h - 1 - y) * size_t(w) + size_t(x)) * 4];
            m.r += p[0]; m.g += p[1]; m.b += p[2];
            ++n;
        }
    if (n == 0) return m;
    m.r /= 255.0 * double(n); m.g /= 255.0 * double(n); m.b /= 255.0 * double(n);
    return m;
}

inline std::string out(const char* name) { return std::string(test::outDir()) + "/" + name; }

// Environment with the default Allen (2006) mean case and a 10 K dew-point spread (LCL 1250 m AGL).
struct EnvClouds {
    FlatTerrain terrain{0.0};
    Environment env;
    explicit EnvClouds(uint64_t seed = 7, double windMs = 4.0) {
        EnvConfig c;
        c.seed = seed;
        c.windSpeed10m = windMs;
        c.windFromRad = 250.0 * kDeg;
        env.init(c, terrain);
    }
    clouds::CloudFieldInput field() const {
        clouds::CloudFieldInput f;
        f.clouds = env.clouds().data();
        f.count = env.clouds().size();
        f.baseMsl = env.cloudBase();
        f.periodM = 2.0 * env.config().thermalAreaHalfSize;
        f.windNed = env.meanWind({0, 0, -env.cloudBase()});
        f.present = env.hasCumulus();
        return f;
    }
};

// Large camera-relative ground quad at MSL 0; Lambert + sky irradiance + cloud shadow + optional extra shadow GLSL.
class GroundFeature final : public IRenderFeature {
public:
    clouds::CloudRenderer* clouds = nullptr;
    Vec3f albedo{0.16f, 0.20f, 0.10f};
    std::string extraGlsl;                       // must define float extraShadow(vec3 p)
    void (*bindExtra)(void* user, gl::Program& p) = nullptr;
    void* user = nullptr;
    const char* name() const override { return "test_ground"; }
    uint32_t passMask() const override { return 1u << uint32_t(Pass::Opaque); }
    bool init(Renderer&, std::string* log) override {
        static const char* vs = R"(
layout(location = 0) in vec2 aPos;
uniform vec3 uOffset;
uniform float uSize;
out vec3 vPos;
void main() {
    vPos = vec3(aPos.x * uSize, 0.0, aPos.y * uSize) + uOffset;
    gl_Position = finalizeClip(uViewProj * vec4(vPos, 1.0));
}
)";
        static const char* fsTail = R"(
uniform vec3 uAlbedo;
in vec3 vPos;
layout(location = 0) out vec4 oColor;
void main() {
    vec3 n = vec3(0.0, 1.0, 0.0);
    float mottled = 1.0;
    float sh = cloudShadow(vPos) * extraShadow(vPos);
    vec3 lit = uAlbedo * mottled / PI * (sunIlluminance() * max(uSunDir.y, 0.0) * sh + skyIrradiance(n));
    oColor = finalizeColor(applyAerialPerspective(lit, vPos), 1.0);
}
)";
        const std::string extra = extraGlsl.empty() ? std::string("float extraShadow(vec3 p) { return 1.0; }\n") : extraGlsl;
        const std::string fs = std::string(clouds::kCloudShadow) + extra + fsTail;
        if (!shaderlib::buildProgram(prog_, "test_ground", vs, fs.c_str(), "", log)) return false;
        prog_.bindBlock("CloudShadow", clouds::kShadowUboBinding);
        prog_.sampler("uCloudShadowMap", clouds::kUnitShadow);
        // 64x64 grid so vertex-interpolated log depth stays accurate near the camera.
        const int n = 64;
        std::vector<float> v;
        std::vector<uint16_t> idx;
        for (int j = 0; j <= n; ++j)
            for (int i = 0; i <= n; ++i) {
                const float a = float(i) / float(n) * 2.0f - 1.0f, b = float(j) / float(n) * 2.0f - 1.0f;
                v.push_back(a * a * a); v.push_back(b * b * b);
            }
        for (int j = 0; j < n; ++j)
            for (int i = 0; i < n; ++i) {
                const uint16_t k = uint16_t(j * (n + 1) + i);
                for (uint16_t q : {k, uint16_t(k + n + 1), uint16_t(k + 1), uint16_t(k + 1), uint16_t(k + n + 1), uint16_t(k + n + 2)})
                    idx.push_back(q);
            }
        count_ = int(idx.size());
        vao_.create();
        vbo_.create(GL_ARRAY_BUFFER, v.size() * 4, v.data());
        ibo_.create(GL_ELEMENT_ARRAY_BUFFER, idx.size() * 2, idx.data());
        vao_.attrib(0, vbo_, 2, GL_FLOAT, false, 8, 0);
        vao_.indices(ibo_);
        glBindVertexArray(0);
        return true;
    }
    void draw(const FrameContext& ctx) override {
        ctx.state.depth(true, true, ctx.renderer.sceneDepthFunc());
        ctx.state.blend(gl::Blend::Off);
        ctx.state.cull(gl::Cull::Off);
        ctx.state.useProgram(prog_.id());
        if (clouds) clouds->bindShadow(ctx.state);
        if (bindExtra) bindExtra(user, prog_);
        const Vec3& c = ctx.camera.positionNed();
        glUniform3f(prog_.loc("uOffset"), 0.0f, float(c.z), 0.0f);
        glUniform1f(prog_.loc("uSize"), 200000.0f);
        glUniform3f(prog_.loc("uAlbedo"), albedo.x, albedo.y, albedo.z);
        ctx.state.bindVertexArray(vao_.id());
        glDrawElements(GL_TRIANGLES, count_, GL_UNSIGNED_SHORT, nullptr);
        ctx.renderer.countDraw(count_ / 3);
    }

private:
    gl::Program prog_;
    gl::VertexArray vao_;
    gl::Buffer vbo_, ibo_;
    int count_ = 0;
};

inline QualitySettings fullScale(Quality q) {
    QualitySettings s = QualitySettings::preset(q);
    s.renderScale = 1.0f;
    s.maxRenderScale = 1.0f;
    return s;
}

}  // namespace trike::render::test7b
