#include "render/aircraft/prop_renderer.h"

#include <cmath>
#include <cstddef>
#include <cstring>
#include <string>

#include "render/aircraft/aircraft_shaders.h"
#include "render/aircraft/prop_meshes.h"
#include "render/clouds/cloud_renderer.h"

namespace trike::render::aircraft {
namespace {

constexpr int kUnitExtShadow = 9;

Mat4 place(const Camera& cam, const Vec3& pos, const Quat& q) {
    Mat4 m;
    const Vec3 axes[3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    for (int c = 0; c < 3; ++c) {
        const Vec3f a = nedToRender(q.rotate(axes[c]));
        m.at(0, c) = a.x;
        m.at(1, c) = a.y;
        m.at(2, c) = a.z;
    }
    const Vec3f t = cam.relative(pos);
    m.at(0, 3) = t.x;
    m.at(1, 3) = t.y;
    m.at(2, 3) = t.z;
    return m;
}

}  // namespace

void PropRenderer::create(Gpu& g, const Mesh& m, uint32_t indexCount) {
    g.indexCount = indexCount;
    g.vao.create();
    g.vbo.create(GL_ARRAY_BUFFER, m.v.size() * sizeof(Vertex), m.v.data());
    g.ibo.create(GL_ELEMENT_ARRAY_BUFFER, indexCount * sizeof(uint16_t), m.idx.data());
    g.inst.create(GL_ARRAY_BUFFER, sizeof g.data, nullptr, GL_STREAM_DRAW);
    const GLsizei stride = sizeof(Vertex);
    g.vao.attrib(0, g.vbo, 3, GL_FLOAT, false, stride, offsetof(Vertex, p));
    g.vao.attrib(1, g.vbo, 4, GL_SHORT, true, stride, offsetof(Vertex, n));
    g.vao.attrib(2, g.vbo, 2, GL_FLOAT, false, stride, offsetof(Vertex, uv));
    g.vao.attrib(3, g.vbo, 4, GL_UNSIGNED_BYTE, true, stride, offsetof(Vertex, col));
    g.vao.attrib(4, g.vbo, 4, GL_UNSIGNED_BYTE, true, stride, offsetof(Vertex, mat));
    for (GLuint c = 0; c < 4; ++c)
        g.vao.attrib(5 + c, g.inst, 4, GL_FLOAT, false, sizeof(Inst), offsetof(Inst, model) + c * 4 * sizeof(float), 1);
    g.vao.attrib(9, g.inst, 1, GL_FLOAT, false, sizeof(Inst), offsetof(Inst, variant), 1);
    g.vao.indices(g.ibo);
    glBindVertexArray(0);
}

bool PropRenderer::init(Renderer&, std::string* log) {
    const std::string fs = std::string(clouds::kCloudShadow) + shaders::kTrikeShadow + shaders::kCommonFS +
                           shaders::kSurfaceFS;
    if (!shaderlib::buildProgram(surface_, "airfield_props", shaders::kVS, fs.c_str(), "#define INSTANCED 1\n", log))
        return false;
    if (!shaderlib::buildProgram(shadow_, "airfield_props_shadow", shaders::kShadowVS, shaders::kShadowFS,
                                 "#define SHADOW_PASS 1\n#define INSTANCED 1\n", log))
        return false;
    surface_.bindBlock("CloudShadow", clouds::kShadowUboBinding);
    surface_.sampler("uCloudShadowMap", clouds::kUnitShadow);
    surface_.sampler("uShadowMap", kUnitExtShadow);
    const float zero[12] = {};
    noCloudUbo_.create(GL_UNIFORM_BUFFER, sizeof zero, zero);
    noCloudTex_.create2D(GL_RGBA8, 1, 1);
    noShadowTex_.create2D(GL_DEPTH_COMPONENT16, 1, 1);
    const uint16_t farDepth = 0xffff;
    noShadowTex_.upload2D(0, 0, 0, 1, 1, GL_DEPTH_COMPONENT, GL_UNSIGNED_SHORT, &farDepth);
    noShadowTex_.setFilter(GL_NEAREST, GL_NEAREST);
    noShadowTex_.setCompare(GL_LEQUAL);

    const TrikeDims d;
    for (int i = 0; i < 2; ++i) {
        const Mesh m = buildTrike(d, i + 1);
        uint32_t first = 0, count = 0;
        m.groupRange(Group::Prop, first, count);  // airframe without pilot, disc and windscreen
        create(gpu_[static_cast<size_t>(kTrikeNear + i)], m, first + count);
    }
    const Mesh plane = buildLightAircraft(), pole = buildWindsockPole(), sock = buildWindsock();
    create(gpu_[kAircraft], plane, static_cast<uint32_t>(plane.idx.size()));
    create(gpu_[kPole], pole, static_cast<uint32_t>(pole.idx.size()));
    create(gpu_[kSock], sock, static_cast<uint32_t>(sock.idx.size()));
    return true;
}

void PropRenderer::onContextLost() {
    for (Gpu& g : gpu_) {
        g.vao.reset();
        g.vbo.reset();
        g.ibo.reset();
        g.inst.reset();
    }
    surface_.reset();
    shadow_.reset();
    noCloudUbo_.reset();
    noCloudTex_.reset();
    noShadowTex_.reset();
}

void PropRenderer::setProps(const std::vector<Prop>& props) {
    props_.clear();
    for (const Prop& p : props)
        if (p.type == PropType::Windsock || p.type == PropType::ParkedTrike || p.type == PropType::ParkedAircraft)
            props_.push_back(p);
}

void PropRenderer::gather(const Camera& cam, const Frustum& frustum) {
    for (Gpu& g : gpu_) g.n = 0;
    lastVisible_ = 0;
    const TrikeDims d;
    const double windSpeed = std::hypot(wind_.x, wind_.y);
    const float full = static_cast<float>(windSpeed / 7.7 < 1.0 ? windSpeed / 7.7 : 1.0);  // fully out at 15 kt
    auto add = [&](Kind k, const Mat4& m, float variant) {
        Gpu& g = gpu_[static_cast<size_t>(k)];
        if (g.n >= kMaxInstances) return;
        Inst& i = g.data[g.n++];
        std::memcpy(i.model, m.m, sizeof i.model);
        i.variant = variant;
    };
    int index = 0;
    for (const Prop& p : props_) {
        ++index;
        const Vec3 ground{static_cast<double>(p.n), static_cast<double>(p.e), -static_cast<double>(p.baseH)};
        const Vec3f rel = cam.relative(ground);
        const float dist = length(rel);
        if (dist > kCullDistance || !frustum.sphereVisible(rel + Vec3f{0, 2.0f, 0}, 8.0f)) continue;
        ++lastVisible_;
        const double heading = static_cast<double>(p.heading);
        const Quat yaw = Quat::fromEuler(0.0, 0.0, heading);
        const float variant = static_cast<float>(p.variant % 3);
        if (p.type == PropType::ParkedTrike) {
            const Vec3 hang = ground - Vec3{0, 0, static_cast<double>(d.groundZ)};
            add(dist < kNearDistance ? kTrikeNear : kTrikeFar, place(cam, hang, yaw), variant);
        } else if (p.type == PropType::ParkedAircraft) {
            add(kAircraft, place(cam, ground, yaw), variant);
        } else {
            add(kPole, place(cam, ground, yaw), 0.0f);
            const double phase = time_ * 5.0 + index * 2.4, s = static_cast<double>(full);
            const double downwind = windSpeed > 0.1 ? std::atan2(wind_.y, wind_.x) : heading;
            const Quat q = Quat::fromEuler(0.0, -(1.0 - s) * 1.38 + 0.05 * s * std::sin(phase * 1.46),
                                           downwind + 0.09 * s * std::sin(phase));
            add(kSock, place(cam, ground - Vec3{0, 0, static_cast<double>(kWindsockHeight)}, q), 0.0f);
        }
    }
}

void PropRenderer::draw(const FrameContext& ctx) {
    if (props_.empty()) return;
    gather(ctx.camera, ctx.camera.frustum());
    if (lastVisible_ == 0) return;
    gl::StateCache& st = ctx.state;
    Renderer& r = ctx.renderer;
    st.depth(true, true, r.sceneDepthFunc());
    st.blend(gl::Blend::Off);
    st.cull(gl::Cull::Back);
    st.useProgram(surface_.id());
    if (clouds_) {
        clouds_->bindShadow(st);
    } else {
        glBindBufferBase(GL_UNIFORM_BUFFER, clouds::kShadowUboBinding, noCloudUbo_.id());
        st.bindTexture(clouds::kUnitShadow, GL_TEXTURE_2D, noCloudTex_.id());
    }
    st.bindTexture(kUnitExtShadow, GL_TEXTURE_2D, noShadowTex_.id());
    glUniform4f(surface_.loc("uParams"), 1.0f, 0.0f, 0.0f, 0.0f);
    glUniform4f(surface_.loc("uTsParams"), 0.0f, 1.0f, 1.0f, 0.0f);
    glUniform1f(surface_.loc("uAlpha"), 1.0f);
    for (Gpu& g : gpu_) {
        if (g.n == 0) continue;
        g.inst.update(0, g.n * sizeof(Inst), g.data.data(), true);
        st.bindVertexArray(g.vao.id());
        glDrawElementsInstanced(GL_TRIANGLES, static_cast<GLsizei>(g.indexCount), GL_UNSIGNED_SHORT, nullptr,
                                static_cast<GLsizei>(g.n));
        r.countDraw(static_cast<long long>(g.indexCount / 3) * static_cast<long long>(g.n));
    }
}

// Casts the instances visible to the camera in the previous scene pass (shadows are only noticeable near by).
void PropRenderer::drawShadow(const ShadowContext& ctx) {
    gl::StateCache& st = ctx.state;
    st.useProgram(shadow_.id());
    st.cull(gl::Cull::Off);
    glUniformMatrix4fv(shadow_.loc("uLightVP"), 1, GL_FALSE, ctx.lightViewProj.m);
    for (Gpu& g : gpu_) {
        if (g.n == 0) continue;
        bool near = false;
        for (size_t i = 0; i < g.n && !near; ++i) {
            const Vec3f at{g.data[i].model[12], g.data[i].model[13], g.data[i].model[14]};
            near = length(at - ctx.centre) < ctx.radius + 8.0f;
        }
        if (!near) continue;
        st.bindVertexArray(g.vao.id());
        glDrawElementsInstanced(GL_TRIANGLES, static_cast<GLsizei>(g.indexCount), GL_UNSIGNED_SHORT, nullptr,
                                static_cast<GLsizei>(g.n));
        ctx.renderer.countDraw(static_cast<long long>(g.indexCount / 3) * static_cast<long long>(g.n));
    }
}

}  // namespace trike::render::aircraft
