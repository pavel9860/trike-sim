#include "render/aircraft/aircraft_renderer.h"

#include <cmath>
#include <cstddef>
#include <cstring>
#include <string>

#include "render/aircraft/aircraft_shaders.h"
#include "render/clouds/cloud_renderer.h"

namespace trike::render::aircraft {
namespace {

constexpr int kUnitExtShadow = 9;
const Vec3f kSteerPivot{1.23f, 0.0f, 1.82f};

// Propeller rpm range over which the blades fade into the disc. Three blades alias at 60 frames/s above 600 rpm.
float blurOf(float rpm) {
    const float t = (std::fabs(rpm) - 200.0f) / 350.0f;
    return t < 0.0f ? 0.0f : (t > 1.0f ? 1.0f : t);
}

}  // namespace

const char* AircraftRenderer::shadowGlsl() { return shaders::kTrikeShadow; }

bool AircraftRenderer::init(Renderer&, std::string* log) {
    static const std::string common =
        std::string(clouds::kCloudShadow) + shaders::kTrikeShadow + shaders::kCommonFS;
    const std::string surface = common + shaders::kSurfaceFS, disc = common + shaders::kDiscFS;
    if (!shaderlib::buildProgram(surface_, "aircraft", shaders::kVS, surface.c_str(), "", log)) return false;
    if (!shaderlib::buildProgram(arms_, "aircraft_arms", shaders::kVS, surface.c_str(), "#define SKINNED 1\n", log))
        return false;
    if (!shaderlib::buildProgram(disc_, "aircraft_disc", shaders::kVS, disc.c_str(), "", log)) return false;
    if (!shaderlib::buildProgram(shadow_, "aircraft_shadow", shaders::kShadowVS, shaders::kShadowFS,
                                 "#define SHADOW_PASS 1\n", log))
        return false;
    for (gl::Program* p : {&surface_, &arms_, &disc_}) {
        p->bindBlock("CloudShadow", clouds::kShadowUboBinding);
        p->sampler("uCloudShadowMap", clouds::kUnitShadow);
        p->sampler("uShadowMap", kUnitExtShadow);
    }

    // Stand-ins while no cloud layer or external shadow map is attached.
    const float zero[12] = {};
    noCloudUbo_.create(GL_UNIFORM_BUFFER, sizeof zero, zero);
    noCloudTex_.create2D(GL_RGBA8, 1, 1);
    noShadowTex_.create2D(GL_DEPTH_COMPONENT16, 1, 1);
    const uint16_t farDepth = 0xffff;
    noShadowTex_.upload2D(0, 0, 0, 1, 1, GL_DEPTH_COMPONENT, GL_UNSIGNED_SHORT, &farDepth);
    noShadowTex_.setFilter(GL_NEAREST, GL_NEAREST);
    noShadowTex_.setCompare(GL_LEQUAL);

    for (int i = 0; i < 3; ++i) {
        const Mesh m = buildTrike(dims_, i);
        Lod& l = lods_[static_cast<size_t>(i)];
        upload(l, m);
        for (const Part& p : m.parts)
            if (std::strcmp(p.name, "spinner") == 0) l.spinnerFirst = p.firstIndex;
        upload(armLods_[static_cast<size_t>(i)], buildPilotArms(dims_, i));
    }
    return true;
}

void AircraftRenderer::upload(Lod& l, const Mesh& m) {
    for (int g = 0; g < kGroupCount; ++g)
        m.groupRange(static_cast<Group>(g), l.first[static_cast<size_t>(g)], l.count[static_cast<size_t>(g)]);
    l.vao.create();
    l.vbo.create(GL_ARRAY_BUFFER, m.v.size() * sizeof(Vertex), m.v.data());
    l.ibo.create(GL_ELEMENT_ARRAY_BUFFER, m.idx.size() * sizeof(uint16_t), m.idx.data());
    const GLsizei stride = sizeof(Vertex);
    l.vao.attrib(0, l.vbo, 3, GL_FLOAT, false, stride, offsetof(Vertex, p));
    l.vao.attrib(1, l.vbo, 4, GL_SHORT, true, stride, offsetof(Vertex, n));
    l.vao.attrib(2, l.vbo, 2, GL_FLOAT, false, stride, offsetof(Vertex, uv));
    l.vao.attrib(3, l.vbo, 4, GL_UNSIGNED_BYTE, true, stride, offsetof(Vertex, col));
    l.vao.attrib(4, l.vbo, 4, GL_UNSIGNED_BYTE, true, stride, offsetof(Vertex, mat));
    l.vao.indices(l.ibo);
    glBindVertexArray(0);
}

void AircraftRenderer::onContextLost() {
    for (auto* set : {&lods_, &armLods_})
        for (Lod& l : *set) {
            l.vao.reset();
            l.vbo.reset();
            l.ibo.reset();
        }
    arms_.reset();
    surface_.reset();
    disc_.reset();
    shadow_.reset();
    noCloudUbo_.reset();
    noCloudTex_.reset();
    noShadowTex_.reset();
    extShadow_ = 0;
}

void AircraftRenderer::setExternalShadow(GLuint tex, const Mat4& lightViewProj, float bias) {
    extShadow_ = tex;
    extLightVP_ = lightViewProj;
    extBias_ = bias;
}

Mat4 AircraftRenderer::matrix(const Camera& cam, const Quat& rel, const Vec3f& pivot) const {
    // p_world = hang + q_nb (pivot + rel (p - pivot))
    const Quat q = pose_.q_nb * rel;
    Mat4 m;
    const Vec3 axes[3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    for (int c = 0; c < 3; ++c) {
        const Vec3f a = nedToRender(q.rotate(axes[c]));
        m.at(0, c) = a.x;
        m.at(1, c) = a.y;
        m.at(2, c) = a.z;
    }
    const Vec3 pv{static_cast<double>(pivot.x), static_cast<double>(pivot.y), static_cast<double>(pivot.z)};
    const Vec3 shift = pose_.q_nb.rotate(pv) - q.rotate(pv);
    const Vec3f t = cam.relative(pose_.positionNed + shift);
    m.at(0, 3) = t.x;
    m.at(1, 3) = t.y;
    m.at(2, 3) = t.z;
    return m;
}

Mat4 AircraftRenderer::carriageMatrix(const Camera& cam) const { return matrix(cam, Quat{}, {}); }

Mat4 AircraftRenderer::wingMatrix(const Camera& cam) const {
    return matrix(cam,
                  Quat::fromEuler(static_cast<double>(pose_.wingRoll), static_cast<double>(pose_.wingPitch), 0.0), {});
}

void AircraftRenderer::chaseCamera(float azimuth, float elevation, float distance, Vec3& posNed, Quat& q) const {
    const Vec3 nose = pose_.q_nb.rotate({1, 0, 0});
    const double heading = std::atan2(nose.y, nose.x);
    const double bearing = heading + static_cast<double>(azimuth), el = static_cast<double>(elevation);
    const Vec3 target = pose_.positionNed + Vec3{0, 0, static_cast<double>(kChaseTargetBelowHang)};
    const Vec3 dir{std::cos(el) * std::cos(bearing), std::cos(el) * std::sin(bearing), -std::sin(el)};
    posNed = target + dir * static_cast<double>(distance);
    q = Quat::fromEuler(0.0, -el, bearing + kPi);
}

void AircraftRenderer::cockpitCamera(float lookYaw, float lookPitch, Vec3& posNed, Quat& q) const {
    const Vec3f e = dims_.pilotEye;
    posNed = pose_.positionNed +
             pose_.q_nb.rotate({static_cast<double>(e.x), static_cast<double>(e.y), static_cast<double>(e.z)});
    q = pose_.q_nb * Quat::fromEuler(0.0, static_cast<double>(lookPitch), static_cast<double>(lookYaw));
}

void AircraftRenderer::bindShadowUniforms(const gl::Program& p, const Camera& cam) const {
    const Mat4 w = wingMatrix(cam), c = carriageMatrix(cam);
    Vec3f o[6];
    wingOutline(dims_, o);
    float v[18];
    for (int i = 0; i < 6; ++i) {
        const Vec3f q = w.transformPoint(o[i]);
        v[3 * i] = q.x;
        v[3 * i + 1] = q.y;
        v[3 * i + 2] = q.z;
    }
    glUniform3fv(p.loc("uTsWing"), 6, v);
    const Vec3f centre = c.transformPoint({0.15f, 0.0f, 1.75f});
    const float inv[3] = {1.0f / 1.35f, 1.0f / 0.50f, 1.0f / 0.50f};
    float m[9];
    for (int col = 0; col < 3; ++col)
        for (int row = 0; row < 3; ++row) m[col * 3 + row] = c.at(col, row) * inv[row];
    glUniform3f(p.loc("uTsBodyC"), centre.x, centre.y, centre.z);
    glUniformMatrix3fv(p.loc("uTsBodyInv"), 1, GL_FALSE, m);
    glUniform4f(p.loc("uTsParams"), 1.0f, 0.35f, 0.45f, 0.0f);
}

void AircraftRenderer::bindSelfShadowUniforms(const gl::Program& p, const Camera& cam, bool on) const {
    bindShadowUniforms(p, cam);
    // Only the wing shades the trike itself (the body ellipsoid would swallow its own surface).
    glUniform4f(p.loc("uTsParams"), on ? 1.0f : 0.0f, 0.35f, 1.0f, 0.0f);
}

void AircraftRenderer::bindCloudShadow(gl::StateCache& st) {
    if (clouds_) {
        clouds_->bindShadow(st);
    } else {
        glBindBufferBase(GL_UNIFORM_BUFFER, clouds::kShadowUboBinding, noCloudUbo_.id());
        st.bindTexture(clouds::kUnitShadow, GL_TEXTURE_2D, noCloudTex_.id());
    }
}

void AircraftRenderer::setModels(const gl::Program& p, const Mat4& a, const Mat4& b) const {
    glUniformMatrix4fv(p.loc("uModelA"), 1, GL_FALSE, a.m);
    glUniformMatrix4fv(p.loc("uModelB"), 1, GL_FALSE, b.m);
}

void AircraftRenderer::drawRange(Renderer& r, const Lod&, uint32_t first, uint32_t count) const {
    if (count == 0) return;
    glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(count), GL_UNSIGNED_SHORT,
                   reinterpret_cast<const void*>(static_cast<uintptr_t>(first) * sizeof(uint16_t)));
    r.countDraw(count / 3);
}

void AircraftRenderer::useSurface(const FrameContext& ctx, const Lod& l, const gl::Program& p) {
    gl::StateCache& st = ctx.state;
    st.useProgram(p.id());
    bindCloudShadow(st);
    st.bindTexture(kUnitExtShadow, GL_TEXTURE_2D, extShadow_ ? extShadow_ : noShadowTex_.id());
    st.bindVertexArray(l.vao.id());
    glUniform4f(p.loc("uParams"), 1.0f, extShadow_ ? 1.0f : 0.0f, 0.0f, 0.0f);
    glUniformMatrix4fv(p.loc("uLightVP"), 1, GL_FALSE, extLightVP_.m);
    glUniform1f(p.loc("uShadowBias"), extBias_);
    glUniform1f(p.loc("uAlpha"), 1.0f);
}

void AircraftRenderer::drawArms(const FrameContext& ctx, const ArmPose& arms, const Mat4& carriage, int detail) {
    const Lod& l = armLods_[static_cast<size_t>(detail)];
    useSurface(ctx, l, arms_);
    bindSelfShadowUniforms(arms_, ctx.camera, true);
    float m[(kArmBones + 1) * 16];
    for (int i = 0; i <= kArmBones; ++i) {
        const Bone& b = arms.bone[i < kArmBones ? i : kArmBones - 1];
        const Vec3f cols[4] = {b.x, b.y, b.z, b.t};
        Mat4 bm;
        for (int c = 0; c < 4; ++c) {
            bm.at(0, c) = cols[c].x;
            bm.at(1, c) = cols[c].y;
            bm.at(2, c) = cols[c].z;
            bm.at(3, c) = c == 3 ? 1.0f : 0.0f;
        }
        const Mat4 world = carriage * bm;
        std::memcpy(m + 16 * i, world.m, sizeof world.m);
    }
    glUniformMatrix4fv(arms_.loc("uBones[0]"), kArmBones + 1, GL_FALSE, m);
    size_t pilot = static_cast<size_t>(Group::Pilot);
    drawRange(ctx.renderer, l, l.first[pilot], l.count[pilot]);
}

void AircraftRenderer::draw(const FrameContext& ctx) {
    const Camera& cam = ctx.camera;
    const float dist = length(cam.relative(pose_.positionNed));
    const int lod = dist < 30.0f ? 0 : (dist < 150.0f ? 1 : 2);
    lod_ = lod;
    const Lod& l = lods_[static_cast<size_t>(lod)];
    auto first = [&](Group g) { return l.first[static_cast<size_t>(g)]; };
    auto count = [&](Group g) { return l.count[static_cast<size_t>(g)]; };

    const Mat4 mc = carriageMatrix(cam), mw = wingMatrix(cam);
    const Mat4 ms = matrix(cam, Quat::fromAxisAngle({0, 0, 1}, static_cast<double>(pose_.steer)), kSteerPivot);
    const Mat4 mp = matrix(cam, Quat::fromAxisAngle({1, 0, 0}, static_cast<double>(pose_.propAngle)), dims_.propHub);
    const float blur = blurOf(pose_.propRpm);
    const uint32_t bladeCount = l.spinnerFirst - first(Group::Prop);
    const uint32_t spinnerCount = count(Group::Prop) - bladeCount;
    const bool pilotView = length(carriageMatrix(cam).transformPoint(dims_.pilotEye)) < 0.35f;
    Renderer& r = ctx.renderer;
    gl::StateCache& st = ctx.state;

    if (ctx.pass == Pass::Opaque) {
        st.depth(true, true, r.sceneDepthFunc());
        st.blend(gl::Blend::Off);
        st.cull(gl::Cull::Back);
        const ArmPose arms = solveArms(dims_, pose_.wingPitch, pose_.wingRoll);
        drawArms(ctx, arms, mc, pilotView ? 0 : (lod == 0 ? 1 : 2));
        useSurface(ctx, l, surface_);
        bindSelfShadowUniforms(surface_, cam, true);
        setModels(surface_, mc, mw);
        drawRange(r, l, first(Group::Carriage), count(Group::Carriage));
        setModels(surface_, mc, mc);
        drawRange(r, l, first(Group::Pilot), count(Group::Pilot));
        if (!pilotView) {
            // The torso leans with the shoulders when the bar is pushed out of reach (hips stay put).
            const float lean = -std::asin(std::min(1.0f, arms.lean / 0.55f));
            const Mat4 mh = matrix(cam, Quat::fromAxisAngle({0, 1, 0}, static_cast<double>(lean)), {-0.02f, 0.0f, 1.73f});
            setModels(surface_, mh, mh);
            drawRange(r, l, first(Group::Head), count(Group::Head));
        }
        setModels(surface_, ms, ms);
        drawRange(r, l, first(Group::Steer), count(Group::Steer));
        setModels(surface_, mp, mp);
        if (blur <= 0.0f) drawRange(r, l, first(Group::Prop), count(Group::Prop));
        else drawRange(r, l, l.spinnerFirst, spinnerCount);
        bindSelfShadowUniforms(surface_, cam, false);  // the planform would shade its own sail
        setModels(surface_, mw, mw);
        drawRange(r, l, first(Group::Wing), count(Group::Wing));
        return;
    }

    st.depth(true, false, r.sceneDepthFunc());
    st.blend(gl::Blend::Premultiplied);
    st.cull(gl::Cull::Back);
    useSurface(ctx, l, surface_);
    bindSelfShadowUniforms(surface_, cam, false);
    if (count(Group::Glass) > 0) {
        setModels(surface_, mc, mc);
        drawRange(r, l, first(Group::Glass), count(Group::Glass));
    }
    if (blur > 0.0f && blur < 1.0f) {
        glUniform1f(surface_.loc("uAlpha"), 1.0f - blur);
        setModels(surface_, mp, mp);
        drawRange(r, l, first(Group::Prop), bladeCount);
    }
    if (blur > 0.0f) {
        st.useProgram(disc_.id());
        bindSelfShadowUniforms(disc_, cam, false);
        setModels(disc_, mc, mc);
        glUniform2f(disc_.loc("uDisc"), 0.28f * blur, dims_.propRadius);
        glUniform3f(disc_.loc("uHub"), dims_.propHub.x, dims_.propHub.y, dims_.propHub.z);
        drawRange(r, l, first(Group::PropDisc), count(Group::PropDisc));
    }
}

void AircraftRenderer::drawShadow(const ShadowContext& ctx) {
    const Camera& cam = ctx.renderer.camera();
    const Vec3f at = cam.relative(pose_.positionNed);
    if (length(at - ctx.centre) > ctx.radius + 6.0f) return;
    const Lod& l = lods_[1];
    const Mat4 mc = carriageMatrix(cam), mw = wingMatrix(cam);
    gl::StateCache& st = ctx.state;
    st.useProgram(shadow_.id());
    st.bindVertexArray(l.vao.id());
    st.cull(gl::Cull::Off);
    glUniformMatrix4fv(shadow_.loc("uLightVP"), 1, GL_FALSE, ctx.lightViewProj.m);
    auto range = [&](Group g, const Mat4& a, const Mat4& b) {
        setModels(shadow_, a, b);
        drawRange(ctx.renderer, l, l.first[static_cast<size_t>(g)], l.count[static_cast<size_t>(g)]);
    };
    range(Group::Carriage, mc, mw);
    range(Group::Pilot, mc, mc);
    range(Group::Head, mc, mc);
    range(Group::Steer, mc, mc);
    range(Group::Wing, mw, mw);
}

}  // namespace trike::render::aircraft
