// Draws the trike: LOD meshes, paint and sail shading, propeller blur, cockpit/chase camera helpers, the analytic
// shadow for other surfaces and shadow-map casting.
//
// Per frame: setPose(), then the renderer calls draw(). The relative wing attitude rotates the whole wing group
// (sail, keel, control frame, wires) about the hang point; the pilot's gloved hands stay on the bar and the arms are
// solved from the shoulders to them (a cockpit-only detailed mesh, cheap versions outside).
// The pilot's head and torso are hidden when the camera sits at the eye point. Draws: at most 6 opaque + 3 blended.
#pragma once
#include <array>

#include "render/aircraft/pilot_arms.h"
#include "render/renderer.h"

namespace trike::render::clouds {
class CloudRenderer;
}

namespace trike::render::aircraft {

struct AircraftPose {
    Quat q_nb;           // carriage attitude
    Vec3 positionNed;    // hang point
    float wingPitch{0};  // wing relative to the carriage [rad]: q_wing = q_nb * fromEuler(wingRoll, wingPitch, 0),
    float wingRoll{0};   // i.e. wingPitch = -AircraftState::wingPitchRel, wingRoll = -AircraftState::wingRollRel
    float propAngle{0};  // [rad]
    float propRpm{0};    // propeller (not engine) rpm; selects blades or blur disc
    float steer{0};      // nose wheel angle, positive = right [rad]
};

class AircraftRenderer final : public IRenderFeature, public IShadowCaster {
public:
    const char* name() const override { return "aircraft"; }
    uint32_t passMask() const override { return passBit(Pass::Opaque) | passBit(Pass::Transparent); }
    bool nearObject() const override { return true; }
    bool init(Renderer& r, std::string* log) override;
    void draw(const FrameContext& ctx) override;
    void drawShadow(const ShadowContext& ctx) override;
    void onContextLost() override;

    void setPose(const AircraftPose& p) { pose_ = p; }
    const AircraftPose& pose() const { return pose_; }
    void setClouds(clouds::CloudRenderer* c) { clouds_ = c; }
    // Optional shadow map received by the trike (depth texture with compare mode, GL -1..1 light clip).
    void setExternalShadow(GLuint depthTexture, const Mat4& lightViewProj, float bias);

    const TrikeDims& dims() const { return dims_; }
    float contactDepthBelowRef() const { return dims_.contactZ(); }  // wheels below the hang point [m]
    int lastLod() const { return lod_; }

    // Camera looking at the trike; azimuth = bearing of the camera from the aircraft relative to its heading
    // (pi = dead astern), elevation above the horizon, distance from the aircraft centre.
    void chaseCamera(float azimuth, float elevation, float distance, Vec3& posNed, Quat& q) const;
    // Recommended view parameters. The cockpit rest pitch keeps the whole panel on screen below the control bar at a
    // 64 deg vertical field of view; the chase camera sits dead astern.
    static constexpr float kCockpitRestPitch = -0.33f;  // [rad]
    static constexpr float kChaseDistance = 11.0f, kChaseElevation = 0.21f, kChaseAzimuth = 3.14159265f;
    static constexpr float kChaseTargetBelowHang = 0.9f;  // [m] the point the chase camera looks at

    // Pilot's eye, rigid with the carriage; look angles relative to it (yaw right, pitch up).
    void cockpitCamera(float lookYaw, float lookPitch, Vec3& posNed, Quat& q) const;

    // Body (carriage) frame -> camera-relative render frame.
    Mat4 carriageMatrix(const Camera& cam) const;
    Mat4 wingMatrix(const Camera& cam) const;

    // Binds the cloud-shadow block and map of setClouds() (a disabled stand-in without clouds).
    void bindCloudShadow(gl::StateCache& state);
    // GLSL "float trikeShadow(vec3 cameraRelativePos)" for receivers; needs the Frame block (uSunDir).
    static const char* shadowGlsl();
    // Sets the uniforms of shadowGlsl() on the currently bound program p.
    void bindShadowUniforms(const gl::Program& p, const Camera& cam) const;
    // The same, restricted to the shade of the wing: for surfaces of the trike itself.
    void bindSelfShadowUniforms(const gl::Program& p, const Camera& cam, bool wing) const;

private:
    struct Lod {
        gl::VertexArray vao;
        gl::Buffer vbo, ibo;
        std::array<uint32_t, kGroupCount> first{}, count{};
        uint32_t spinnerFirst = 0;
    };
    Mat4 matrix(const Camera& cam, const Quat& rel, const Vec3f& pivot) const;
    void setModels(const gl::Program& p, const Mat4& a, const Mat4& b) const;
    void drawRange(Renderer& r, const Lod& l, uint32_t first, uint32_t count) const;
    void upload(Lod& l, const Mesh& m);
    void useSurface(const FrameContext& ctx, const Lod& l, const gl::Program& p);
    void drawArms(const FrameContext& ctx, const ArmPose& arms, const Mat4& carriage, int detail);

    TrikeDims dims_;
    AircraftPose pose_;
    clouds::CloudRenderer* clouds_ = nullptr;
    std::array<Lod, 3> lods_;
    std::array<Lod, 3> armLods_;  // detail levels of pilot_arms.h
    gl::Program arms_;
    gl::Program surface_, disc_, shadow_;
    gl::Buffer noCloudUbo_;
    gl::Texture noCloudTex_, noShadowTex_;
    GLuint extShadow_ = 0;
    Mat4 extLightVP_;
    float extBias_ = 0.0f;
    int lod_ = 0;
};

}  // namespace trike::render::aircraft
