// CPU reference of the atmosphere model in the shaders (Hillaire 2020, "A Scalable and Production Ready Sky and
// Atmosphere Rendering Technique"): builds the transmittance and multiple-scattering LUTs that the GPU samples, and
// mirrors the sky-view / aerial-perspective passes. Units: km and km^-1; radiance per unit solar illuminance.
#pragma once
#include <cstddef>
#include <vector>

#include "render/camera.h"

namespace trike::render {

// Solar illuminance outside the atmosphere [lx] (luminous solar constant, about 127-134 klx) [low].
constexpr float kSolarIlluminanceLux = 128000.0f;

struct AtmosphereParams {  // Hillaire 2020 Table 1
    float bottomRadius = 6360.0f, topRadius = 6460.0f;
    Vec3f rayleighScattering{5.802e-3f, 13.558e-3f, 33.1e-3f};
    float rayleighScaleHeight = 8.0f;
    float mieScattering = 3.996e-3f, mieAbsorption = 4.40e-3f, mieScaleHeight = 1.2f, mieG = 0.8f;
    Vec3f ozoneAbsorption{0.650e-3f, 1.881e-3f, 0.085e-3f};
    float ozoneCenter = 25.0f, ozoneHalfWidth = 15.0f;
    Vec3f groundAlbedo{0.3f, 0.3f, 0.3f};
    float sunAngularRadius = 0.004675f;  // [rad]
};

struct LutConfig {
    int transW = 256, transH = 64, transSteps = 40;
    int msSize = 32, msDirsSqrt = 8, msSteps = 20;
    int skyW = 192, skyH = 108, skySteps = 24;
    int apW = 32, apH = 32, apD = 16, apSteps = 16;
    float apMaxDistanceKm = 32.0f;
};

inline float luminance(const Vec3f& c) { return 0.2126f * c.x + 0.7152f * c.y + 0.0722f * c.z; }

// Render frame (x East, y Up, z South). Azimuth is clockwise from North.
Vec3f sunDirectionFromAngles(float elevationRad, float azimuthRad);
// Solar position from latitude, day of year (1..365) and local solar time (Duffie & Beckman, eqs. 1.6).
Vec3f sunDirection(double latitudeRad, int dayOfYear, double solarHours);

class Atmosphere {
public:
    void init(const AtmosphereParams& p, const LutConfig& c = {});
    const AtmosphereParams& params() const { return p_; }
    const LutConfig& config() const { return c_; }

    // Transmittance from radius r [km] along zenith cosine mu to the top of the atmosphere.
    Vec3f transmittanceExact(float r, float mu, int steps) const;
    Vec3f transmittance(float r, float mu) const;  // bilinear LUT, as the shader samples it
    void transmittanceUv(float r, float mu, float& u, float& v) const;   // unit square, without texel offsets
    void transmittanceRMu(float u, float v, float& r, float& mu) const;
    Vec3f multipleScattering(float r, float muSun) const;

    // Single + multiple scattering along v (unit, y = up) from radius r. tEnd = min(tMax, ground or atmosphere exit);
    // marchPastGeometry marches to tMax regardless (aerial-perspective froxels).
    Vec3f integrate(float r, const Vec3f& v, const Vec3f& sun, int steps, float tMax, bool marchPastGeometry,
                    Vec3f* transmittanceOut = nullptr) const;
    bool rayHitsGround(float r, float mu) const;

    static void skyViewDirToUv(bool hitsGround, float viewZenithCos, float lightViewCos, float r, float bottomRadius,
                               float& u, float& v);
    static void skyViewUvToDir(float u, float v, float r, float bottomRadius, float& viewZenithCos,
                               float& lightViewCos);
    // RGBA float images, row 0 = v 0 (same layout as the GPU passes).
    void computeSkyView(float r, float muSun, std::vector<float>& rgba) const;
    // slices [z0, z1) of the froxel volume; rgba is resized to the full volume. a = mean transmittance.
    void computeAerialPerspective(float r, const Vec3f& sun, const Vec3f& fwd, const Vec3f& right, const Vec3f& up,
                                  float tanHalfX, float tanHalfY, std::vector<float>& rgba, int z0 = 0,
                                  int z1 = -1) const;
    // Illuminance on a horizontal surface per unit solar illuminance: direct beam and sky.
    void illuminance(float r, const Vec3f& sun, float* direct, float* sky) const;

    const std::vector<float>& transmittanceLut() const { return trans_; }     // transW x transH RGBA
    const std::vector<float>& multiScatteringLut() const { return ms_; }      // msSize^2 RGBA
    double transmittanceMs() const { return transMs_; }
    double multiScatteringMs() const { return msMs_; }

private:
    struct Medium {
        Vec3f scattering, extinction, rayleigh;
        float mie;
    };
    Medium medium(float altitude) const;
    void buildTransmittance();
    void buildMultiScattering();

    AtmosphereParams p_;
    LutConfig c_;
    std::vector<float> trans_, ms_;
    double transMs_ = 0.0, msMs_ = 0.0;
};

}  // namespace trike::render
