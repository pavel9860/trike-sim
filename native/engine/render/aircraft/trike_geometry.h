// Procedural mesh of a two-seat flex-wing (weight-shift) trike in the Pegasus GT450 class: cambered double-surface
// sail, A-frame and wires, carriage with pod, seats, pilot, engine, propeller and wheels in spats.
// Frame: body axes of the carriage (x forward, y right, z down), origin at the hang point. The wing group is built
// in the wing's own frame, which coincides with the body frame when the relative pitch and roll are zero.
// Every part is a closed, consistently wound, outward-facing shell. CPU only (no GL).
#pragma once
#include <cstdint>
#include <vector>

#include "render/camera.h"

namespace trike::render::aircraft {

using render::Vec3f;  // part of the mesh interface

struct TrikeDims {
    float span{9.25f};       // [m] published GT450 class figure
    float area{13.0f};       // [m^2] projected planform, published GT450 class figure
    float rootChord{2.10f};  // [m] [low]
    float noseX{1.25f};      // wing nose ahead of the hang point [m] [low]
    float leSweep{2.16f};    // leading edge drop from nose to tip [m] (nose angle ~130 deg) [low]
    float groundZ{2.45f};    // wheel contact plane below the hang point [m] [low]
    float barHalfWidth{0.75f};
    Vec3f barCentre{0.50f, 0.0f, 1.02f};
    Vec3f pilotEye{0.00f, 0.0f, 0.82f};
    Vec3f propHub{-1.06f, 0.0f, 1.45f};
    float propRadius{0.83f};
    Vec3f mainWheel{-0.45f, 0.88f, 0.0f};  // x, |y|; height follows from radius and groundZ
    float mainWheelRadius{0.21f};
    float noseWheelX{1.38f};
    float noseWheelRadius{0.18f};

    float halfSpan() const { return 0.5f * span; }
    float tipChord() const { return area / halfSpan() - rootChord; }
    float contactZ() const { return groundZ; }
};

// Instrument panel placement shared by the mesh (body, bezels) and the gauge renderer (faces, needles).
// Panel coordinates: u to the pilot's right, v up, metres from the panel centre.
struct DashLayout {
    Vec3f centre{0.68f, 0.0f, 1.455f};  // on the face plane
    Vec3f right{0.0f, 1.0f, 0.0f};
    Vec3f up{0.668f, 0.0f, -0.744f};
    Vec3f normal{-0.744f, 0.0f, -0.668f};  // towards the pilot
    float halfW{0.335f}, halfH{0.135f};
    // Indexed like ui::GaugeId: ASI, ALT, VSI, RPM, CHT, EGT, OIL T, OIL P, FUEL.
    float gauge[9][3] = {{-0.200f, 0.030f, 0.060f}, {-0.068f, 0.030f, 0.060f}, {0.064f, 0.030f, 0.060f},
                         {0.196f, 0.030f, 0.060f},  {-0.176f, -0.084f, 0.040f}, {-0.088f, -0.084f, 0.040f},
                         {0.000f, -0.084f, 0.040f}, {0.088f, -0.084f, 0.040f},  {0.176f, -0.084f, 0.040f}};
    float compass[2] = {-0.075f, 0.113f};
    float slip[2] = {0.085f, 0.111f};
    float ignA[2] = {-0.290f, 0.030f};
    float ignB[2] = {-0.290f, -0.055f};
    float start[2] = {0.290f, -0.030f};

    Vec3f point(float u, float v, float lift = 0.0f) const { return centre + right * u + up * v + normal * lift; }
};

// Draw groups, in index order. Carriage..Prop are the parked airframe; Pilot the legs (the arms are a separate skinned mesh, pilot_arms.h), Head the torso and helmet.
enum class Group : uint8_t { Carriage, Wing, Steer, Prop, Pilot, Head, PropDisc, Glass, kCount };
constexpr int kGroupCount = static_cast<int>(Group::kCount);

// Material kinds (aMat.z), matching the fragment shader.
enum : uint8_t { kMatStd = 0, kMatSail = 1, kMatMatte = 2, kMatCloth = 3, kMatVisor = 4, kMatGlass = 5 };

struct Vertex {
    float p[3];
    int16_t n[4];  // normalised
    float uv[2];   // sail: x = signed span fraction, y = chord fraction (+ upper surface, - lower)
    uint8_t col[4];  // sRGB
    uint8_t mat[4];  // roughness, metalness, kind, wing weight (0 follows the carriage matrix, 255 the wing matrix)
};
static_assert(sizeof(Vertex) == 36, "tight vertex");

struct Part {
    const char* name;
    Group group;
    uint32_t firstIndex, indexCount;
};

struct Mesh {
    std::vector<Vertex> v;
    std::vector<uint16_t> idx;
    std::vector<Part> parts;  // ordered by group, so every group is one contiguous index range

    uint32_t triangles() const { return static_cast<uint32_t>(idx.size() / 3); }
    uint32_t triangles(Group g) const;
    void groupRange(Group g, uint32_t& first, uint32_t& count) const;
};

struct MeshCheck {
    int boundaryEdges{0};     // edges used by one triangle
    int nonManifoldEdges{0};  // edges used by more than two
    int flippedEdges{0};      // shared edges traversed twice in the same direction
    double volume{0.0};       // signed, positive for outward winding [m^3]
    float maxNormalError{0.0f};  // max | |n| - 1 |
    bool closed() const { return boundaryEdges == 0 && nonManifoldEdges == 0 && flippedEdges == 0; }
};

Mesh buildTrike(const TrikeDims& d, int lod);
MeshCheck checkPart(const Mesh& m, const Part& p);  // welds vertices by position

// Planform polygon in wing axes: nose, right tip LE, right tip TE, keel trailing edge, left tip TE, left tip LE.
void wingOutline(const TrikeDims& d, Vec3f out[6]);

// Point on the sail surface: s = signed span fraction, xi = chord fraction, upper or lower surface.
Vec3f sailPoint(const TrikeDims& d, float s, float xi, bool upper);

}  // namespace trike::render::aircraft
