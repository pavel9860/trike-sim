// Meshes of the airfield props drawn by PropRenderer: a parked high-wing light aircraft and a windsock. Body axes
// (x forward, y right, z down) with the ground at z = 0. Closed shells like the trike. CPU only.
#pragma once
#include "render/aircraft/trike_geometry.h"

namespace trike::render::aircraft {

Mesh buildLightAircraft();
Mesh buildWindsockPole();
// The sock alone: mouth at the origin, extending along +x.
Mesh buildWindsock();
constexpr float kWindsockHeight = 6.0f;  // [m] pivot above ground

}  // namespace trike::render::aircraft
