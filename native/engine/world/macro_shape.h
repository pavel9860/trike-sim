// The designed large-scale landscape before erosion: irregular west coast, coastal plain, rolling farmland hills,
// ridged mountains to the east and a gentle dome that carries the home airfield (so drainage leaves it).
#pragma once
#include <cstdint>

#include "core/noise.h"

namespace trike {

struct MacroShape {
    explicit MacroShape(uint64_t seed);
    // Elevation [m] at (n, e) metres from home; negative is sea floor.
    double height(double n, double e) const;
    // 0 in the lowlands .. 1 in the mountains.
    double mountain(double n, double e) const;

    Noise2D warp, coast, hills, peaks, detail, cover;
};

}  // namespace trike
