// Sun position over the day at the airfield (44 N, early June, local solar noon at 13:00).
#pragma once
#include <cmath>

#include "core/math.h"

namespace trike::app {

struct SunAngles {
    double elevation, azimuth;  // [rad], azimuth clockwise from North
};

inline SunAngles sunAngles(double hour) {
    const double lat = 44.0 * kDeg, dec = 22.0 * kDeg, h = (hour - 13.0) * 15.0 * kDeg;
    const double el = std::asin(std::sin(lat) * std::sin(dec) + std::cos(lat) * std::cos(dec) * std::cos(h));
    const double az = std::atan2(-std::cos(dec) * std::sin(h),
                                 std::sin(dec) * std::cos(lat) - std::cos(dec) * std::cos(h) * std::sin(lat));
    return {el, az < 0.0 ? az + 2.0 * kPi : az};
}

}  // namespace trike::app
