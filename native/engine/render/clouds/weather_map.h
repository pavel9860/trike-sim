// Top-down "weather map" of the cumulus field, rasterised on the CPU from the simulation's cloud list so that the
// clouds seen are the thermals flown. Two 8-bit channels per texel: coverage and column top (fraction of the layer
// depth). Coordinates are render-frame horizontal metres: x = East, z = -North.
#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>

#include "sim/env/thermals.h"

namespace trike::render::clouds {

class WeatherMap {
public:
    // Radial profiles of one dome against distance / radius.
    static float coverageProfile(float x);
    static float domeProfile(float x);

    void configure(int size, float texelM);  // allocates; all later calls do not
    // Rasterises `count` clouds into a map centred on (centreX, centreZ). The field repeats with periodM.
    // radiusScale / heightScale widen and deepen the drawn clouds relative to the simulated ones.
    void build(const CumulusCloud* clouds, size_t count, double layerDepthM, double centreX, double centreZ,
               double periodM, double radiusScale = 1.0, double heightScale = 1.0);

    float coverage(double x, double z) const { return sample(x, z, 0); }  // bilinear, 0 outside
    float top(double x, double z) const { return sample(x, z, 1); }

    const uint8_t* data() const { return rg_.data(); }
    int size() const { return size_; }
    double extent() const { return static_cast<double>(size_) * static_cast<double>(texel_); }
    double centreX() const { return cx_; }
    double centreZ() const { return cz_; }

private:
    float sample(double x, double z, int channel) const;
    void stamp(float tx, float tz, float radius, float top, float cover);  // texel units

    std::vector<uint8_t> rg_;
    int size_ = 0;
    float texel_ = 1.0f;
    double cx_ = 0.0, cz_ = 0.0;
};

}  // namespace trike::render::clouds
