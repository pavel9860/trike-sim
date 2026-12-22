// Render scale from the measured frame interval. Tile-based GPUs report overlapping pass times (the sum was four times the
// real frame time on a Mali-G52), so the interval between frames is the only load signal that can be trusted. It cannot
// show spare capacity below the display refresh, so the scale is raised on trial, less and less often after failures.
#pragma once
#include <algorithm>
#include <cmath>

namespace trike::app {

class ResolutionController {
public:
    struct Config {
        double minScale{0.5}, maxScale{1.0}, step{0.05};
        double window{0.5};      // [s] averaging time of one decision
        double firstTrial{3.0};  // [s] steady time before the scale goes up
        double maxTrial{60.0};   // [s] longest waiting time after repeated failures
        double tolerance{1.08};  // slower than target * this is overload
    };
    ResolutionController() = default;
    explicit ResolutionController(const Config& c) : c_(c), wait_(c.firstTrial) {}

    void reset(double scale) {
        scale_ = scale;
        time_ = steady_ = 0.0;
        frames_ = 0;
        wait_ = c_.firstTrial;
        trial_ = false;
    }

    // One frame of dt seconds against the wanted interval; returns the scale for the next one.
    double update(double dt, double target) {
        if (!(dt > 0.0) || !(target > 0.0)) return scale_;
        // A hitch (loading, app switch) says nothing about the load; several in a row are the load.
        hitches_ = dt > 0.2 ? hitches_ + 1 : 0;
        if (hitches_ == 1 || hitches_ == 2 || dt > 1.0) return scale_;
        time_ += dt;
        ++frames_;
        if (time_ < c_.window) return scale_;
        const double mean = time_ / frames_;
        const double span = time_;
        time_ = 0.0;
        frames_ = 0;
        if (mean > target * c_.tolerance) {
            // Pixel cost ~ scale^2; part of the frame does not scale, so go at least one step.
            const double s = scale_ * std::sqrt(target / mean);
            if (trial_) wait_ = std::min(c_.maxTrial, wait_ * 2.0);
            scale_ = std::max(c_.minScale, std::min(scale_ - c_.step, std::max(s, scale_ - 0.2)));
            steady_ = 0.0;
            trial_ = false;
            return scale_;
        }
        steady_ += span;
        if (trial_ && steady_ > 2.0) trial_ = false;  // the last raise held
        if (steady_ >= wait_ && scale_ < c_.maxScale) {
            scale_ = std::min(c_.maxScale, scale_ + c_.step);
            steady_ = 0.0;
            trial_ = true;
        }
        return scale_;
    }

    double scale() const { return scale_; }
    double waitTime() const { return wait_; }

private:
    Config c_{};
    double scale_{1.0}, time_{0.0}, steady_{0.0}, wait_{3.0};
    int frames_{0}, hitches_{0};
    bool trial_{false};
};

}  // namespace trike::app
