// 1-euro filter (Casiez, Roussel, Vogel, CHI 2012): a first-order low-pass whose cutoff rises with speed, so
// a still phone is steady and a moving one has little lag.
#pragma once
#include <cmath>

#include "core/math.h"

namespace trike::input {

struct LowPass1 {
    // Smoothing factor for cutoff fc [Hz] and sample period te [s] (paper eq. 4-6).
    static double alpha(double fc, double te) { return 1.0 / (1.0 + 1.0 / (2.0 * kPi * fc) / te); }
};

struct OneEuroParams {
    double minCutoffHz{1.5};  // jitter at rest
    double beta{6.0};         // cutoff increase per unit/s of speed; tuned for angles in radians [low]
    double dCutoffHz{1.0};    // cutoff of the speed estimate
};

class OneEuroFilter {
public:
    OneEuroFilter() = default;
    explicit OneEuroFilter(const OneEuroParams& p) : p_(p) {}

    // The first sample passes through; dt <= 0 (or a non-finite sample) leaves the output unchanged.
    double filter(double x, double dt) {
        if (!std::isfinite(x)) return y_;
        if (!primed_) {
            primed_ = true;
            y_ = x;
            dx_ = 0.0;
            fc_ = p_.minCutoffHz;
            return y_;
        }
        if (!(dt > 0.0)) return y_;
        dx_ += LowPass1::alpha(p_.dCutoffHz, dt) * ((x - y_) / dt - dx_);
        fc_ = p_.minCutoffHz + p_.beta * std::fabs(dx_);
        y_ += LowPass1::alpha(fc_, dt) * (x - y_);
        return y_;
    }
    void reset() { primed_ = false; y_ = dx_ = 0.0; }
    bool primed() const { return primed_; }
    double value() const { return y_; }
    double lastCutoffHz() const { return fc_; }

private:
    OneEuroParams p_{};
    double y_{0.0}, dx_{0.0}, fc_{0.0};
    bool primed_{false};
};

}  // namespace trike::input
