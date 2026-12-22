// PCG32 (O'Neill 2014, minimal C implementation): deterministic on every platform.
#pragma once
#include <cmath>
#include <cstdint>

namespace trike {

class Rng {
public:
    explicit Rng(uint64_t seed = 0, uint64_t stream = 0xda3e39cb94b95bdbULL) : inc_((stream << 1u) | 1u) {
        next();
        state_ += seed;
        next();
    }
    uint32_t next() {
        const uint64_t old = state_;
        state_ = old * 6364136223846793005ULL + inc_;
        const uint32_t xs = static_cast<uint32_t>(((old >> 18u) ^ old) >> 27u);
        const uint32_t rot = static_cast<uint32_t>(old >> 59u);
        return (xs >> rot) | (xs << ((32u - rot) & 31u));
    }
    // Uniform in [0, 1).
    double uniform() { return next() * (1.0 / 4294967296.0); }
    double uniform(double lo, double hi) { return lo + (hi - lo) * uniform(); }
    // Standard normal (Marsaglia polar method, second value cached).
    double gauss() {
        if (hasSpare_) { hasSpare_ = false; return spare_; }
        double u, v, s;
        do {
            u = 2.0 * uniform() - 1.0;
            v = 2.0 * uniform() - 1.0;
            s = u * u + v * v;
        } while (s >= 1.0 || s == 0.0);
        const double k = std::sqrt(-2.0 * std::log(s) / s);
        spare_ = v * k;
        hasSpare_ = true;
        return u * k;
    }

private:
    uint64_t state_{0}, inc_;
    double spare_{0.0};
    bool hasSpare_{false};
};

}  // namespace trike
