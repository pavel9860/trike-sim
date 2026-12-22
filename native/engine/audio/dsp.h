// Small single-precision DSP blocks for the synthesiser.
#pragma once
#include <cmath>
#include <cstdint>

namespace trike::audio::dsp {

constexpr float kPiF = 3.14159265f;

// xorshift32 (Marsaglia 2003): white noise in [-1, 1).
struct Noise {
    uint32_t s{0x9e3779b9u};
    float next() {
        s ^= s << 13;
        s ^= s >> 17;
        s ^= s << 5;
        return static_cast<float>(static_cast<int32_t>(s)) * (1.0f / 2147483648.0f);
    }
};

// One-pole low-pass, y += a (x - y).
struct OnePole {
    float a{1.0f}, y{0.0f};
    void cutoff(float hz, float fs) { a = 1.0f - std::exp(-2.0f * kPiF * hz / fs); }
    float lp(float x) { return y += a * (x - y); }
    // Gain that brings white noise through this filter back to its input variance.
    float noiseNorm() const { return std::sqrt((2.0f - a) / a); }
};

// Trapezoidal state-variable filter (Zavalishin, "The Art of VA Filter Design"): band-pass with unit gain at f0.
struct BandPass {
    float g{0.1f}, k{1.0f}, a1{0.0f}, ic1{0.0f}, ic2{0.0f};
    void set(float hz, float q, float fs) {
        g = std::tan(kPiF * std::fmin(hz / fs, 0.45f));
        k = 1.0f / q;
        a1 = 1.0f / (1.0f + g * (g + k));
    }
    float process(float x) {
        const float v1 = a1 * (ic1 + g * (x - ic2));
        const float v2 = ic2 + g * v1;
        ic1 = 2.0f * v1 - ic1;
        ic2 = 2.0f * v2 - ic2;
        return k * v1;
    }
};

}  // namespace trike::audio::dsp
