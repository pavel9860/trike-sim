// IEEE 754 binary16 conversion (round to nearest even), for RGBA16F uploads.
#pragma once
#include <cstdint>
#include <cstring>

namespace trike::render {

inline uint16_t floatToHalf(float f) {
    uint32_t x;
    std::memcpy(&x, &f, 4);
    const uint32_t sign = (x >> 16) & 0x8000u;
    x &= 0x7FFFFFFFu;
    if (x > 0x7F800000u) return static_cast<uint16_t>(sign | 0x7E00u);  // NaN
    if (x >= 0x47800000u) return static_cast<uint16_t>(sign | 0x7C00u);  // overflow and infinity
    uint32_t mant = x & 0x7FFFFFu;
    const int exp = static_cast<int>(x >> 23) - 127 + 15;
    int shift = 13;
    uint32_t h;
    if (exp <= 0) {  // subnormal half
        if (exp < -10) return static_cast<uint16_t>(sign);
        mant |= 0x800000u;
        shift = 14 - exp;
        h = mant >> shift;
    } else {
        h = (static_cast<uint32_t>(exp) << 10) | (mant >> shift);
    }
    const uint32_t rem = mant & ((1u << shift) - 1u), half = 1u << (shift - 1);
    if (rem > half || (rem == half && (h & 1u))) ++h;  // a carry into the exponent is correct
    return static_cast<uint16_t>(sign | h);
}

inline float halfToFloat(uint16_t h) {
    const uint32_t sign = static_cast<uint32_t>(h & 0x8000u) << 16;
    uint32_t exp = (h >> 10) & 0x1Fu, mant = h & 0x3FFu, x;
    if (exp == 31) {
        x = sign | 0x7F800000u | (mant << 13);
    } else if (exp != 0) {
        x = sign | ((exp + 112u) << 23) | (mant << 13);
    } else if (mant != 0) {
        exp = 113;
        while (!(mant & 0x400u)) {
            mant <<= 1;
            --exp;
        }
        x = sign | (exp << 23) | ((mant & 0x3FFu) << 13);
    } else {
        x = sign;
    }
    float f;
    std::memcpy(&f, &x, 4);
    return f;
}

}  // namespace trike::render
