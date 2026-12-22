// Deterministic trigonometry for world generation: polynomials over IEEE basic operations only (no libm).
#pragma once
#include <cmath>

namespace trike::wdet {

constexpr double kHalfPi = 1.57079632679489661923;

inline void sinCos(double a, double* s, double* c) {
    const double q = std::floor(a / kHalfPi + 0.5);
    // Cody-Waite reduction with a two-part pi/2.
    const double x = (a - q * 1.5707963267341256) - q * 6.0771005065061922e-11;
    const double z = x * x;
    const double sp = x * (1.0 + z * (-1.0 / 6 + z * (1.0 / 120 + z * (-1.0 / 5040 + z * (1.0 / 362880 +
                      z * (-1.0 / 39916800 + z * (1.0 / 6227020800.0)))))));
    const double cp = 1.0 + z * (-0.5 + z * (1.0 / 24 + z * (-1.0 / 720 + z * (1.0 / 40320 + z * (-1.0 / 3628800 +
                      z * (1.0 / 479001600 + z * (-1.0 / 87178291200.0)))))));
    switch (static_cast<int>(static_cast<long long>(q) & 3)) {
        case 0: *s = sp; *c = cp; break;
        case 1: *s = cp; *c = -sp; break;
        case 2: *s = -sp; *c = -cp; break;
        default: *s = -cp; *c = sp; break;
    }
}
// atan for x >= 0.
inline double atanPos(double x) {
    if (x > 1.0) return kHalfPi - atanPos(1.0 / x);
    double base = 0.0;
    if (x > 0.2679491924311227) {  // tan(15 deg)
        constexpr double r3 = 1.7320508075688772935;
        x = (x * r3 - 1.0) / (r3 + x);
        base = kHalfPi / 3.0;
    }
    const double z = x * x;
    double p = 0.0;
    for (int k = 21; k >= 1; k -= 2) p = p * z + ((k & 2) ? -1.0 : 1.0) / k;
    return base + x * p;
}
inline double atan2(double y, double x) {
    const double ax = std::fabs(x), ay = std::fabs(y);
    if (ax == 0.0 && ay == 0.0) return 0.0;
    double a = ax >= ay ? atanPos(ay / ax) : kHalfPi - atanPos(ax / ay);
    if (x < 0.0) a = 2.0 * kHalfPi - a;
    return y < 0.0 ? -a : a;
}

}  // namespace trike::wdet
