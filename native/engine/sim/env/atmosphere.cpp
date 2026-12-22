// US Standard Atmosphere 1976 layer equations.
#include "sim/env/atmosphere.h"

namespace trike {
namespace {

using namespace isa_const;

struct Layer {
    double hb, tb, lapse;  // base geopotential height [m], base temperature [K], dT/dh [K/m]
};
constexpr Layer kLayers[] = {{0.0, 288.15, -0.0065}, {11000.0, 216.65, 0.0}, {20000.0, 216.65, 0.001}};
constexpr int kLayerCount = 3;

// p(h) / p(layer base) inside one layer, offset column.
double layerRatio(const Layer& l, double h, double dT) {
    const double tb = l.tb + dT;
    if (l.lapse == 0.0) return std::exp(-kG0 * (h - l.hb) / (kR * tb));
    return std::pow((tb + l.lapse * (h - l.hb)) / tb, -kG0 / (kR * l.lapse));
}

int layerIndex(double h) {
    int i = 0;
    while (i + 1 < kLayerCount && h >= kLayers[i + 1].hb) ++i;
    return i;
}

double pressureAt(double h, double dT) {
    const int top = layerIndex(h);
    double p = kP0;
    for (int i = 0; i < top; ++i) p *= layerRatio(kLayers[i], kLayers[i + 1].hb, dT);
    return p * layerRatio(kLayers[top], h, dT);
}

AtmosphereState stateFrom(double h, double dT, double p) {
    AtmosphereState s;
    s.h = h;
    s.T = isaTemperature(h) + dT;
    s.p = p;
    s.rho = p / (kR * s.T);
    const double sqrtT = std::sqrt(s.T);
    s.a = std::sqrt(kGamma * kR) * sqrtT;
    s.mu = kSutherlandBeta * s.T * sqrtT / (s.T + kSutherlandS);
    return s;
}

}  // namespace

double isaTemperature(double h) {
    const Layer& l = kLayers[layerIndex(h)];
    return l.tb + l.lapse * (h - l.hb);
}

AtmosphereState isa(double z, double dT) {
    const double h = geopotentialFromGeometric(z);
    return stateFrom(h, dT, pressureAt(h, dT));
}

AtmosphereState atmosphere(double z, double dT, double qfe, double fieldElev) {
    const double h = geopotentialFromGeometric(z);
    const double hf = geopotentialFromGeometric(fieldElev);
    return stateFrom(h, dT, qfe * (pressureAt(h, dT) / pressureAt(hf, dT)));
}

double qfeFromQnh(double qnh, double elev) {
    return pressureAt(geopotentialFromGeometric(elev) + pressureAltitude(qnh), 0.0);
}

double pressureAltitude(double p) {
    int i = 0;
    double pb = kP0;
    while (i + 1 < kLayerCount) {
        const double pt = pb * layerRatio(kLayers[i], kLayers[i + 1].hb, 0.0);
        if (p > pt) break;
        pb = pt;
        ++i;
    }
    const Layer& l = kLayers[i];
    if (l.lapse == 0.0) return l.hb - kR * l.tb / kG0 * std::log(p / pb);
    return l.hb + l.tb / l.lapse * (std::pow(p / pb, -kR * l.lapse / kG0) - 1.0);
}

double casFromTas(double tas, const AtmosphereState& s) {
    const double m = tas / s.a;
    const double qc = s.p * (std::pow(1.0 + 0.2 * m * m, 3.5) - 1.0);
    const double a0 = std::sqrt(kGamma * kR * kT0);
    const double k = a0 * std::sqrt(5.0 * (std::pow(qc / kP0 + 1.0, 2.0 / 7.0) - 1.0));
    return tas < 0.0 ? -k : k;
}

double tasFromCas(double cas, const AtmosphereState& s) {
    const double a0 = std::sqrt(kGamma * kR * kT0);
    const double c = cas / a0;
    const double qc = kP0 * (std::pow(1.0 + 0.2 * c * c, 3.5) - 1.0);
    const double v = s.a * std::sqrt(5.0 * (std::pow(qc / s.p + 1.0, 2.0 / 7.0) - 1.0));
    return cas < 0.0 ? -v : v;
}

}  // namespace trike
