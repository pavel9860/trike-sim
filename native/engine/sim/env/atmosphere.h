// International Standard Atmosphere (U.S. Standard Atmosphere 1976 / ISO 2533, to 32 km) with a temperature
// offset, altimetry (QNH/QFE) and airspeed conversions. SI units; z = geometric height MSL, h = geopotential.
// NOTE: do not include this from a header whose users declare their own `isa()` (tests/power does): include
// it from .cpp files there.
#pragma once
#include "core/math.h"

namespace trike {

namespace isa_const {
constexpr double kR = 287.05287;           // gas constant of dry air [J/(kg K)]
constexpr double kGamma = 1.4;             // ratio of specific heats
constexpr double kEarthRadius = 6356766.0; // US76 effective radius [m]
constexpr double kT0 = 288.15;             // [K]
constexpr double kP0 = 101325.0;           // [Pa]
constexpr double kRho0 = kP0 / (kR * kT0); // 1.225 kg/m^3
constexpr double kSutherlandBeta = 1.458e-6; // [kg/(m s K^0.5)]
constexpr double kSutherlandS = 110.4;       // [K]
}  // namespace isa_const

struct AtmosphereState {
    double h{0.0};                     // geopotential height [m]
    double T{isa_const::kT0};          // static temperature [K]
    double p{isa_const::kP0};          // static pressure [Pa]
    double rho{isa_const::kRho0};      // density [kg/m^3]
    double a{340.29398803};            // speed of sound [m/s]
    double mu{1.7894e-5};              // dynamic viscosity [Pa s]
};

constexpr double geopotentialFromGeometric(double z) {
    return isa_const::kEarthRadius * z / (isa_const::kEarthRadius + z);
}
constexpr double geometricFromGeopotential(double h) {
    return isa_const::kEarthRadius * h / (isa_const::kEarthRadius - h);
}

// Standard temperature at geopotential height h [K].
double isaTemperature(double h);
// Standard atmosphere at geometric height z, with a uniform temperature offset dT; pressure is hydrostatic in the
// offset column and equals 101325 Pa at sea level.
AtmosphereState isa(double z, double dT = 0.0);
// Column anchored so that the pressure at fieldElev equals qfe.
AtmosphereState atmosphere(double z, double dT, double qfe, double fieldElev);
// Station pressure at a field of elevation elev [m] for altimeter setting qnh [Pa] (ISA altimeter relation).
double qfeFromQnh(double qnh, double elev);
// Geopotential height in the standard atmosphere at which pressure p occurs [m].
double pressureAltitude(double p);

// Calibrated airspeed by the subsonic isentropic pitot relation, and its inverse.
double casFromTas(double tas, const AtmosphereState& s);
double tasFromCas(double cas, const AtmosphereState& s);
inline double easFromTas(double tas, double rho) { return tas * std::sqrt(rho / isa_const::kRho0); }
inline double tasFromEas(double eas, double rho) { return eas * std::sqrt(isa_const::kRho0 / rho); }

}  // namespace trike
