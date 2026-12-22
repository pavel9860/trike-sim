// Blade-element / momentum propeller with a 1-D coefficient table for real-time use.
// Inflow solution follows the single-residual idea of Ning (2014, Wind Energy 17) rewritten for a propeller, so it
// stays bracketed from static thrust to a stopped or windmilling blade. Prandtl tip/hub loss; Snel et al. (1994)
// form of rotational stall delay. No compressibility or Reynolds dependence, so the coefficients depend only on the
// advance angle psi = atan(v / (0.75 omega R)).
#pragma once
#include <array>
#include <cmath>

namespace trike {

struct PropLoads {
    double thrust{0.0};  // [N], negative = drag
    double torque{0.0};  // [Nm], positive = resisting rotation, negative = driving (windmill)
};

// Section model (Clark Y family). Values are fitted to NACA TR-640 full-scale C_T/C_P (see tests/power) [low].
struct SectionPolar {
    double liftSlope{5.328};     // [1/rad]
    double alpha0Deg{-2.486};    // zero-lift angle at t/c = 0.09
    double alpha0PerTc{-5.0};    // [deg per unit t/c]
    double clMax{0.85};          // 2-D value; rotation adds to it (stallDelay)
    double stallWidthDeg{1.5};
    double cd0{0.0064};
    double cdRise{0.020};        // profile drag growth with (cl - clDesign)^2
    double clDesign{0.423};
    double flatPlateCl{1.225};   // post-stall lift scale
    double cd90{2.2};            // broadside drag coefficient
    double stallDelay{6.31};     // Snel-form factor on (c/r)^2
};

constexpr int kPropStations = 10;

struct PropSpec {
    double radius{0.86};       // [m]
    double hubRatio{0.20};     // r/R where the lifting blade starts
    int blades{3};
    double tipPitchDeg{11.0};  // ground-adjustable blade angle at the tip
    int nGeom{0};              // number of valid geometry stations below
    std::array<double, kPropStations> x{};         // r/R
    std::array<double, kPropStations> chordR{};    // chord / R
    std::array<double, kPropStations> twistDeg{};  // blade angle minus tip blade angle
    std::array<double, kPropStations> tc{};        // thickness / chord
    double inertia{0.62};      // rotating assembly about the prop axis [kg m^2] [low]
    bool legacy{false};        // first-release thin-aerofoil section model (kept for the validation comparison)
    SectionPolar polar{};
};

// NACA 5868-9 (Clark Y, 3 blades, 10 ft) at the given blade angle at 0.75R; planform digitised by eye [low].
PropSpec nacaTr640Prop(double beta75Deg);
// Warp Drive style ground-adjustable 3-blade at the given tip angle; planform estimated [low].
PropSpec warpDriveProp(double diameter, double tipPitchDeg, double chordScale, double twistDesignDeg);
void setLegacyPolar(PropSpec& s);

class Propeller {
public:
    static constexpr int kTable = 768;
    void init(const PropSpec& s);  // builds the table (a few ms)
    // Geometry only: enough for solve(), used while adjusting the pitch.
    void setGeometry(const PropSpec& s) { spec_ = s; geometry(); }
    // Table lookup; omega [rad/s] >= 0, v = axial airspeed [m/s] (clamped to >= 0), rho [kg/m^3].
    PropLoads eval(double omega, double v, double rho) const;
    // Direct blade-element solution (slow; initialisation and validation).
    PropLoads solve(double omega, double v, double rho) const;
    const PropSpec& spec() const { return spec_; }
    double area() const { return 3.14159265358979323846 * spec_.radius * spec_.radius; }

private:
    static constexpr int kElements = 20;
    struct Element { double r, dr, theta, chord, tc; };
    PropSpec spec_{};
    std::array<Element, kElements> el_{};
    std::array<double, kTable + 1> ct_{}, cq_{};
    void geometry();
};

}  // namespace trike
