// (f) Longitudinal dynamic stability: phugoid vs Lanchester (T = pi sqrt2 V/g, zeta ~ 1/(sqrt2 L/D)), carriage pendulum /
// short-period mode from the relative pitch angle, spiral mode reported (docs/physics/fdm.md §8).
#include <vector>

#include "doctest/doctest.h"
#include "fdm_util.h"

using namespace fdmtest;

namespace {
struct Osc { double period{0}, zeta{0}; int peaks{0}; };

// Period and damping from successive maxima of x(t) about its final mean (min spacing `gap` samples).
Osc analyse(const std::vector<double>& x, int gap) {
    Osc o;
    double mean = 0;
    const size_t n = x.size();
    for (size_t i = n / 2; i < n; ++i) mean += x[i];
    mean /= static_cast<double>(n - n / 2);
    std::vector<size_t> pk;
    for (size_t i = static_cast<size_t>(gap); i + static_cast<size_t>(gap) < n; ++i) {
        bool m = true;
        for (int j = -gap; j <= gap && m; ++j) m = x[i + static_cast<size_t>(static_cast<long>(j))] <= x[i];
        if (m && (pk.empty() || i - pk.back() > static_cast<size_t>(gap))) pk.push_back(i);
    }
    o.peaks = static_cast<int>(pk.size());
    if (pk.size() < 3) return o;
    o.period = static_cast<double>(pk[2] - pk[0]) * kDt / 2.0;
    const double r = (x[pk[2]] - mean) / (x[pk[0]] - mean);
    const double ld = r > 0 ? std::log(1.0 / r) / 2.0 : 0.0;
    o.zeta = ld / std::sqrt(4.0 * kPi * kPi + ld * ld);
    return o;
}
}  // namespace

TEST_CASE("fdm (f): phugoid and carriage-pendulum modes, hands-off glide, 360 kg mid trim") {
    Sim s;
    s.a.initInFlight(quikGT450Loaded(EngineType::Rotax912UL, 360.0), {0, 0, -2500}, 0.0, 0.5, s.terrain, 3, 0);
    s.c.ignA = s.c.ignB = false;
    s.c.handsOffPitch = true;
    s.usePilot = true;
    s.pilot.holdIas = false;
    s.run(60.0);
    Aircraft::X x = s.a.rawState();
    x.vH = x.vH * 1.08;  // +8 % speed disturbance
    s.a.setRawState(x);
    std::vector<double> v, pr;
    double ld = 0;
    int nld = 0;
    for (int k = 0; k < 240 * 120; ++k) {
        s.step();
        v.push_back(s.a.telemetry().tas);
        pr.push_back(s.a.rawState().pr);
        if (k > 240 * 60) { ld += s.a.telemetry().gs / std::fmax(-s.a.telemetry().vs, 0.1); ++nld; }
    }
    const Osc ph = analyse(v, 480);
    const std::vector<double> prs(pr.begin(), pr.begin() + 240 * 10);
    const Osc sp = analyse(prs, 60);
    double vm = 0;
    for (size_t i = v.size() / 2; i < v.size(); ++i) vm += v[i];
    vm /= static_cast<double>(v.size() - v.size() / 2);
    const double tL = kPi * std::sqrt(2.0) * vm / kG0;
    const double lD = ld / nld, zL = 1.0 / (std::sqrt(2.0) * lD);
    std::printf("[stability] phugoid T %.1f s (Lanchester %.1f s at %.1f m/s), zeta %.3f (Lanchester %.3f at L/D %.1f)\n", ph.period,
                tL, vm, ph.zeta, zL, lD);
    std::printf("[stability] carriage pendulum / short period (relative pitch): T %.2f s, zeta %.2f (rigid pendulum 2pi sqrt(l/g) "
                "= %.2f s)\n", sp.period, sp.zeta, 2.0 * kPi * std::sqrt(s.a.spec().carriage.cg.z / kG0));
    REQUIRE(ph.peaks >= 3);
    CHECK(ph.period > 0.8 * tL);
    CHECK(ph.period < 1.5 * tL);
    CHECK(ph.zeta > 0.0);
    CHECK(ph.zeta < 0.5);
    REQUIRE(sp.peaks >= 3);
    CHECK(sp.zeta > 0.02);
}

TEST_CASE("fdm (f): spiral mode, bar released at 15 deg bank, 912 power for level flight") {
    // Reported only (no accessible GT450 spiral data); must not diverge to a spiral dive within 20 s.
    Sim s;
    s.a.initInFlight(quikGT450Loaded(EngineType::Rotax912UL, 360.0), {0, 0, -1500}, 0.0, 0.5, s.terrain, 9, 4600);
    s.c.throttle = 0.49;
    s.usePilot = true;
    s.pilot.holdIas = false;
    s.pilot.bankTarget = 15.0 * kDeg;
    s.run(20.0);
    s.usePilot = false;
    s.c.handsOff = true;
    s.c.barRoll = 0.0;
    const double phi0 = wingRoll(s.a);
    s.run(10.0);
    const double phi1 = wingRoll(s.a);
    s.run(10.0);
    const double phi2 = wingRoll(s.a);
    std::printf("[stability] spiral: bank %.1f -> %.1f (10 s) -> %.1f deg (20 s) hands off\n", phi0 / kDeg, phi1 / kDeg, phi2 / kDeg);
    CHECK(std::fabs(phi2) < 80.0 * kDeg);
    CHECK_FALSE(s.a.telemetry().crashed);
}
