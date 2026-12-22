// FDM validation against P&M Quik GT450 (Rotax 912 UL) Operator's Manual Iss. 2.1 data (docs/physics/fdm.md §8).
#include "doctest/doctest.h"
#include "fdm_util.h"

using namespace fdmtest;

namespace {
struct Level {
    double t0{0.5}, integ{0};
    void apply(const Aircraft& a, ControlInput& c) {
        const double vs = a.telemetry().vs;
        integ = clamp(integ + vs * kDt, -20.0, 20.0);
        c.throttle = clamp(t0 - 0.08 * vs - 0.02 * integ, 0.0, 1.0);
    }
};

// Hands-off pitch (bar free, trim bungee only), wings held level, throttle for level flight: mean IAS.
double handsOffTrimIas(double mass, double trim, double* alphaOut = nullptr, double* thrOut = nullptr) {
    Sim s;
    s.a.initInFlight(quikGT450Loaded(EngineType::Rotax912UL, mass), {0, 0, -300}, 0.0, trim, s.terrain, 11, 4600);
    s.c.trim = trim;
    s.c.handsOffPitch = true;
    s.usePilot = true;
    s.pilot.holdIas = false;
    Level lv;
    double sum = 0, sa = 0, st = 0;
    int n = 0;
    for (int k = 0; k < 240 * 180; ++k) {
        lv.apply(s.a, s.c);
        s.step();
        if (k >= 240 * 120) { sum += s.a.telemetry().ias; sa += s.a.telemetry().alpha; st += s.c.throttle; ++n; }
    }
    if (alphaOut) *alphaOut = sa / n;
    if (thrOut) *thrOut = st / n;
    return sum / n;
}
}  // namespace

TEST_CASE("fdm (a): hands-off trimmed level flight speed, mid weight 360 kg") {
    // GT450 OM 3.8 / 2.12 / 8: fast trim 73-80 mph, slow trim 47-55 mph, mid trim (take-off placard, stall practice) ~65 mph
    double al, th;
    const double vf = handsOffTrimIas(360.0, 0.0, &al, &th) / kMph;
    std::printf("[trim] fast (no bungee): %.1f mph (alpha %.1f deg, throttle %.2f)\n", vf, al / kDeg, th);
    const double vm = handsOffTrimIas(360.0, 0.5, &al, &th) / kMph;
    std::printf("[trim] mid trim:         %.1f mph (alpha %.1f deg, throttle %.2f)\n", vm, al / kDeg, th);
    const double vs = handsOffTrimIas(360.0, 1.0, &al, &th) / kMph;
    std::printf("[trim] slow (full bungee): %.1f mph (alpha %.1f deg, throttle %.2f)\n", vs, al / kDeg, th);
    CHECK(vf == doctest::Approx(76.5).epsilon(0.05));
    CHECK(vm == doctest::Approx(65.0).epsilon(0.05));
    CHECK(vs >= 47.0 * 0.95);  // OM slow-trim band 47-55 mph (power on, thrust line below the CG raises it)
    CHECK(vs <= 55.0 * 1.05);
}

TEST_CASE("fdm (b): 1-g stall speed at MTOW, power off, 1 kt/s deceleration") {
    // OM 3.8: stall 38 mph IAS power off at MAUW. The rigid-wing model reaches its minimum speed with the bar at the
    // forward travel limit (the wing mushes, as flex wings typically do); an abrupt push stalls it (event check).
    Sim s;
    s.a.initInFlight(quikGT450Loaded(EngineType::Rotax912UL, 450.0), {0, 0, -1500}, 0.0, 0.5, s.terrain, 13, 0);
    s.c.ignA = s.c.ignB = false;
    s.c.trim = 0.5;
    s.usePilot = true;
    s.pilot.iasTarget = s.a.telemetry().ias;
    double vmin = 1e9, barMax = 0;
    for (int k = 0; k < 240 * 70; ++k) {
        s.pilot.iasTarget = std::fmax(s.pilot.iasTarget - kKt * kDt, 12.0);
        s.step();
        const Telemetry& t = s.a.telemetry();
        if (k > 240 * 5) vmin = std::fmin(vmin, t.ias);
        barMax = std::fmax(barMax, t.barForcePitch);
    }
    std::printf("[stall] MTOW power off: min IAS %.1f mph (POH 38), alpha %.1f deg, CL %.2f, push force %.0f N, stall event %s\n",
                vmin / kMph, s.a.telemetry().alpha / kDeg, s.a.telemetry().cl, barMax,
                (s.a.telemetry().eventsLatched & kEvStall) ? "yes" : "no");
    CHECK(vmin / kMph == doctest::Approx(38.0).epsilon(0.05));
    // abrupt full push from slow flight: dynamic stall break
    Sim d;
    d.a.initInFlight(quikGT450Loaded(EngineType::Rotax912UL, 450.0), {0, 0, -1500}, 0.0, 1.0, d.terrain, 13, 0);
    d.c.ignA = d.c.ignB = false;
    d.c.trim = 1.0;
    d.c.barPitch = 1.0;
    double aMax = 0;
    for (int k = 0; k < 240 * 15; ++k) { d.step(); aMax = std::fmax(aMax, d.a.telemetry().alpha); }
    std::printf("[stall] abrupt full push from slow trim: max alpha %.1f deg, stall event %s\n", aMax / kDeg,
                (d.a.telemetry().eventsLatched & kEvStall) ? "yes" : "no");
    CHECK((d.a.telemetry().eventsLatched & kEvStall) != 0);
}

TEST_CASE("fdm (c): best steady climb rate at MTOW, full throttle, ISA SL") {
    // OM 3.8: 826 fpm at 55 mph, 450 kg, ISA sea level (912 UL)
    double best = 0, vBest = 0;
    for (double v = 45.0; v <= 67.5; v += 2.5) {
        Sim s;
        s.a.initInFlight(quikGT450Loaded(EngineType::Rotax912UL, 450.0), {0, 0, -150}, 0.0, 0.5, s.terrain, 17, 5000);
        s.c.throttle = 1.0;
        s.usePilot = true;
        s.pilot.iasTarget = v * kMph;
        s.run(40.0);
        const double h0 = -s.a.state().posNed.z;
        s.run(10.0);
        const double h1 = -s.a.state().posNed.z;
        const double roc = (h1 - h0) / 10.0;
        std::printf("[climb] %.1f mph: %.0f fpm (rpm %.0f, thrust %.0f N, h %.0f m)\n", v, roc / kFpm, s.a.telemetry().power.rpm,
                    s.a.telemetry().thrust, h1);
        if (roc > best) { best = roc; vBest = v; }
    }
    std::printf("[climb] best %.0f fpm at %.1f mph (POH 826 fpm at 55 mph)\n", best / kFpm, vBest);
    CHECK(best / kFpm == doctest::Approx(826.0).epsilon(0.15));
    CHECK(vBest == doctest::Approx(55.0).epsilon(0.15));
}

TEST_CASE("fdm (d): power-off glide ratio at MTOW") {
    // OM 3.8 / 8: 8:1 at 47 mph, sink 517 fpm, engine off. Quik range 8:1 to 10:1.
    Sim s;
    s.a.initInFlight(quikGT450Loaded(EngineType::Rotax912UL, 450.0), {0, 0, -1200}, 0.0, 0.5, s.terrain, 19, 0);
    s.c.ignA = s.c.ignB = false;
    s.usePilot = true;
    s.pilot.iasTarget = 47.0 * kMph;
    s.run(60.0);
    const Vec3 p0 = s.a.state().posNed;
    s.run(30.0);
    const Vec3 p1 = s.a.state().posNed;
    const double dist = std::hypot(p1.x - p0.x, p1.y - p0.y), dh = p1.z - p0.z;
    const double ld = dist / dh;
    std::printf("[glide] L/D %.2f, sink %.0f fpm at %.1f mph IAS (POH 8:1, 517 fpm at 47 mph)\n", ld, dh / 30.0 / kFpm,
                s.a.telemetry().ias / kMph);
    CHECK(ld == doctest::Approx(8.0).epsilon(0.10));
    CHECK(dh / 30.0 / kFpm == doctest::Approx(517.0).epsilon(0.15));
}

TEST_CASE("fdm (e): 30-30 deg roll reversal at 1.3 Vs, MTOW") {
    // OM 8.1: reversing a 30 deg roll at 1.3 Vs fully loaded takes approx. 3.5 s; CAP 482 S147: within 5 s.
    Sim s;
    s.a.initInFlight(quikGT450Loaded(EngineType::Rotax912UL, 450.0), {0, 0, -800}, 0.0, 0.5, s.terrain, 23, 5000);
    s.c.throttle = 0.75;
    s.usePilot = true;
    s.pilot.iasTarget = 1.3 * 38.0 * kMph;
    s.pilot.bankTarget = -30.0 * kDeg;
    s.run(30.0);
    s.pilot.holdBank = false;
    s.c.barRoll = -1.0;  // bar fully left: roll right
    double tA = -1, tB = -1, pmax = 0;
    for (int k = 0; k < 240 * 10; ++k) {
        s.step();
        const double phi = wingRoll(s.a);
        pmax = std::fmax(pmax, s.a.state().omegaWing.x);
        if (tA < 0 && phi > -30.0 * kDeg + 1e-9 && k > 0) tA = k * kDt;
        if (tA >= 0 && tB < 0 && phi >= 30.0 * kDeg) tB = k * kDt;
    }
    const double t = tB - tA;
    std::printf("[roll] 30-30 reversal %.2f s at %.1f mph (POH ~3.5 s), peak roll rate %.1f deg/s, bar force %.0f N\n", t,
                s.pilot.iasTarget / kMph, pmax / kDeg, s.a.telemetry().barForceRoll);
    CHECK(tB > 0.0);
    CHECK(t == doctest::Approx(3.5).epsilon(0.30));
    CHECK(t < 5.0);
    // OM 8.1: approx. 2 s at Vne. Reported; must at least meet CAP 482 S147 (5 s).
    Sim f;
    f.a.initInFlight(quikGT450Loaded(EngineType::Rotax912UL, 450.0), {0, 0, -800}, 0.0, 0.0, f.terrain, 23, 5000);
    f.c.throttle = 0.9;
    f.c.trim = 0.0;
    f.usePilot = true;
    f.pilot.iasTarget = 95.0 * kMph;
    f.pilot.bankTarget = -30.0 * kDeg;
    f.run(30.0);
    const double vF = f.a.telemetry().ias;
    f.pilot.holdBank = false;
    f.c.barRoll = -1.0;
    double fA = -1, fB = -1;
    for (int k = 0; k < 240 * 10; ++k) {
        f.step();
        const double phi = wingRoll(f.a);
        if (fA < 0 && phi > -30.0 * kDeg) fA = k * kDt;
        if (fA >= 0 && fB < 0 && phi >= 30.0 * kDeg) fB = k * kDt;
    }
    std::printf("[roll] 30-30 reversal %.2f s at %.1f mph (POH ~2 s at Vne 110 mph)\n", fB - fA, vF / kMph);
    CHECK(fB > 0.0);
    CHECK(fB - fA < 5.0);
}
