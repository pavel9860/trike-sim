// Powerplant validation against Rotax operator data, aircraft POH and momentum theory (docs/physics/power.md).
#include "doctest/doctest.h"
#include "core/math.h"
#include "sim/power/powerplant.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <initializer_list>

using namespace trike;

namespace {
constexpr double kRpm = 2.0 * kPi / 60.0;
constexpr double kDt = 1.0 / 240.0;

AirData isa(double h, double dT = 0.0) {
    const double Ts = 288.15 - 0.0065 * h;
    const double p = 101325.0 * std::pow(Ts / 288.15, 5.255877);
    const double T = Ts + dT;
    return {p / (287.05287 * T), T, p};
}

struct Plant {
    Powerplant pp;
    explicit Plant(EngineType t, uint64_t seed = 1) { pp.init(t, seed); }
};

double runMean(Powerplant& pp, const PowerInput& in, double v, const AirData& a, double settle, double avg, double* sd = nullptr) {
    for (int k = 0; k < static_cast<int>(settle / kDt); ++k) pp.step(kDt, in, v, a);
    const int n = static_cast<int>(avg / kDt);
    double s = 0, s2 = 0;
    for (int k = 0; k < n; ++k) {
        const double r = pp.step(kDt, in, v, a).rpm;
        s += r;
        s2 += r * r;
    }
    const double m = s / n;
    if (sd) *sd = std::sqrt(std::fmax(s2 / n - m * m, 0.0));
    return m;
}
}  // namespace

TEST_CASE("power: WOT brake power and torque match the Rotax operator's manuals (ISA SL)") {
    for (int e = 0; e < 2; ++e) {
        const EngineType t = e == 0 ? EngineType::Rotax912UL : EngineType::Rotax582;
        Plant p(t);
        const EngineModel& m = p.pp.engine();
        auto pw = [&](double rpm) { return m.fullThrottleTorque(rpm, kIsaSeaLevel) * rpm * kRpm / 1000.0; };
        if (e == 0) {
            CHECK(pw(5800) == doctest::Approx(59.6).epsilon(0.03));  // OM-912 Ed.4: take-off 59.6 kW
            CHECK(pw(5500) == doctest::Approx(58.0).epsilon(0.03));  // max continuous 58.0 kW
            CHECK(m.fullThrottleTorque(4800, kIsaSeaLevel) == doctest::Approx(103.0).epsilon(0.03));  // data sheet
            std::printf("[912] P(5800)=%.2f kW P(5500)=%.2f kW Qmax=%.1f Nm\n", pw(5800), pw(5500),
                        m.fullThrottleTorque(4800, kIsaSeaLevel));
        } else {
            CHECK(pw(6500) == doctest::Approx(48.0).epsilon(0.03));  // OM-582: 48 kW
            CHECK(pw(6800) == doctest::Approx(48.0).epsilon(0.03));  // data sheet: max 6800 (48 kW)
            CHECK(m.fullThrottleTorque(6000, kIsaSeaLevel) == doctest::Approx(75.0).epsilon(0.03));
            std::printf("[582] P(6500)=%.2f kW P(6800)=%.2f kW Qmax=%.1f Nm\n", pw(6500), pw(6800),
                        m.fullThrottleTorque(6000, kIsaSeaLevel));
        }
    }
}

TEST_CASE("power: static full-throttle rpm on the ground (ISA SL)") {
    Plant a(EngineType::Rotax912UL), b(EngineType::Rotax582);
    const double s912 = a.pp.steadyRpm(1.0, 3, 0.0, kIsaSeaLevel);
    const double s582 = b.pp.steadyRpm(1.0, 3, 0.0, kIsaSeaLevel);
    // P&M Quik Operator's Manual Iss. 6: 912UL static 5100 (min 4900); 582/48 static 6400 (min 6100).
    CHECK(s912 == doctest::Approx(5100.0).epsilon(0.03));
    CHECK(s582 == doctest::Approx(6400.0).epsilon(0.03));
    // Same, by time integration (warm engine, noise on).
    a.pp.startRunningWarm(4000, kIsaSeaLevel);
    const double dyn = runMean(a.pp, {1.0, true, true, false}, 0.0, kIsaSeaLevel, 15.0, 5.0);
    CHECK(dyn == doctest::Approx(5100.0).epsilon(0.03));
    // Documented ground-adjust setting (Warp Drive 1.72 m, 11 deg at tip) predicts static rpm independently of the
    // calibration; Warp Drive manual: static 400-500 rpm below the 5800 maximum; Quik: min 4900.
    PowerplantConfig c = defaultConfig(EngineType::Rotax912UL);
    c.staticRpmTarget = 0.0;
    Powerplant d;
    d.init(c, 1);
    const double sDoc = d.steadyRpm(1.0, 3, 0.0, kIsaSeaLevel);
    CHECK(sDoc >= 4900.0);
    CHECK(sDoc <= 5400.0 * 1.03);
    std::printf("[static] 912 %.0f rpm (dynamic %.0f), calibrated tip pitch %.2f deg (documented %.1f deg -> %.0f rpm); 582 %.0f rpm, "
                "tip %.2f deg (documented %.1f)\n",
                s912, dyn, a.pp.prop().spec().tipPitchDeg, a.pp.documentedTipPitchDeg(), sDoc, s582,
                b.pp.prop().spec().tipPitchDeg, b.pp.documentedTipPitchDeg());
    CHECK(std::fabs(a.pp.prop().spec().tipPitchDeg - a.pp.documentedTipPitchDeg()) < 3.0);
    CHECK(std::fabs(b.pp.prop().spec().tipPitchDeg - b.pp.documentedTipPitchDeg()) < 3.0);
}

TEST_CASE("power: static thrust and momentum-theory sanity") {
    for (int e = 0; e < 2; ++e) {
        Plant p(e == 0 ? EngineType::Rotax912UL : EngineType::Rotax582);
        const double rpm = p.pp.steadyRpm(1.0, 3, 0.0, kIsaSeaLevel);
        const double w = rpm * kRpm / p.pp.engine().spec().gearRatio;
        const PropLoads l = p.pp.prop().eval(w, 0.0, 1.225);
        const double P = l.torque * w;
        const double fm = std::pow(l.thrust, 1.5) / (P * std::sqrt(2.0 * 1.225 * p.pp.prop().area()));
        std::printf("[thrust] %s static T=%.0f N (%.0f kgf) P=%.1f kW FM=%.3f\n", e == 0 ? "912" : "582", l.thrust,
                    l.thrust / 9.80665, P / 1000.0, fm);
        CHECK(fm < 1.0);   // actuator-disc limit
        CHECK(fm > 0.45);  // installed fixed-pitch props, Airmaster 2013 data (912S: FM 0.46..0.56)
        CHECK(fm < 0.71);  // NACA TR-640 5868-9 at 15 deg, J = 0 (Figs. 9, 11): FM 0.71 for a clean nacelle installation
        if (e == 0) {      // 80 hp, 1.72 m: band from Airmaster 912S/1.73 m data scaled to 80 hp (see power.md)
            CHECK(l.thrust > 1500.0);
            CHECK(l.thrust < 2300.0);
        }
        // Propulsive efficiency never exceeds the ideal (momentum) efficiency.
        for (double v = 5.0; v <= 45.0; v += 5.0) {
            const PropLoads f = p.pp.prop().eval(w, v, 1.225);
            if (f.thrust <= 0.0) continue;
            const double eta = f.thrust * v / (f.torque * w);
            const double tc = f.thrust / (0.5 * 1.225 * v * v * p.pp.prop().area());
            const double etaIdeal = 2.0 / (1.0 + std::sqrt(1.0 + tc));
            CHECK(eta < etaIdeal);
            CHECK(eta > 0.0);
        }
    }
}

TEST_CASE("power: table matches the direct blade-element solution") {
    Plant p(EngineType::Rotax912UL);
    const Propeller& pr = p.pp.prop();
    double worst = 0;
    for (double v = 0.0; v <= 50.0; v += 3.7) {
        for (double w = 50.0; w <= 300.0; w += 37.0) {
            const PropLoads a = pr.eval(w, v, 1.1), b = pr.solve(w, v, 1.1);
            const double qs = 0.5 * 1.1 * (v * v + 0.49 * w * w * 0.86 * 0.86) * pr.area();
            worst = std::fmax(worst, std::fabs(a.thrust - b.thrust) / qs);
            worst = std::fmax(worst, std::fabs(a.torque - b.torque) / (qs * 0.86));
        }
    }
    std::printf("[table] max |dCT*|,|dCQ*| = %.2e\n", worst);
    CHECK(worst < 2e-3);
}

TEST_CASE("power: full throttle rpm rises with airspeed from the static value; thrust falls (0..35 m/s)") {
    for (int e = 0; e < 2; ++e) {
        Plant p(e == 0 ? EngineType::Rotax912UL : EngineType::Rotax582);
        double lastR = 0, lastT = 1e9;
        std::printf("[speed] %s:", e == 0 ? "912" : "582");
        for (double v = 0.0; v <= 45.0 + 1e-9; v += 1.0) {
            const double r = p.pp.steadyRpm(1.0, 3, v, kIsaSeaLevel);
            const double T = p.pp.prop().eval(r * kRpm / p.pp.engine().spec().gearRatio, v, 1.225).thrust;
            if (std::fmod(v, 5.0) < 1e-9) std::printf(" %.0f:%.0f/%.0fN", v, r, T);
            if (v > 0.0 && v <= 35.0 + 1e-9) CHECK(r > lastR);
            // Below J = 0.1 (6 m/s) C_T is nearly flat (NACA TR-640 Fig. 9: -1.3 % at 20 deg, -1.7 % at 25 deg) and the
            // rpm rise offsets it, so thrust may stay level within 0.2 %; strictly falling above.
            if (v > 0.0) CHECK(T < lastT * (v < 6.0 ? 1.002 : 1.0));
            lastR = r;
            lastT = T;
        }
        std::printf("\n");
    }
}

TEST_CASE("power: 912 take-off rpm meets SL-912-016; WOT level flight stays within the 5800 rpm limit") {
    // SL-912-016 (28 Jul 2009) 3.1.3: fixed-pitch props "set so that the take off rpm is above 5200 rpm (WOT)".
    // P&M Quik GT450 manual iss. 2.1 (same Warp Drive 1.72 m prop, static 5100): 8.4 unstick "around 40mph"; 912UL
    // take-off max 5800 rpm (5 min), VNE 110 mph.
    Plant p(EngineType::Rotax912UL), q(EngineType::Rotax582);
    const double vLof = 40.0 * 0.44704;
    const double rLof = p.pp.steadyRpm(1.0, 3, vLof, kIsaSeaLevel);
    CHECK(rLof >= 5200.0);
    CHECK(p.pp.steadyRpm(1.0, 3, 20.0, kIsaSeaLevel) >= 5200.0);
    // Drag polar from the same manual: climb 826 ft/min (912, MAUW 450 kg) at Vy 55 mph gives D = T - W*ROC/V;
    // induced drag with span 9.3 m, e = 0.75 [low]; same for the 582 (520 ft/min). CD0*S = mean of the two estimates.
    const double W = 450.0 * 9.80665, b = 9.3, eOsw = 0.75, vy = 55.0 * 0.44704, vne = 110.0 * 0.44704, rho = 1.225;
    auto thrust = [&](Powerplant& pp, double v, double* rpm) {
        const double r = pp.steadyRpm(1.0, 3, v, kIsaSeaLevel);
        if (rpm) *rpm = r;
        return pp.prop().eval(r * kRpm / pp.engine().spec().gearRatio, v, rho).thrust;
    };
    auto induced = [&](double v) { return W * W / (0.5 * rho * v * v * kPi * b * b * eOsw); };
    const double q0 = 0.5 * rho * vy * vy;
    const double cds912 = (thrust(p.pp, vy, nullptr) - W * 826.0 * kFt / 60.0 / vy - induced(vy)) / q0;
    const double cds582 = (thrust(q.pp, vy, nullptr) - W * 520.0 * kFt / 60.0 / vy - induced(vy)) / q0;
    CHECK(cds582 == doctest::Approx(cds912).epsilon(0.25));
    const double cdS = 0.5 * (cds912 + cds582);
    auto drag = [&](double v, double c) { return 0.5 * rho * v * v * c + induced(v); };
    double vh = 0, rh = 0, vh912 = 0, rh912 = 0;
    for (double v = vy; v <= vne + 1e-9; v += 0.05) {
        double r = 0;
        const double T = thrust(p.pp, v, &r);
        if (T >= drag(v, cdS)) { vh = v; rh = r; }
        if (T >= drag(v, cds912)) { vh912 = v; rh912 = r; }
    }
    double rne = 0;
    const double tne = thrust(p.pp, vne, &rne);
    std::printf("[level] 912 WOT: lift-off %.1f m/s %.0f rpm; CD0*S %.3f (912 ROC) / %.3f (582 ROC) m2; Vh %.1f m/s at %.0f rpm "
                "(912-only drag: %.1f m/s, %.0f rpm); at VNE %.1f m/s T %.0f N < D %.0f N (rpm %.0f, dive only)\n",
                vLof, rLof, cds912, cds582, vh, rh, vh912, rh912, vne, tne, drag(vne, cds912), rne);
    CHECK(vh > vy);
    CHECK(vh < vne);
    CHECK(rh <= 5800.0);
    CHECK(rh912 <= 5800.0 * 1.01);  // drag estimate uncertainty: one estimate alone moves Vh rpm by 60 rpm
    CHECK(tne < drag(vne, cds912));  // level flight at VNE is not reachable at full throttle
}

TEST_CASE("power: blade-element model reproduces NACA TR-640 full-scale propeller C_T(J), C_P(J)") {
    // Hartman & Biermann, NACA TR-640 (1938), propeller 5868-9 (Clark Y, 3 blades, 10 ft), blade angle at 0.75R.
    // Digitised from Fig. 9 (C_T) and Fig. 11 (C_P), J = 0, 0.1, ...; J < 0.2 is faired (dashed) in the report.
    struct Curve { double beta; int n; double ct[13], cp[13]; };
    const Curve data[3] = {
        {15, 9, {.1411, .1303, .1177, .1012, .0835, .0649, .0459, .0256, .0035},
         {.0595, .0584, .0568, .0542, .0505, .0430, .0335, .0213, .0070}},
        {20, 11, {.1572, .1552, .1505, .1404, .1269, .1108, .0925, .0727, .0519, .0305, .0087},
         {.0892, .0893, .0880, .0864, .0835, .0810, .0745, .0628, .0490, .0330, .0110}},
        {25, 13, {.1607, .1579, .1557, .1541, .1520, .1464, .1351, .1191, .1009, .0808, .0602, .0392, .0178},
         {.148, .143, .137, .131, .126, .122, .118, .111, .101, .087, .070, .052, .031}}};
    const double n = 20.0, rho = 1.225;
    double worstT = 0, worstP = 0, worstLegacyP = 0;
    for (const Curve& c : data) {
        PropSpec s = nacaTr640Prop(c.beta);
        Propeller pr, legacy;
        pr.init(s);
        PropSpec sl = s;
        setLegacyPolar(sl);
        sl.nGeom = s.nGeom;  // legacy section model on the same blade form
        legacy.init(sl);
        const double D = 2.0 * s.radius;
        auto coef = [&](const Propeller& x, double J, double& ct, double& cp) {
            const PropLoads l = x.solve(2.0 * kPi * n, J * n * D, rho);
            ct = l.thrust / (rho * n * n * D * D * D * D);
            cp = 2.0 * kPi * l.torque / (rho * n * n * D * D * D * D * D);
        };
        double lastCp = 1e9;
        std::printf("[naca] %2.0f deg J: CT model/data CP model/data (legacy CP)\n", c.beta);
        for (int i = 0; i < c.n && i <= 6; ++i) {
            const double J = 0.1 * i;
            double ct = 0, cp = 0, ctl = 0, cpl = 0;
            coef(pr, J, ct, cp);
            coef(legacy, J, ctl, cpl);
            const double eT = ct / c.ct[i] - 1.0, eP = cp / c.cp[i] - 1.0;
            std::printf("       %.1f  %.4f/%.4f (%+5.1f%%)  %.4f/%.4f (%+5.1f%%)  (%.4f, %+5.1f%%)\n", J, ct, c.ct[i], 100 * eT, cp,
                        c.cp[i], 100 * eP, cpl, 100 * (cpl / c.cp[i] - 1.0));
            const double tol = J < 0.15 ? 0.10 : 0.07;
            CHECK(std::fabs(eT) < tol);
            CHECK(std::fabs(eP) < tol);
            if (c.beta < 22.0) CHECK(cp < lastCp * 1.005);  // data: C_P never rises with J at 15 and 20 deg
            lastCp = cp;
            worstT = std::fmax(worstT, std::fabs(eT));
            worstP = std::fmax(worstP, std::fabs(eP));
            worstLegacyP = std::fmax(worstLegacyP, std::fabs(cpl / c.cp[i] - 1.0));
        }
    }
    std::printf("[naca] J 0..0.6: max |dCT| %.1f%%, |dCP| %.1f%% (legacy section model |dCP| %.1f%%)\n", 100 * worstT,
                100 * worstP, 100 * worstLegacyP);
    CHECK(worstLegacyP > 0.2);  // the first-release section model fails the same comparison (docs/physics/power.md 3.2)
}

TEST_CASE("power: windmilling and stopped propeller produce drag") {
    Plant p(EngineType::Rotax912UL);
    const PropLoads stopped = p.pp.prop().eval(0.0, 30.0, 1.225);
    CHECK(stopped.thrust < 0.0);
    p.pp.startRunningWarm(3000, kIsaSeaLevel);
    PowerOutput o{};
    for (int k = 0; k < 240 * 30; ++k) o = p.pp.step(kDt, {0.0, false, false, false}, 40.0, kIsaSeaLevel);
    std::printf("[windmill] 912 ign off at 40 m/s: rpm=%.0f thrust=%.0f N Qaero=%.1f state=%d\n", o.rpm, o.thrust,
                o.propAeroTorque, static_cast<int>(o.state));
    CHECK(o.state == EngineState::Off);
    CHECK(o.thrust < 0.0);
    if (o.rpm > 0.0) CHECK(o.propAeroTorque < 0.0);
}

TEST_CASE("power: ignition check drop within operator's manual limits") {
    for (int e = 0; e < 2; ++e) {
        Plant p(e == 0 ? EngineType::Rotax912UL : EngineType::Rotax582, 11);
        const EngineSpec& s = p.pp.engine().spec();
        const double thr = p.pp.throttleForRpm(s.checkRpm, 3, 0.0, kIsaSeaLevel);
        p.pp.startRunningWarm(s.checkRpm, kIsaSeaLevel);
        const double both = runMean(p.pp, {thr, true, true, false}, 0.0, kIsaSeaLevel, 10.0, 4.0);
        const double onA = runMean(p.pp, {thr, true, false, false}, 0.0, kIsaSeaLevel, 8.0, 4.0);
        const double both2 = runMean(p.pp, {thr, true, true, false}, 0.0, kIsaSeaLevel, 8.0, 4.0);
        const double onB = runMean(p.pp, {thr, false, true, false}, 0.0, kIsaSeaLevel, 8.0, 4.0);
        const double dA = both - onA, dB = both2 - onB;
        std::printf("[ignition] %s at %.0f rpm: drop A-only %.0f, B-only %.0f, diff %.0f (limits %.0f / %.0f)\n",
                    e == 0 ? "912" : "582", both, dA, dB, std::fabs(dA - dB), s.maxDropRpm, s.maxDiffRpm);
        CHECK(both == doctest::Approx(s.checkRpm).epsilon(0.02));
        CHECK(dA > 50.0);  // "noticeable drop" (Quik manual)
        CHECK(dB > 50.0);
        CHECK(dA <= s.maxDropRpm);
        CHECK(dB <= s.maxDropRpm);
        if (s.maxDiffRpm > 0) CHECK(std::fabs(dA - dB) <= s.maxDiffRpm);
    }
}

TEST_CASE("power: both ignitions off stops the engine; starter and firing") {
    for (int e = 0; e < 2; ++e) {
        Plant p(e == 0 ? EngineType::Rotax912UL : EngineType::Rotax582, 3);
        PowerOutput o{};
        // Cranking with ignition off: starter turns the engine above the 220 rpm spark threshold, no firing.
        for (int k = 0; k < 240 * 2; ++k) o = p.pp.step(kDt, {0.0, false, false, true}, 0.0, kIsaSeaLevel);
        CHECK(o.state == EngineState::Cranking);
        CHECK(o.rpm > 220.0);
        CHECK(o.rpm < 700.0);
        const double crank = o.rpm;
        // Ignition on: fires and runs; release the starter.
        double tFire = -1;
        for (int k = 0; k < 240 * 3; ++k) {
            o = p.pp.step(kDt, {0.0, true, true, true}, 0.0, kIsaSeaLevel);
            if (tFire < 0 && o.state == EngineState::Running) tFire = k * kDt;
        }
        CHECK(tFire >= 0.0);
        CHECK(tFire < 1.0);
        for (int k = 0; k < 240 * 30; ++k) o = p.pp.step(kDt, {0.0, true, true, false}, 0.0, kIsaSeaLevel);
        CHECK(o.state == EngineState::Running);
        const double coldIdle = o.rpm;
        CHECK(coldIdle > 1000.0);
        CHECK(coldIdle < 2300.0);
        // Both off: stops.
        double tStop = -1;
        for (int k = 0; k < 240 * 20; ++k) {
            o = p.pp.step(kDt, {0.0, false, false, false}, 0.0, kIsaSeaLevel);
            if (tStop < 0 && o.rpm == 0.0) tStop = k * kDt;
        }
        std::printf("[start/stop] %s cranking %.0f rpm, fires after %.2f s, cold idle %.0f rpm, stops %.2f s after ign off\n",
                    e == 0 ? "912" : "582", crank, tFire, coldIdle, tStop);
        CHECK(o.state == EngineState::Off);
        CHECK(o.rpm == 0.0);
        CHECK(o.thrust == 0.0);
        CHECK(o.fuelFlowLph == 0.0);
        CHECK(tStop > 0.0);
        CHECK(tStop < 10.0);
    }
}

TEST_CASE("power: warm idle is stable and inside the manual idle band") {
    for (int e = 0; e < 2; ++e) {
        Plant p(e == 0 ? EngineType::Rotax912UL : EngineType::Rotax582, 5);
        p.pp.startRunningWarm(2500, kIsaSeaLevel);
        double sd = 0;
        const double m = runMean(p.pp, {0.0, true, true, false}, 0.0, kIsaSeaLevel, 20.0, 20.0, &sd);
        std::printf("[idle] %s mean %.0f rpm, sd %.1f rpm\n", e == 0 ? "912" : "582", m, sd);
        if (e == 0) {  // SL-912-016: 1400..1800
            CHECK(m >= 1400.0);
            CHECK(m <= 1800.0);
        } else {  // OM-582: approx. 2000
            CHECK(m == doctest::Approx(2000.0).epsilon(0.05));
        }
        CHECK(sd < 30.0);
    }
}

TEST_CASE("power: density altitude lowers WOT power per Gagg-Farrar and the Rotax temperature correction") {
    for (int e = 0; e < 2; ++e) {
        Plant p(e == 0 ? EngineType::Rotax912UL : EngineType::Rotax582);
        const EngineModel& m = p.pp.engine();
        const double n = e == 0 ? 5500.0 : 6500.0;
        const double q0 = m.fullThrottleTorque(n, kIsaSeaLevel);
        for (double hft : {3000.0, 5000.0, 10000.0}) {
            const AirData a = isa(hft * kFt);
            const double sigma = a.rho / 1.225;
            const double gf = sigma - (1.0 - sigma) / 7.55;
            const double r = m.fullThrottleTorque(n, a) / q0;
            std::printf("[altitude] %s %5.0f ft sigma=%.3f P/P0=%.3f Gagg-Farrar=%.3f\n", e == 0 ? "912" : "582", hft, sigma, r, gf);
            CHECK(r == doctest::Approx(gf).epsilon(0.03));
            CHECK(r < 1.0);
        }
        const AirData hot = isa(0.0, 20.0);
        const double rHot = m.fullThrottleTorque(n, hot) / q0;
        CHECK(rHot == doctest::Approx(288.15 / 308.15).epsilon(0.03));  // OM-912: P x T_std / T_actual
        // Fixed-pitch: static rpm and thrust fall with density altitude.
        CHECK(p.pp.steadyRpm(1.0, 3, 0.0, isa(1500.0)) < p.pp.steadyRpm(1.0, 3, 0.0, kIsaSeaLevel));
    }
}

TEST_CASE("power: fuel flow vs operator's manual") {
    Plant p(EngineType::Rotax912UL);
    const EngineModel& m = p.pp.engine();
    auto ff = [&](double rpm, double thr) {
        double pi = 0;
        m.brakeTorque(rpm, thr, kIsaSeaLevel, 1.0, 1.0, &pi);
        return m.fuelFlowLph(rpm, pi, kIsaSeaLevel);
    };
    const double to = ff(5800, 1.0), mc = ff(5500, 1.0);
    // 75 %: 43.5 kW at 5000 rpm (OM-912 performance table); find the throttle giving 83.1 Nm.
    double lo = 0, hi = 1;
    for (int it = 0; it < 60; ++it) {
        const double t = 0.5 * (lo + hi);
        if (m.brakeTorque(5000, t, kIsaSeaLevel, 1.0, 1.0) > 83.1) hi = t; else lo = t;
    }
    double pi75 = 0;
    m.brakeTorque(5000, lo, kIsaSeaLevel, 1.0, 1.0, &pi75);
    const double c75 = m.fuelFlowLph(5000, pi75, kIsaSeaLevel);
    std::printf("[fuel] 912 TO %.2f (24.0) MC %.2f (22.6) 75%% %.2f l/h (16.2), MAP at 75%% %.1f inHg (27.2)\n", to, mc, c75,
                pi75 * 29.921);
    CHECK(to == doctest::Approx(24.0).epsilon(0.03));
    CHECK(mc == doctest::Approx(22.6).epsilon(0.03));
    CHECK(c75 == doctest::Approx(16.2).epsilon(0.12));

    Plant q(EngineType::Rotax582);
    const EngineModel& m2 = q.pp.engine();
    // 75 % on the propeller law (P ~ n^3 through 48 kW @ 6500).
    const double n75 = 6500.0 * std::cbrt(0.75);
    const double qt = 0.75 * 48000.0 / (n75 * kRpm);
    lo = 0;
    hi = 1;
    for (int it = 0; it < 60; ++it) {
        const double t = 0.5 * (lo + hi);
        if (m2.brakeTorque(n75, t, kIsaSeaLevel, 1.0, 1.0) > qt) hi = t; else lo = t;
    }
    double pi2 = 0;
    m2.brakeTorque(n75, lo, kIsaSeaLevel, 1.0, 1.0, &pi2);
    const double f582to = m2.fuelFlowLph(6800, m2.piWotIsa(6800), kIsaSeaLevel);
    const double f58275 = m2.fuelFlowLph(n75, pi2, kIsaSeaLevel);
    std::printf("[fuel] 582 TO %.2f (26.5) 75%% %.2f l/h (20.5)\n", f582to, f58275);
    CHECK(f582to == doctest::Approx(26.5).epsilon(0.03));
    CHECK(f58275 == doctest::Approx(20.5).epsilon(0.12));
}

TEST_CASE("power: temperatures and oil pressure stay inside operator's manual limits in normal use") {
    for (int e = 0; e < 2; ++e) {
        Plant p(e == 0 ? EngineType::Rotax912UL : EngineType::Rotax582, 9);
        const EngineSpec& s = p.pp.engine().spec();
        p.pp.startRunningWarm(3000, kIsaSeaLevel);
        PowerOutput o{};
        double maxCht = 0, maxEgt = 0, maxOil = 0, maxCool = 0, minOilP = 99, maxOilP = 0;
        for (int k = 0; k < 240 * 300; ++k) {  // 5 min full-throttle climb at 25 m/s
            o = p.pp.step(kDt, {1.0, true, true, false}, 25.0, kIsaSeaLevel);
            maxCht = std::fmax(maxCht, o.cht); maxEgt = std::fmax(maxEgt, o.egt);
            maxOil = std::fmax(maxOil, o.oilT); maxCool = std::fmax(maxCool, o.coolantT);
            if (o.rpm > 3500) { minOilP = std::fmin(minOilP, o.oilP); maxOilP = std::fmax(maxOilP, o.oilP); }
        }
        std::printf("[temps] %s climb 5 min: rpm %.0f CHT %.0f EGT %.0f oil %.0f coolant %.0f oilP %.1f..%.1f bar, fuel %.1f l/h\n",
                    e == 0 ? "912" : "582", o.rpm, maxCht, maxEgt, maxOil, maxCool, minOilP, maxOilP, o.fuelFlowLph);
        CHECK(maxCht < 150.0);
        if (e == 0) {
            CHECK(maxEgt < 880.0);
            CHECK(maxOil < 140.0);
            CHECK(maxOil > 50.0);
            CHECK(maxCool < 120.0);
            CHECK(minOilP >= 2.0);  // normal 2..5 bar above 3500 rpm
            CHECK(maxOilP <= 5.0);
        } else {
            CHECK(maxEgt < 650.0);
            CHECK(maxEgt > 500.0);
            CHECK(maxCool <= 80.0);
        }
        for (int k = 0; k < 240 * 120; ++k) o = p.pp.step(kDt, {0.0, true, true, false}, 0.0, kIsaSeaLevel);
        if (e == 0) CHECK(o.oilP >= 0.8);  // min below 3500 rpm
        CHECK(o.cht > 40.0);
        CHECK(o.egt < (e == 0 ? 880.0 : 650.0));
        (void)s;
    }
}

TEST_CASE("power: frequencies, reaction torque and angular momentum") {
    Plant p(EngineType::Rotax912UL);
    p.pp.startRunningWarm(4000, kIsaSeaLevel);
    PowerOutput o{};
    for (int k = 0; k < 240 * 10; ++k) o = p.pp.step(kDt, {0.5, true, true, false}, 20.0, kIsaSeaLevel);
    CHECK(o.firingHz == doctest::Approx(o.rpm / 30.0));
    CHECK(o.bladePassHz == doctest::Approx(3.0 * o.propRpm / 60.0));
    CHECK(o.propRpm == doctest::Approx(o.rpm / (50.0 / 22.0)));
    // Near steady state the airframe reaction is -spin * Qaero (912: spin -1, so positive about +x).
    CHECK(o.propTorque == doctest::Approx(o.propAeroTorque).epsilon(0.05));
    CHECK(o.angMomX < 0.0);
    // Throttle step: accelerating the rotor adds -dH/dt.
    const PowerOutput a = p.pp.step(kDt, {1.0, true, true, false}, 20.0, kIsaSeaLevel);
    CHECK(std::fabs(a.propTorque - a.propAeroTorque) > 1.0);
}

TEST_CASE("power: determinism and robustness") {
    Powerplant a, b, c;
    a.init(EngineType::Rotax912UL, 42);
    b.init(EngineType::Rotax912UL, 42);
    c.init(EngineType::Rotax912UL, 43);
    PowerOutput oa{}, ob{}, oc{};
    for (int k = 0; k < 240 * 60; ++k) {
        const double t = k * kDt;
        const PowerInput in{t < 20 ? 0.0 : 0.3 + 0.3 * std::sin(t), true, !(t > 40 && t < 45), t < 3};
        const double v = t > 30 ? 25.0 : 0.0;
        oa = a.step(kDt, in, v, kIsaSeaLevel);
        ob = b.step(kDt, in, v, kIsaSeaLevel);
        oc = c.step(kDt, in, v, kIsaSeaLevel);
    }
    CHECK(std::memcmp(&oa, &ob, sizeof(PowerOutput)) == 0);
    CHECK(oa.rpm != oc.rpm);
    // Large step (30 Hz) stays bounded and close to the 240 Hz steady state.
    Powerplant d;
    d.init(EngineType::Rotax582, 1);
    d.setCosmeticNoise(false);
    d.startRunningWarm(3000, kIsaSeaLevel);
    PowerOutput od{};
    for (int k = 0; k < 30 * 30; ++k) od = d.step(1.0 / 30.0, {1.0, true, true, false}, 0.0, kIsaSeaLevel);
    CHECK(std::isfinite(od.rpm));
    CHECK(od.rpm == doctest::Approx(d.steadyRpm(1.0, 3, 0.0, kIsaSeaLevel)).epsilon(0.01));
    // Negative airspeed and absurd inputs do not produce NaN.
    const PowerOutput oe = d.step(kDt, {2.0, true, true, true}, -10.0, isa(4000.0));
    CHECK(std::isfinite(oe.thrust));
    CHECK(std::isfinite(oe.propTorque));
}

TEST_CASE("power: step timing") {
    Powerplant p;
    const auto t0 = std::chrono::steady_clock::now();
    p.init(EngineType::Rotax912UL, 1);
    const auto t1 = std::chrono::steady_clock::now();
    p.startRunningWarm(4000, kIsaSeaLevel);
    const int n = 200000;
    double acc = 0;
    const auto t2 = std::chrono::steady_clock::now();
    for (int k = 0; k < n; ++k) acc += p.step(kDt, {0.2 + 0.6 * ((k / 2000) % 2), true, true, false}, 25.0, kIsaSeaLevel).thrust;
    const auto t3 = std::chrono::steady_clock::now();
    const double us = std::chrono::duration<double, std::micro>(t3 - t2).count() / n;
    const double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    std::printf("[timing] init %.1f ms, step %.3f us (checksum %.1f)\n", ms, us, acc / n);
    CHECK(us < 5.0);
    CHECK(ms < 1000.0);
}
