// Airfield furniture in the runway frame: `al` along the axis, `ac` across it (sheds and apron at negative ac).
#include <cmath>

#include "world/builder.h"

namespace trike {

void WorldBuilder::placeProps() {
    const Airfield& a = t.af_;
    constexpr double kQuarter = 0.5 * kPi;
    auto add = [&](PropType type, double al, double ac, double turn, double length, uint8_t variant = 0) {
        const double pn = al * a.axisN - ac * a.axisE, pe = al * a.axisE + ac * a.axisN;
        w.props_.push_back({static_cast<float>(pn), static_cast<float>(pe), static_cast<float>(t.height(pn, pe)),
                            static_cast<float>(wrapPi(a.heading + turn)), static_cast<float>(length), type, variant});
    };
    // Fence run from (al0, ac0) to (al1, ac1) in pieces of at most 10 m.
    auto fence = [&](double al0, double ac0, double al1, double ac1) {
        const double dl = al1 - al0, dc = ac1 - ac0, len = len2(dl, dc);
        const int pieces = static_cast<int>(std::ceil(len / 10.0));
        const double turn = std::fabs(dl) > std::fabs(dc) ? 0.0 : kQuarter;
        for (int k = 0; k < pieces; ++k) {
            const double f = (k + 0.5) / pieces;
            add(PropType::Fence, al0 + f * dl, ac0 + f * dc, turn, len / pieces);
        }
    };
    // Perimeter, open across both approaches and at the gate by the road.
    fence(-425.0, -110.0, -7.0, -110.0);
    fence(7.0, -110.0, 425.0, -110.0);
    fence(-425.0, 85.0, 425.0, 85.0);
    for (const double al : {-425.0, 425.0}) {
        fence(al, -110.0, al, -50.0);
        fence(al, 50.0, al, 85.0);
    }

    const double edge = 0.5 * a.width + 1.5, half = 0.5 * a.length;
    const PropType marker = a.paved ? PropType::RunwayLight : PropType::EdgeMarker;
    for (int k = 0; k <= 16; ++k) {
        const double al = -half + a.length * k / 16.0;
        const uint8_t end = k == 0 || k == 16 ? 1 : 0;  // threshold variant
        add(marker, al, -edge, 0.0, 0.6, end);
        add(marker, al, edge, 0.0, 0.6, end);
    }
    add(PropType::Windsock, -235.0, 42.0, 0.0, 2.5);
    add(PropType::Windsock, 235.0, 42.0, 0.0, 2.5);

    // Apron in front of the hangars: aircraft noses towards the runway.
    for (int k = 0; k < 3; ++k) {
        add(PropType::ParkedTrike, -124.0 + 14.0 * k, -50.0, kQuarter, 3.6, static_cast<uint8_t>(k));
        add(PropType::ParkedAircraft, -72.0 + 15.0 * k, -49.0, kQuarter, 7.5, static_cast<uint8_t>(k));
    }
    // Single-storey clubhouse with its two-storey tower, benches in front, cars behind, fuel to the side.
    add(PropType::Clubhouse, -22.0, -80.0, 0.0, 14.0);
    add(PropType::Tower, -12.4, -80.0, 0.0, 5.0);
    add(PropType::Bench, -26.0, -71.0, 0.0, 1.8);
    add(PropType::Bench, -18.0, -71.0, 0.0, 1.8);
    for (int k = 0; k < 5; ++k)
        add(PropType::Car, -31.0 + 3.4 * k, -93.0, kQuarter, 4.2, static_cast<uint8_t>(hash32(seed, static_cast<uint32_t>(k), 41) % 6));
    add(PropType::FuelStation, 14.0, -68.0, 0.0, 4.0);
}

}  // namespace trike
