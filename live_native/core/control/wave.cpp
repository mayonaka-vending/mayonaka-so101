#include "high.hpp"
#include "plan/plan.hpp"

#include <algorithm>

namespace so {
namespace {

// Default calibration wave (armwave.POSES). The sixth axis stays at its
// starting position. The high transit pose is speedtest.HIGHUP.
constexpr std::array<double, 5> poses[] = {
    {1910, 1638, 2372, 2485, 1289}, {1601, 1683, 2045, 2970, 1366},
    {1785, 2044, 1815, 2897, 1338}, {1606, 1233, 2454, 2993, 1290},
    {2038, 1142, 2566, 2638, 1602}, {1860, 1838, 2662, 1794, 1838},
    {1831, 1374, 2898, 1754, 1255}, {1629, 1760, 2121, 1745, 1330},
    {1632, 2006, 1677, 1876, 1493}, {1628, 1329, 2305, 2142, 2724},
    {2036, 1501, 2477, 2564, 2759}, {1659, 1627, 2371, 2702, 2791},
    {1611, 1161, 2671, 2731, 2818}, {1729, 1803, 1896, 2512, 2838},
    {1915, 1172, 2886, 1761, 2840}, {1676, 2044, 1750, 1728, 2743}
};

struct WaveArm final : Arm {
    const Link& k;
    WaveArm(Bus& simulation, const Link& link) : Arm(simulation), k(link) {}
    double height(const Vec& counts) const override {
        return k.plate(kinematics(k.q(counts)).p)[2] - 19.;
    }
};

}  // namespace

Result wave(Bus& bus, const Link& link) {
    WaveArm arm(bus, link);
    return high::run(arm, [&](const Vec&, Result& out) {
        const Vec home = arm.ref;

        int n = 0;
        for (const auto& pose : poses) {
            const std::string number = std::to_string(++n);
            arm.part = "to " + number;
            auto g = arm.ref;
            std::copy(pose.begin(), pose.end(), g.begin());
            arm.fly({g}, 28.);
            arm.part = "wave " + number;
            const double t = bus.now();
            arm.rest(30);
            out.holds.push_back({t, bus.now()});
        }
        arm.part = "fold";
        arm.fly({home}, 28.);
        arm.settle();
    });
}

}  // namespace so
