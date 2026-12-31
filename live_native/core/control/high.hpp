#pragma once
#include "control.hpp"

#include <utility>

namespace so::high {

// Shared speedtest.HIGHUP transit pose for wave, still and speed.
inline constexpr std::array<double, 5> transit{1785., 1250., 2350., 2100., 1024.};

struct Tester : Arm {
    explicit Tester(Bus& simulation) : Arm(simulation, false) {
        quick = true;
        test_freeze = true;
    }
};

template<class Exercise>
Result run(Arm& arm, Exercise exercise) {
    return run_checked(arm, [&](Vec& start, Result& out) {
        const Vec initial = arm.ready();
        require_folded(initial, 990);
        arm.begin(initial);
        start = arm.ref;
        arm.part = "unfold";
        arm.rest(15);
        using Step = std::pair<int, double>;
        constexpr Step unfold[] = {
            {4, 1641}, {2, 1148}, {3, 2827}, {2, 1376}, {3, 2599}, {2, 1546},
            {1, transit[0]}, {5, transit[4]}, {2, transit[1]}, {3, transit[2]}, {4, transit[3]}
        };
        std::vector<Step> path;
        const auto step = [&](int id, double to) {
            auto g = arm.ref;
            g[id - 1] = to;
            arm.dash(g, {id}, 22.);
        };
        for (const auto& [id, to] : unfold) {
            path.emplace_back(id, arm.ref[id - 1]);
            step(id, to);
        }
        arm.settle();
        exercise(start, out);
        arm.part = "fold";
        for (auto it = path.rbegin(); it != path.rend(); ++it)
            step(it->first, it->second);
        arm.trim.fill(0.);
        arm.rest(20);
    });
}

}  // namespace so::high
