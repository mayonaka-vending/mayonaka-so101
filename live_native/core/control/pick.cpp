#include "control.hpp"
#include "metrics.hpp"
#include "plan/plan.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace so {

void Arm::line(const Vec& base, double a, double b, double step) {
    const double count = std::abs(b - a) / step;
    if (step <= 0. || !std::isfinite(count) || count >= std::numeric_limits<int>::max())
        throw Trouble("invalid vertical step");
    const int n = std::max(static_cast<int>(count), 1);
    const double dz = (b - a) / n;
    for (int k = 1; k <= n; ++k) {
        // Match np.linspace's explicit endpoint, including descending paths.
        const auto c = raise_to(base, k == n ? b : a + k * dz);
        if (!c) throw Trouble("that height is out of reach");
        go(*c, {2, 3}, 2.);
        go(*c, {4}, 2.);
    }
    settle();
}

std::optional<double> Arm::close(double more) {
    int hits = 0;
    moving = {5};
    while (ref[5] > 2048.) {
        ref[5] -= 2.;
        tick();
        hits = at[5] - sent[5] >= 13. + more ? hits + 1 : 0;
        if (hits >= 2) {
            moving.clear();
            if (at[5] > 2048. + 40.) return at[5];
            return {};
        }
    }
    moving.clear();
    return {};
}

static V3 offset_mm(const Vec& actual,const Vec& goal) {
    auto p=kinematics(rad(actual)).p;
    const auto target=kinematics(rad(goal)).p;
    for (int i=0;i<3;++i) p[i]=np_round((p[i]-target[i])*1000.,1);
    return p;
}

Result pick(Bus& bus, const Vec& shown, PickReport& report) {
    constexpr double lift = .040, wide = 2280.;
    Arm arm(bus, false);
    return run_checked(arm, [&](Vec& start, Result& out) {
        const Vec initial = arm.ready();
        const auto why = check_shown(shown);
        if (!why.empty()) throw Trouble(why);
        const auto base = straight(shown);
        if (!base) throw Trouble("the arm cannot work straight down there, move block and gripper a few cm");
        const auto above = raise_to(*base, lift);
        report.target=*base;
        for(auto& x:*report.target) x=std::nearbyint(x);
        if (!above)
            throw Trouble("the arm cannot reach straight above the block, bring the block closer");
        require_folded(initial, 960);
        arm.begin(initial);
        start = arm.ref;
        arm.part = "unfold";
        arm.rest(15);

        using Step = std::pair<int, double>;
        const Step unfold[] = {
            {6, wide}, {4, 1641}, {2, 1148}, {3, 2827}, {2, 1376}, {3, 2599}, {2, 1546},
            {1, (*base)[0]}, {5, (*base)[4]}, {3, (*above)[2]}, {2, (*above)[1]}, {4, (*above)[3]}
        };
        const auto step = [&](int id, double to, double speed) {
            auto goal = arm.ref;
            goal[id - 1] = to;
            arm.go(goal, {id}, speed);
        };
        std::vector<Step> path;
        for (const auto& [id, to] : unfold) {
            path.emplace_back(id, arm.ref[id - 1]);
            step(id, to, id == 6 ? 2. : 3.);
        }
        arm.settle();
        report.above_mm=offset_mm(arm.at,*above);
        arm.part = "down";
        arm.line(*base, lift, .001);
        report.at_block_mm=offset_mm(arm.at,*base);
        arm.part = "grip";
        const auto grip = arm.close();
        arm.rest(8);
        out.grip = grip.value_or(-1.);
        report.gripped=true;
        arm.part = "lift";
        arm.line(*base, .001, lift);
        arm.part = "hold";
        arm.rest(60);
        out.still_holding = grip && arm.at[5] > 2048. + 40. && std::abs(arm.at[5] - *grip) < 12.;
        report.checked=true;
        if (grip) {
            arm.part = "lower";
            arm.line(*base, lift, .0015);
            arm.part = "release";
            step(6, std::min(arm.at[5] + 45., wide), 2.);
            arm.rest(8);
            arm.part = "up";
            arm.line(*base, .0015, lift);
            step(6, wide, 2.);
        }

        arm.part = "fold";
        for (auto it = path.rbegin(); it != path.rend(); ++it)
            step(it->first, it->second, 3.);
        arm.trim.fill(0.);
        arm.rest(20);
    });
}

}  // namespace so
