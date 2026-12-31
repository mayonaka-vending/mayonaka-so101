#include "high.hpp"
#include "metrics.hpp"
#include "plan/plan.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace so {
namespace {

constexpr double max_speed = 3070.;
struct Level { double velocity, acceleration; int power; };
constexpr Level ladder[] = {
    {440., 1200., 0}, {800., 3000., 450}, {1200., 5000., 600},
    {1800., 8000., 800}, {2400., 11000., 1000}, {3000., 15000., 1000}
};
constexpr double ends[5][2] = {
    {1720., 2300.}, {1100., 1550.}, {2150., 2700.}, {1700., 2400.}, {1024., 2300.}
};

struct Profile {
    double distance, v, a, ramp, duration;
    Profile(double d, Level level) : distance(d), v(level.velocity), a(level.acceleration) {
        if (v * v / a > d) v = std::sqrt(d * a);
        ramp = v / a;
        duration = d / v + ramp;
    }
    double way(double t) const {
        if (t <= 0.) return 0.;
        if (t >= duration) return distance;
        if (t < ramp) return .5 * a * t * t;
        if (t > duration - ramp) {
            const double u = duration - t;
            return distance - .5 * a * (u * u);
        }
        return v * (t - ramp / 2.);
    }
};

struct Reading { double t; Vec actual, target; double ma,volts; int effort; };
using Log = std::vector<Reading>;
struct CantFollow {};

double advance_motor(double model, double sent, double dt, double tau) {
    const double d = (sent - model) * (1. - std::exp(-dt / tau));
    return model + std::clamp(d, -max_speed * dt, max_speed * dt);
}

double miss(const Log& log, int j, double offset, double tau) {
    double model = log.front().actual[j] - offset;
    double error = 0.;
    for (size_t i = 1; i < log.size(); ++i) {
        const auto& r = log[i];
        model = advance_motor(model, r.target[j], r.t - log[i - 1].t, tau);
        error = std::max(error, std::abs(r.actual[j] - offset - model));
    }
    return error;
}

bool standing(const Log& log) {
    const size_t first = log.size() > 7 ? log.size() - 7 : 0;
    for (int j = 0; j < 5; ++j) {
        double lo = log[first].actual[j], hi = lo;
        for (size_t k = first + 1; k < log.size(); ++k) {
            lo = std::min(lo, log[k].actual[j]);
            hi = std::max(hi, log[k].actual[j]);
        }
        if (hi - lo > 4.) return false;
    }
    return true;
}

struct SpeedArm final : high::Tester {
    using high::Tester::Tester;
    Vec tau{.12, .12, .15, .12, .12, .12};
    SwingReport last_swing;

    void report(const Log& log, const std::vector<int>& axes, const Vec& delta,
                Level level, double gap, const std::string& stopped) {
        auto& r=last_swing;
        r=SwingReport{};
        r.asked=level.velocity;
        r.stopped=stopped;
        r.off=std::nearbyint(gap);
        r.volts=log.front().volts;
        const auto& end=log.back().actual;
        size_t arrived=log.size()-1;
        std::vector<double> intervals;
        double peak=0.;
        for(size_t k=0;k<log.size();++k) {
            const auto& x=log[k];
            if(k) intervals.push_back(x.t-log[k-1].t);
            r.mA=std::max(r.mA,x.ma);
            r.volts=std::min(r.volts,x.volts);
            r.effort=std::max(r.effort,x.effort);
            for(int j:axes) r.over=std::max(r.over,(x.actual[j]-end[j])*(delta[j]>0.?1.:-1.));
            for(int j=0;j<5;++j)
                if(std::abs(x.actual[j]-end[j])>10.) arrived=k+1;
            if(k>=3) {
                const auto& earlier=log[k-3];
                double d=0.;
                for(int j=0;j<5;++j) d=std::max(d,std::abs(x.actual[j]-earlier.actual[j]));
                peak=std::max(peak,d/(x.t-earlier.t));
            }
        }
        r.real=std::nearbyint(peak);
        r.over=py_round(r.over,1);
        r.mA=std::nearbyint(r.mA);
        for(int j:axes) r.trails.push_back(py_round(tau[j],2));
        if(stopped.empty()) r.seconds=py_round(log.at(arrived).t,2);
        if(!intervals.empty()) {
            std::sort(intervals.begin(),intervals.end());
            auto n=intervals.size();
            r.tick_ms=std::nearbyint(1000.*((intervals[(n-1)/2]+intervals[n/2])*.5));
        }
    }

    void setting(int id, int level) {
        const int limit = so101_profile[id - 1].limit;
        if (level > limit) send_and_verify(id, 48, level, so101_ladder_frame(id, 48, level));
        else write(id, 48, limit);
        if (level) send_and_verify(id, 46, 3400, so101_ladder_frame(id, 46, 3400));
        else write(id, 46, 620);
    }

    // Only the rounded peak speed is used to select the next ladder step.
    double swing(const Vec& goal, Level level) {
        const Vec initial = ref, keep = trim;
        Vec delta{}, model{}, offset{};
        std::vector<int> axes;
        double far = 0.;
        for (int j = 0; j < 6; ++j) {
            delta[j] = goal[j] - initial[j];
            far = std::max(far, std::abs(delta[j]));
            if (j < 5 && std::abs(delta[j]) > .5) axes.push_back(j);
            offset[j] = at[j] - sent[j];
            model[j] = at[j] - offset[j];
        }
        if (axes.empty()) throw Trouble("empty speed-test swing");
        const Profile profile(far, level);
        moving = std::set<int>(axes.begin(), axes.end());
        most = 400;
        const double start = bus.now(), old_step = tick_step;
        double last = start;
        int hits = 0;
        double gap=0.;
        Log log;
        for (int j : axes) setting(j + 1, level.power);
        auto finish = [&] {
            tick_step = old_step;
            moving.clear();
            most = 4;
            for (int j : axes) setting(j + 1, 0);
        };
        try {
            tick_step = .025;
            for (;;) {
                const double t = bus.now() - start, x = profile.way(t);
                for (int j = 0; j < 6; ++j) ref[j] = initial[j] + delta[j] * x / far;
                // The reference uses its speed-test checks here. Each sample
                // is still decoded and recorded by the ordinary poll.
                tick(false);
                trim = keep;
                const double n = bus.now(), dt = n - last;
                last = n;
                gap = 0.;
                int worst=0;
                for (int j = 0; j < 6; ++j) {
                    model[j] = advance_motor(model[j], sent[j], dt, tau[j]);
                    if (j < 5 && std::abs(at[j] - offset[j] - model[j])>gap) {
                        gap=std::abs(at[j] - offset[j] - model[j]);
                        worst=j;
                    }
                }
                so101_summary summary{};
                if (!so101_summarize(samples.data(), samples.size(), &summary))
                    throw Trouble("incomplete speed-test poll");
                int effort=0;
                for(int j:axes) effort=std::max(effort,std::abs(samples[j].load));
                log.push_back({n-start,at,sent,summary.total_half_ma/2.,summary.min_voltage_tenths/10.,effort});
                hits = gap > 75. || summary.total_half_ma > 2400 ||
                       summary.min_voltage_tenths < 110 ? hits + 1 : 0;
                if (hits >= 3) {
                    for (int j : axes) ref[j] = at[j];
                    trim = keep;
                    for (int i = 0; i < 6; ++i) tick(false);
                    report(log,axes,delta,level,gap,summary.total_half_ma>2400?"too much current":
                        summary.min_voltage_tenths<110?"voltage dips":
                        std::string("the ")+so101_profile[worst].name+" can't keep up");
                    throw CantFollow{};
                }
                if (n - start > profile.duration + .2 && standing(log)) break;
                if (t > profile.duration + 1.5) break;
            }
        } catch (...) {
            finish();
            throw;
        }
        finish();

        // Re-estimate the lag for the next swing over NumPy's 28 candidates.
        for (int j : axes) {
            if (std::abs(delta[j]) <= 150.) continue;
            double best = std::numeric_limits<double>::infinity();
            for (int i = 0; i < 28; ++i) {
                const double candidate = .02 + i * ((.02 + .01) - .02);
                const double error = miss(log, j, offset[j], candidate);
                if (error < best) {
                    best = error;
                    tau[j] = candidate;
                }
            }
        }
        report(log,axes,delta,level,gap,{});
        return last_swing.real;
    }
};

}  // namespace

Result speed(Bus& bus, SpeedReport& report) {
    SpeedArm arm(bus);
    return high::run(arm, [&](const Vec&, Result&) {
        const Vec base = arm.ref;
        std::array<int, 5> best{-1, -1, -1, -1, -1};
        const auto back = [&] {
            for (int id : {4, 5, 1, 3, 2})
                if (std::abs(base[id - 1] - arm.ref[id - 1]) > .5)
                    arm.dash(base, {id}, 16.);
            arm.settle();
        };
        auto pair = [&](const Vec& from, const Vec& to, Level level, std::vector<SwingReport>& output) {
            const double outward = arm.swing(to, level);
            auto first=arm.last_swing;
            arm.rest(6);
            const double returning = arm.swing(from, level);
            arm.rest(6);
            output.push_back(std::move(first));
            output.push_back(arm.last_swing);
            return std::max(outward, returning);
        };
        for (int id : {5, 1, 4, 3, 2}) {
            report.started[id-1]=true;
            double peak = 0.;
            for (int n = 0; n < static_cast<int>(std::size(ladder)); ++n) {
                arm.part = "swing " + std::to_string(id) + " level " + std::to_string(n + 1);
                auto a = base, b = base;
                a[id - 1] = ends[id - 1][0];
                b[id - 1] = ends[id - 1][1];
                arm.dash(a, {id}, 16.);
                arm.settle();
                try {
                    const double reached = pair(a, b, ladder[n],report.joints[id-1]);
                    best[id - 1] = n;
                    if (reached < 1.04 * peak) break;
                    peak = std::max(peak, reached);
                } catch (const CantFollow&) {
                    report.joints[id-1].push_back(arm.last_swing);
                    arm.rest(10);
                    break;
                }
            }
            back();
        }

        arm.part = "together";
        const Vec end{2080., 1480., 2450., 2250., 1700., base[5]};
        const int top = *std::min_element(best.begin(), best.end());
        for (int n = 0; n <= top; ++n) {
            arm.part = "together level " + std::to_string(n + 1);
            try {
                pair(base, end, ladder[n],report.together);
            } catch (const CantFollow&) {
                report.together.push_back(arm.last_swing);
                arm.rest(10);
                break;
            }
        }
        back();
    });
}

}  // namespace so
