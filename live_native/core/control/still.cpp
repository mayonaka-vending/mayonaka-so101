#include "high.hpp"
#include "metrics.hpp"
#include "plan/abi.h"
#include "plan/plan.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>

extern "C" double scipy_cblas_ddot64_(BlasInt, const double*, BlasInt, const double*, BlasInt);

namespace so {
namespace {

constexpr double pi = 0x1.921fb54442d18p+1;
constexpr int count = 360;
constexpr Vec delay{.17, .13, .16, .13, .12, .12};
constexpr double periods[]{16., 12., 12., 9., 9., 7., 7., 7.};
constexpr double tip = .011;
using Table = std::array<Vec, count>;

V3 cross(const V3& a, const V3& b) {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0]};
}

// Same four-dimensional least-squares system as still.solve. The first
// three constraints lock the fingertip position and the last fixes tilt.
struct Solver {
    const V3 point{.27 * std::cos(radians(40.)), .27 * std::sin(radians(40.)), .22};
    const double radius = std::hypot(point[0], point[1]);
    const V2 radial{point[0] / radius, point[1] / radius};
    BlasInt n = 4, nrhs = 1, rank = 0, info = 0, lwork = -1;
    double a[16]{}, b[4]{}, sv[4]{}, rcond = 1e-4, work[4096]{};
    BlasInt iwork[128]{};

    void least_squares() {
        scipy_dgelsd_64_(&n, &n, &nrhs, a, &n, b, &n, sv, &rcond, &rank,
                         work, &lwork, iwork, &info);
        if (info) throw Trouble("least-squares failure for still point");
    }
    Solver() {
        least_squares();
        if (!(work[0] >= 1 && work[0] <= 4096) || iwork[0] > 128)
            throw Trouble("unexpected workspace for still point");
        lwork = static_cast<BlasInt>(work[0]);
    }

    void solve(Vec& q, double tilt, double roll) {
        q[4] = roll;
        for (int iter = 0; iter < 25; ++iter) {
            const auto fk = kinematics(q);
            const V3 z{fk.R[0][2], fk.R[1][2], fk.R[2][2]};
            const double projection = z[0] * radial[0] + z[1] * radial[1];
            const double denominator = projection * projection + z[2] * z[2];
            for (int j = 0; j < 3; ++j) b[j] = point[j] - (fk.p[j] + tip * z[j]);
            b[3] = .1 * (tilt - std::atan2(projection, -z[2]));
            double error = 0.;
            for (double value : b) error = std::max(error, std::abs(value));
            double derivative[12], radial_derivative[4]{};
            for (int j = 0; j < 4; ++j) {
                const auto dz = cross(fk.axes[j], z);
                for (int i = 0; i < 3; ++i) {
                    a[4 * j + i] = fk.weighted[6 * j + i] + tip * dz[i];
                    derivative[3 * j + i] = dz[i];
                }
            }
            // Keep the strided 4x2 matrix-vector product used by the
            // numeric reference. Four scalar dot products round differently.
            scipy_cblas_dgemv64_(101, 111, 4, 2, 1., derivative, 3, radial.data(),
                                 1, 0., radial_derivative, 1);
            for (int j = 0; j < 4; ++j)
                a[4 * j + 3] = .1 * ((-z[2] * radial_derivative[j] +
                                     projection * derivative[3 * j + 2]) / denominator);
            least_squares();
            for (int j = 0; j < 4; ++j) {
                if (!std::isfinite(b[j])) throw Trouble("invalid step for still point");
                q[j] = std::clamp(q[j] + std::clamp(b[j], -.15, .15), arm_lower()[j], arm_upper()[j]);
            }
            if (error < 1e-6) break;
        }
    }
};

const Vec zero{0., radians(2.1), radians(8.), radians(.5), 0., 0.};

double miss_mm(const Vec& q, const V3& point) {
    const auto fk=kinematics(q);
    double squared=0.;
    for (int i=0; i<3; ++i) {
        const double d=(fk.p[i]+tip*fk.R[i][2])*1000.-point[i]*1000.;
        squared+=d*d;
    }
    return std::sqrt(squared);
}

Table make_table(StillReport& report) {
    Solver solver;
    Vec initial{};
    std::copy(high::transit.begin(), high::transit.end(), initial.begin());
    initial[5] = 2100.;
    Vec q = rad(initial);
    for (int j = 0; j < 6; ++j) q[j] -= zero[j];
    q[0] = -.3;
    const auto probe = kinematics(q);
    const double azimuth = std::atan2(solver.point[1], solver.point[0]);
    q[0] = probe.p[1] + tip * probe.R[1][2] > 1e-9 ? -azimuth : azimuth;
    Table path{};
    for (int k = -30; k < count; ++k) {
        const double angle = 2. * pi * ((k + count) % count) / count;
        solver.solve(q, radians(84. + 34. * std::sin(angle)), radians(70. * std::cos(angle)));
        if (k >= 0) {
            report.planned_miss_mm=std::max(report.planned_miss_mm,miss_mm(q,solver.point));
            Vec corrected{};
            for (int j = 0; j < 6; ++j) corrected[j] = q[j] + zero[j];
            path[k] = cnt(corrected);
        }
    }
    report.planned_miss_mm=py_round(report.planned_miss_mm,3);
    return path;
}

double interpolate(double x, double a, double b, double lo, double hi) {
    if (x == lo) return a;
    if (x == hi) return b;
    return (b - a) / (hi - lo) * (x - lo) + a;
}

double phase_at(const Table& values, double phase, int j) {
    const double x = phase - std::floor(phase);
    const int k = std::min(static_cast<int>(x * count), count - 1);
    return interpolate(x, values[k][j], values[(k + 1) % count][j],
                       double(k) / count, double(k + 1) / count);
}

struct Sample {
    double phase;
    Vec error{};
};

// Reconstruct the periodic error from the completed round, apply the
// normalized 25-point Hann window, then cap each correction at 60 counts.
// All samples and corrections are local to a single eight-round simulation.
void update(Table& correction, std::vector<Sample>& samples) {
    std::sort(samples.begin(), samples.end(), [](const Sample& a, const Sample& b) {
        return a.phase < b.phase;
    });
    std::array<double, 25> weights{};
    for (int i = 0; i < 25; ++i) weights[i] = .5 + .5 * std::cos(pi * (2 * i - 24) / 24.);
    const double sum = std::accumulate(weights.begin(), weights.end(), 0.);
    for (double& w : weights) w /= sum;
    Table error{};
    size_t next = 0;
    for (int i = 0; i < count; ++i) {
        const double x = double(i) / count;
        while (next < samples.size() && samples[next].phase <= x) ++next;
        const auto& a = next == 0 ? samples.back() : samples[next - 1];
        const auto& b = next == samples.size() ? samples.front() : samples[next];
        const double lo = next == 0 ? a.phase - 1. : a.phase;
        const double hi = next == samples.size() ? b.phase + 1. : b.phase;
        for (int j = 0; j < 5; ++j)
            error[i][j] = interpolate(x, a.error[j], b.error[j], lo, hi);
    }
    // The symmetric convolution uses a contiguous BLAS dot product per
    // window. Scalar summation changes the corrections by a few ulps.
    std::array<double, count + 24> wrapped{};
    for (int j = 0; j < 5; ++j) {
        for (int i = 0; i < count + 24; ++i)
            wrapped[i] = error[(i + count - 12) % count][j];
        for (int i = 0; i < count; ++i) {
            const double smooth = scipy_cblas_ddot64_(25, wrapped.data() + i, 1, weights.data(), 1);
            correction[i][j] = std::clamp(correction[i][j] + .7 * smooth, -60., 60.);
        }
    }
}

void rounds(Arm& arm, const Table& path, StillReport& report) {
    const V3 point{.27 * std::cos(radians(40.)), .27 * std::sin(radians(40.)), .22};
    report.started=true;
    Table correction{};
    double phase = 0., rate = 0.;
    const Vec keep = arm.trim;
    arm.moving = {0, 1, 2, 3, 4};
    arm.most = 60;
    Vec free = arm.at, offset{};
    for (int j = 0; j < 6; ++j) offset[j] = arm.at[j] - arm.sent[j];
    const double old_step = arm.tick_step;
    auto finish = [&] {
        arm.tick_step = old_step;
        arm.trail.fill(0.);
        arm.moving.clear();
        arm.most = 4;
    };
    try {
        arm.tick_step = .025;
        double last = arm.bus.now();
        constexpr int total = static_cast<int>(std::size(periods));
        for (int k = 0; k <= total; ++k) {
            const bool stop = k == total;
            const double target = stop ? 0. : 1. / periods[k];
            arm.part = stop ? "slow down" : "round " + std::to_string(k + 1);
            std::vector<Sample> samples;
            std::vector<double> errors;
            while (phase < k + 1. && !(stop && rate < 1e-3)) {
                const double now = arm.bus.now();
                const double dt = std::clamp(now - last, .025, .08);
                last = now;
                rate += std::clamp(target - rate, -.06 * dt, .06 * dt);
                phase += rate * dt;
                for (int j = 0; j < 5; ++j) {
                    const double ahead = phase + rate * delay[j];
                    arm.ref[j] = phase_at(path, ahead, j) + phase_at(correction, ahead, j);
                    arm.trail[j] = std::min(std::abs(arm.sent[j] - free[j]), 200.);
                }
                arm.tick();
                std::copy_n(keep.begin(), 5, arm.trim.begin());
                const double h = arm.bus.now() - last;
                for (int j = 0; j < 6; ++j)
                    free[j] += (arm.sent[j] + offset[j] - free[j]) * (1. - std::exp(-h / delay[j]));
                Sample s{phase - std::floor(phase)};
                for (int j = 0; j < 5; ++j) s.error[j] = phase_at(path, phase, j) - arm.at[j];
                samples.push_back(s);
                auto q=rad(arm.at);
                for (int j=0;j<6;++j) q[j]-=zero[j];
                errors.push_back(miss_mm(q,point));
            }
            if (stop || samples.size() < 20) break;
            std::sort(errors.begin(),errors.end());
            const auto quantile=[&](double fraction) {
                const auto pos=fraction*(errors.size()-1);
                const size_t lo=static_cast<size_t>(pos), hi=static_cast<size_t>(std::ceil(pos));
                return py_round(errors[lo]+(pos-lo)*(errors[hi]-errors[lo]),1);
            };
            report.rounds.push_back({periods[k],{quantile(.5),quantile(.95),quantile(1.)}});
            update(correction, samples);
        }
    } catch (...) {
        finish();
        throw;
    }
    finish();
}

void transition(Arm& arm, const Vec& to) {
    const Vec from = arm.ref;
    for (int k = 1; k <= 8; ++k) {
        Vec g = from;
        for (int j = 0; j < 5; ++j) g[j] += (to[j] - from[j]) * (k / 8.);
        arm.dash(g, {2, 3}, 12.);
        arm.dash(g, {4, 1}, 12.);
        arm.dash(g, {5}, 12.);
    }
}

}  // namespace

Result still(Bus& bus, StillReport& report) {
    high::Tester arm(bus);
    const Table path = make_table(report);
    return high::run(arm, [&](const Vec& start, Result&) {
        arm.part = "to the point";
        const Vec home = arm.ref;
        transition(arm, path.front());
        arm.settle();
        auto g = arm.ref;
        g[5] = 2048. + 6.;
        arm.go(g, {6}, 3.);
        arm.rest(6);
        rounds(arm, path, report);
        arm.settle();
        arm.part = "fold";
        transition(arm, home);
        g = arm.ref;
        g[5] = start[5];
        arm.go(g, {6}, 3.);
    });
}

}  // namespace so
