// Virtual camera for the driver-free single-washer fixtures. Uses measured
// arm positions and the live simulation's world transforms. No file images,
// prerecorded command sequences, host timing or physical camera are needed.
#include "sensor.hpp"
#include "../plan/abi.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace so {
namespace {

constexpr int row_major = 101, no_transpose = 111, transposed = 112;

V2 believed(const Link& link, const Vec& at) {
    const auto p = link.plate(kinematics(link.q(at)).p);
    return {p[0],p[1]};
}

} // namespace

Sensor::Sensor(World& w, const Json& c)
    : world(w), rng(c.at("cam_rng")), shift(c.at("world_shift").get<V2>()),
      geometry(c.at("geometry").at("C").get<Vec>()) {
    const auto m = c.at("world_rotation").get<std::array<V2,2>>();
    rotation = {m[0][0],m[0][1],m[1][0],m[1][1]};
}

V2 Sensor::rotate(V2 p) const {
    V2 out{};
    scipy_cblas_dgemv64_(row_major,no_transpose,2,2,1.,rotation.data(),2,p.data(),1,0.,out.data(),1);
    return out;
}

V2 Sensor::table(V2 p) const {
    auto v = rotate(p);
    return {v[0]+shift[0],v[1]+shift[1]};
}

V2 Sensor::end() const {
    const auto pos = table(world.object().first);
    return {std::nearbyint(pos[0]),std::nearbyint(pos[1])};
}

V2 Sensor::error(const Vec& at, const Link& link) const {
    const auto actual = table(world.tip());
    const auto q = believed(link,at);
    return {actual[0]-q[0],actual[1]-q[1]};
}

bool Sensor::snap(const Vec& at, const Link&, double) {
    snapshots.emplace_back(table(world.tip()),at);
    return true;
}

std::optional<Link> Sensor::solve(const Link& link, double) {
    const auto n = snapshots.size();
    if (!n) return {};
    // Recompute the projection from joint positions after the tap changed
    // the base correction. Keep the original noisy observations unchanged.
    std::vector<double> model(2*n), residual(2*n);
    for (size_t i=0; i<n; ++i) {
        const auto q = believed(link,snapshots[i].second);
        for (size_t j=0; j<2; ++j) model[2*i+j] = q[j]-link.b[j];
    }
    auto errors = [&](double angle) {
        const double c = std::cos(angle), s = std::sin(angle);
        const double r[] = {c,-s,s,c};
        // Match the reference's row-major matrix product B @ R.T.
        scipy_cblas_dgemm64_(row_major,no_transpose,transposed,static_cast<BlasInt>(n),
                             2,2,1.,model.data(),2,r,2,0.,residual.data(),2);
        V2 mean{};
        for (size_t i=0; i<n; ++i) {
            for (size_t j=0; j<2; ++j) {
                auto& v = residual[2*i+j];
                v = snapshots[i].first[j]-v;
                mean[j] += v;
            }
        }
        for (auto& v : mean) v /= static_cast<double>(n);
        return mean;
    };
    // np.arange first computes the representable difference at the start
    // of the interval. Its last value is slightly below +6 degrees.
    constexpr double step = (-6.+.1)-(-6.);
    double lowest = std::numeric_limits<double>::infinity(), best = 0;
    for (int a=0; a<=120; ++a) {
        double angle = radians(-6.+a*step);
        auto mean = errors(angle);
        V2 variance{};
        for (size_t i=0; i<n; ++i) {
            for (size_t j=0; j<2; ++j) {
                const double d = residual[2*i+j]-mean[j];
                variance[j] += d*d;
            }
        }
        for (auto& v : variance) v /= static_cast<double>(n);
        const double total = variance[0]+variance[1];
        if (total < lowest) {
            best = angle;
            lowest = total;
        }
    }
    const double angle = best+radians(rng.normal(.7));
    auto delta = errors(angle);
    for (size_t j=0; j<2; ++j) delta[j] = delta[j]-link.b[j]+rng.normal(.8);
    return corrected(link,degrees(angle),delta);
}

std::optional<V2> Sensor::nudge(const Vec& at, const Link& link, double) {
    auto v = error(at,link);
    for (auto& value : v) value += rng.normal(.8);
    if (rng.uniform() < .15 || std::max(std::abs(v[0]),std::abs(v[1])) > 9.6) return {};
    return v;
}

std::optional<V2> Sensor::touch(const Vec& at, const Link& link) {
    auto v = error(at,link);
    // Unlike nudge, a missed touch does not draw Gaussian noise.
    if (rng.uniform() < .08) return {};
    for (auto& value : v) value += rng.normal(.5);
    return v;
}

Picture Sensor::again(bool) {
    Picture picture;
    plan.ONLY.clear();
    plan.WAIT.clear();
    const auto [position,rotation3] = world.object();
    auto p = table(position);
    if (-28 < p[0] && p[0] < 46 && -55 < p[1] && p[1] < 25) {
        const bool flat = std::abs(rotation3[2][2]) > .7;
        const int column = flat ? 0 : 2;
        auto dir = rotate({rotation3[0][column],rotation3[1][column]});
        double angle = std::atan2(dir[1],dir[0]);
        for (auto& value : p) value += rng.normal(1.);
        angle += radians(rng.normal(3.));
        const double l = geometry[3], w = geometry[4], h = geometry[5];
        picture.things.emplace_back("C",Vec{p[0],p[1],angle,
            flat ? l : std::max(h,w), flat ? w : std::min(h,w), flat ? h : std::min(w,l)});
    }
    picture.m = {rng.normal(1.)*.2,rng.normal(1.)*.2,rng.normal(1.)*.002};
    return picture;
}

} // namespace so
