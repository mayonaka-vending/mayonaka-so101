#pragma once

#include "../common.hpp"
#include "../plan/plan.hpp"

#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace so {

// A camera result is sampled when requested. Delivery latency is accounted
// for by the virtual control clock, including every intervening safety tick.
struct Picture {
    Things things;
    V3 m{};                        // measured plate displacement [mm, mm, rad]
    bool visible = true;
};

struct Learn {
    virtual ~Learn() = default;
    virtual bool snap(const Vec& at, const Link& link, double dz) = 0;
    virtual std::optional<Link> solve(const Link& link, double dz) = 0;
    virtual std::optional<V2> nudge(const Vec& at, const Link& link, double dz) = 0;
    virtual std::optional<V2> touch(const Vec& at, const Link& link) = 0;
    virtual Picture again(bool mat) = 0;
    virtual Picture again_at(bool mat,const Vec&) { return again(mat); }
    virtual std::optional<V3> plate(const V3&) { return {}; }
    virtual void update_camera(Link&, V3) {}
    virtual void clear_snaps() {}
};

struct Attempt {
    bool weigh_empty = false;
    int tries = 0, turn = 0;
    double room = 0;
    bool held = false, too_far = false, gone = false, touched_early = false;
    std::optional<double> grip, sunk_mm, plate_here, shut_at;
    std::vector<std::optional<V2>> touch_mm;
    std::optional<V2> nudge_mm, nudge_low_mm, placed;
    std::vector<V2> reset_mm;
    V2 slid_mm{};
};

struct FeelSample {
    std::string part;
    double target, height, gap, drift;
};

struct WashResult : Result {
    std::map<std::string, Attempt> attempts;
    std::vector<std::pair<std::string, int>> worker_delays;
    std::vector<std::string> order, skipped, left, left_on_mat;
    std::vector<FeelSample> felt;
    std::optional<double> mat_felt_at_mm, plate_felt_at_mm;
    bool gave_up = false;
};

// Frozen first target and registration. Motion through retraction uses the
// same feedback loop and checks as the simulated washer controller.
struct ProbePlan {
    Link initial{4}, registered{4};
    Grip target{};
    V2 tap{};
    std::optional<double> reading;
    double dz=0.;
    bool withdrawn=false;
};
WashResult run_probe(Bus&, ProbePlan&);

// The offline washer fixture in trace.py uses a corrected jaw zero,
// a soft mat, a 7 mm tap opening and the plate-free camera coordinates.
WashResult run_washer(Bus& bus, Things things, Link link, Learn& learn);
WashResult run_free_surface(Bus&, Things, Link, Learn&, bool hard, std::function<void(const Vec&)> confirm_start={});

// Plate sorter integration. The nominal simulated jaw and the measured
// hardware jaw have different zeroes. Never infer the profile from bus traffic.
struct PlateHooks {
    virtual ~PlateHooks() = default;
    virtual void begin(Arm&, const Vec&) = 0;
    virtual void ready(Arm&, const Vec&, const Link&, double) = 0;
    virtual void before_pick(Arm&, const Vec&, const std::string&) = 0;
    virtual bool deliver(Arm&, const Vec&, const std::string&, int, bool&, Tried&, bool&) = 0;
    virtual void before_fold(Arm&, const Vec&) = 0;
};
struct PlateProfile {
    enum class Geometry { nominal, calibrated };
    Geometry geometry = Geometry::calibrated;
    double half_y_mm = 60;
    // Simulation worker completion times, counted in control ticks.
    std::function<int(const std::string&, bool)> virtual_delay;
    double half_x_mm = 50;
    std::function<void(const Vec&)> confirm_start;
};
WashResult run_plate(Bus&, Things, Link, Learn&, PlateHooks&, const PlateProfile&);
// Clear the measured plate onto nine mat spots and inspect its left strip.
WashResult run_clear_plate(Bus&, Things, Link, Learn&, const PlateProfile&);

} // namespace so
