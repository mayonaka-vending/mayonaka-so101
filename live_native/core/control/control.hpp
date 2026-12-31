#pragma once

#include "common.hpp"
#include "packets.h"
#include <array>
#include <functional>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace so {

struct Link;
// Optional operator-supervised fault hold. Simulations retain the fixed tick budget.
struct OperatorSupport {
    virtual ~OperatorSupport() = default;
    virtual void support(Arm& arm, const std::string& reason) = 0;
};

// The caller supplies the bus. Device access lives in the opt-in adapter.
struct Servos {
    explicit Servos(Bus& source) : bus(source) {}
    Bus& bus;
    Packet ask(const Packet& p, int id, int size);
    Packet read(int id, int address, int count);
    int pos(int id);
    void write(int id, int address, int value);
    so101_sample state(int id);
    Vec ready();
    bool off();

protected:
    void send_and_verify(int id, int address, int value, const so101_frame& frame);
};

struct Arm : Servos {
    explicit Arm(Bus& source, bool clear_mode = true)
        : Servos(source), quick(clear_mode), ease_jaw(clear_mode) {}
    virtual ~Arm() = default;

    Vec ref{}, sent{}, at{}, lag{}, trim{}, trail{};
    std::array<so101_sample, SO101_MOTORS> samples{};
    std::array<int, SO101_CHECKS> strikes{};
    int strike_count = 0;
    std::string part = "start";
    std::set<int> moving;  // zero-based, unlike the joint ids passed to go and dash
    bool live = false, has_at = false, quick, ease_jaw;
    int most = 4, hit = 0, low = 0, soft = 0;
    double t0 = 0, tick_step = .05;
    std::optional<double> jawto;

    void begin(const Vec& initial);
    void tick(bool watch = true);
    void rest(int count);
    void go(const Vec& goal, const std::vector<int>& joints, double speed = 3.);
    void dash(const Vec& goal, const std::vector<int>& joints, double top);
    void settle(int limit = 60, double close = 3.);
    void power(bool on);
    virtual double height(const Vec& counts) const;
    void fly(const std::vector<Vec>& way, double top, bool feel = false);
    void freeze(const Vec& start, int hold_ticks = 60);

    // Plain pick, without the clear/wave jaw easing.
    void line(const Vec& base, double a, double b, double step = .002);
    std::optional<double> close(double more = 0.);

protected:
    bool test_freeze = false;

private:
    void control_step(bool watch);
};

// Shared preflight and stop handling for the scripted wave and plain pick.
void require_folded(const Vec& c, int shoulder_max);
Result run_checked(Arm& arm, const std::function<void(Vec&, Result&)>& routine);
Result wave(Bus& bus, const Link& link);
struct PickReport;
Result pick(Bus& bus, const Vec& shown, PickReport& report);
struct SpeedReport;
struct StillReport;
Result speed(Bus& bus, SpeedReport& report);
Result still(Bus& bus, StillReport& report);

}  // namespace so
