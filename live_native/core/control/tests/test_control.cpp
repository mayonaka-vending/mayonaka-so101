// Self-contained loopback tests. No physical transport, clock or device.
#include "control/control.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {
using namespace so;

void check(bool condition, const char* why) {
    if (!condition) throw std::runtime_error(why);
}

template<class F>
void stops(F operation, const std::string& reason) {
    try {
        operation();
    } catch (const Trouble& e) {
        check(e.what() == reason, "wrong stop reason");
        return;
    }
    throw std::runtime_error("expected a stop");
}

constexpr Vec folded{1785., 920., 2956., 2100., 1024., 2150.};
struct Loopback final : Bus {
    double time = 0;
    int transmitted = 0, bad = 0, ignored = 0, polls = 0, holds = 0, measured_count = 0;
    int fail_off = 0, heat = 0, drift = 0;
    bool follow = true;
    std::array<std::array<uint8_t, 71>, 6> registers{};
    Loopback() {
        for (int j = 0; j < 6; ++j) {
            int offset = so101_profile[j].offset;
            set(j, 31, std::abs(offset) | (offset < 0 ? 2048 : 0));
            set(j, 56, static_cast<int>(folded[j]));
            registers[j][62] = 120;
            registers[j][63] = 25;
        }
    }
    void set(int j, int a, int value) {
        registers[j][a] = value & 255;
        registers[j][a + 1] = value >> 8;
    }
    int get(int j, int a) const {
        return registers[j][a] | (registers[j][a + 1] << 8);
    }
    double now() const override { return time; }
    void sleep(double seconds) override {
        time += seconds;
        if (seconds == .6) set(1, 56, get(1, 56) + drift);
    }
    Packet talk(const Packet& p, int id, int size) override {
        ++transmitted;
        check(p.size() == static_cast<size_t>(p[3] + 4) && p[0] == 255 && p[1] == 255 &&
              p[2] == id, "bad request framing");
        int checksum = 0;
        for (size_t i = 2; i < p.size(); ++i) checksum += p[i];
        check((checksum & 255) == 255, "bad request checksum");
        auto& r = registers[id - 1];
        const int a = p[5];
        if (p[4] == 3) {
            if (ignored > 0) { --ignored; return {}; }
            if (fail_off == id && a == 40 && p[6] == 0) return {};
            std::copy(p.begin() + 6, p.end() - 1, r.begin() + a);
            if (follow && a == 42) set(id - 1, 56, get(id - 1, 42));
            return {};  // discarded write acknowledgement
        }
        check(p[4] == 2 && p[6] == size - 6, "wrong read size");
        if (bad > 0) { --bad; return {}; }
        Packet reply{255, 255, p[2], static_cast<uint8_t>(size - 4), 0};
        reply.insert(reply.end(), r.begin() + a, r.begin() + a + p[6]);
        if (a == 40 && p[6] == 31 && heat) reply[28] = static_cast<uint8_t>(heat);
        checksum = 0;
        for (size_t i = 2; i < reply.size(); ++i) checksum += reply[i];
        reply.push_back(static_cast<uint8_t>(~checksum));
        return reply;
    }
    void before(const Arm&, bool watch) override { ++polls; if (!watch) ++holds; }
    void after(const Arm&, bool) override {}
    void measured(const Arm&, double, double, int) override { ++measured_count; }
};

struct FlatArm : Arm {
    using Arm::Arm;
    double height(const Vec&) const override { return 100.; }
};

void packets() {
    for (int id = 1; id <= 6; ++id) {
        const auto& m = so101_profile[id - 1];
        check(so101_write_frame(id, 42, m.low, 0).size == 9, "low endpoint");
        check(so101_write_frame(id, 42, m.high, 0).size == 9, "high endpoint");
        check(!so101_write_frame(id, 42, m.low - 1, 0).size, "below endpoint");
        check(!so101_write_frame(id, 42, m.high + 1, 0).size, "above endpoint");
        check(!so101_write_frame(id, 48, m.limit + 1, 0).size, "normal torque");
        check((so101_write_frame(id, 48, m.air_limit, 1).size != 0) == (id != 6),
              "flight torque");
    }
    check(!so101_write_frame(0, 40, 1, 0).size, "id range");
    check(!so101_write_frame(1, 40, 2, 0).size, "on range");
    check(!so101_write_frame(1, 31, 4, 0).size, "offset write");
    check(!so101_write_frame(1, 46, 0, 0).size, "zero speed");
    check(!so101_write_frame(1, 46, 1601, 0).size, "speed cap");
    check(!so101_read_frame(1, 40, 32).size, "read past register 70");
    check(!so101_ladder_frame(6, 46, 3400).size, "no jaw ladder");
    check(!so101_ladder_frame(1, 46, 3401).size, "ladder speed");
    check(!so101_ladder_frame(1, 48, 900).size, "off-ladder power");
    check(so101_ladder_frame(5, 48, 1000).size == 9, "top ladder power");
    Loopback bus;
    Servos s(bus);
    bus.bad = 4;
    check(s.pos(1) == folded[0] && bus.transmitted == 5, "fifth read retry");
    bus.bad = 5;
    stops([&] { s.state(2); }, "no reply from the shoulder_lift motor");
    bus.ignored = 2;
    s.write(1, 42, 1800);
    check(bus.get(0, 42) == 1800, "third write retry");
    bus.ignored = 3;
    stops([&] { s.write(1, 42, 1801); }, "the shoulder_pan motor did not take setting 42");
    s.write(1, 40, 1);
    stops([&] { s.ready(); }, "a motor is already on");
    s.write(1, 40, 0);
    bus.registers[3][31] ^= 1;
    stops([&] { s.ready(); }, "calibration differs from the saved file");
    bus.registers[3][31] ^= 1;
    bus.drift = 4;
    stops([&] { s.ready(); }, "the arm is moving, not turning it on");
}

void monitor() {
    for (int fault = 0; fault < 21; ++fault) {
        so101_summary sum{2400, 108, 50};
        std::array<so101_sample, 6> samples{};
        for (auto& sample : samples) sample.on = 1;
        Vec sent{}, lag{75, 75, 75, 75, 75, 30}, trail{};
        std::array<int, 21> strikes{};
        int known = 0;
        auto read = [&] {
            return so101_monitor(samples.data(), &sum, sent.data(), lag.data(),
                                 trail.data(), strikes.data(), &known);
        };
        check(read() == -1 && known == 21, "monitor population");
        check(read() == -1 && read() == -1, "strict thresholds");
        const auto safe = sum;
        auto inject = [&] {
            if (fault == 0) ++sum.total_half_ma;
            else if (fault == 1) ++sum.max_temperature_c;
            else if (fault == 2) --sum.min_voltage_tenths;
            else {
                int j = (fault - 3) / 3;
                if (fault % 3 == 0) samples[j].on = 0;
                if (fault % 3 == 1) samples[j].alarm = 1;
                if (fault % 3 == 2) lag[j] += .1;
            }
        };
        inject();
        check(read() == -1 && read() == -1 && strikes[fault] == 2, "debounce");
        sum = safe;
        for (auto& sample : samples) { sample.on = 1; sample.alarm = 0; }
        lag = {75, 75, 75, 75, 75, 30};
        check(read() == -1 && strikes[fault] == 0, "counter reset");
        inject();
        check(read() == -1 && read() == -1 && read() == fault, "fault identity");
    }
}

void movement() {
    Loopback b;
    FlatArm arm(b);
    check(arm.ready() == folded && b.time == .6, "ready pose");
    arm.begin(folded);
    check(b.get(0, 46) == 1600 && b.get(5, 46) == 120, "initial speed");
    arm.ref[0] = 1786.5;
    arm.ref[3] = 2101.5;
    arm.tick();
    check(arm.sent[0] == 1786. && arm.sent[3] == 2102., "nearest even");
    arm.ref[5] -= 50;
    arm.tick();
    check(arm.ref[5] == folded[5] - 22 && arm.sent[5] == folded[5] - 4, "jaw easing");
    Vec g = arm.ref;
    g[0] += 6;
    g[1] += 3;
    arm.go(g, {1, 2});
    check(arm.ref == g && b.polls == 4, "paired movement");
    g[1] += 150.;
    arm.dash(g, {2}, 22.);
    arm.settle();
    check(arm.ref == g && arm.moving.empty() && arm.most == 4, "dash endpoint");
    g[0] += 180.;
    g[2] -= 46.;
    arm.fly({g}, 40.);
    check(arm.ref == g && arm.trail == Vec{} && arm.tick_step == .05, "flight endpoint");
    for (int j = 0; j < 5; ++j)
        check(b.get(j, 48) == so101_profile[j].limit, "restored flight power");
    b.heat = 51;
    arm.tick();
    arm.tick();
    stops([&] { arm.tick(); }, "a motor is too hot");
    const int strikes = arm.strikes[1];
    arm.freeze(folded);
    check(b.holds == 60 && arm.strikes[1] == strikes && arm.part == "frozen", "freeze");
    b.fail_off = 2;
    check(!arm.off() && b.registers[5][40] == 0, "continued shutdown");
}

void shutdown() {
    Loopback b;
    FlatArm arm(b);
    const auto r = run_checked(arm, [&](Vec& start, Result&) {
        arm.begin(arm.ready());
        start = arm.ref;
        arm.ref[1] += 41.;
        b.heat = 51;
        auto target = arm.ref;
        target[1] += 300.;
        arm.fly({target}, 40.);
    });
    check(r.off && r.why == "STOPPED: a motor is too hot", "hot flight reason");
    check(b.holds == 60 && b.measured_count == 63, "safety poll order");
    for (int j = 0; j < 6; ++j)
        check(!b.registers[j][40] && b.get(j, 48) == so101_profile[j].limit, "shutdown");
    check(arm.tick_step == .05 && arm.most == 4 && arm.trail == Vec{}, "flight cleanup");
}

}  // namespace

int main() {
    packets();
    monitor();
    movement();
    shutdown();
    std::cout << "control loopback tests passed\n";
}
