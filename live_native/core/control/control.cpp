#include "control.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>

namespace so {
namespace {

Packet packet(const so101_frame& f) {
    if (!f.size) throw Trouble("rejected servo request");
    return Packet(f.bytes, f.bytes + f.size);
}

int word(const Packet& r) {
    return r[0] | (r[1] << 8);
}

Trouble no_reply(int id) {
    return Trouble("no reply from the " + std::string(so101_profile[id - 1].name) + " motor");
}

Trouble fault(int index) {
    if (index == 0) return Trouble("the motors draw too much current");
    if (index == 1) return Trouble("a motor is too hot");
    if (index == 2) return Trouble("the voltage is low");
    const std::string name = std::string("the ") + so101_profile[(index - 3) / 3].name;
    if (index % 3 == 0) return Trouble(name + " motor switched itself off");
    if (index % 3 == 1) return Trouble(name + " motor reports an alarm");
    return Trouble(name + " is blocked or overloaded");
}

double bounded(int j, double value) {
    const auto& m = so101_profile[j];
    if (!std::isfinite(value)) throw Trouble("non-finite servo target");
    return std::clamp(value, double(m.low), double(m.high));
}

void check_speed(double speed) {
    if (!std::isfinite(speed) || speed <= 0 || speed > std::numeric_limits<int>::max() - 3)
        throw Trouble("invalid movement speed");
}

struct Move {
    Vec start, delta{};
    double far = 0;
    Move(const Vec& ref, const Vec& goal, const std::vector<int>& ids) : start(ref) {
        if (ids.empty() || ids.size() > 2) throw Trouble("expected one or two joints");
        for (int id : ids) {
            if (id < 1 || id > 6) throw Trouble("invalid joint");
            int j = id - 1;
            delta[j] = goal[j] - start[j];
            if (!std::isfinite(delta[j])) throw Trouble("non-finite servo target");
            far = std::max(far, std::abs(delta[j]));
        }
    }
};

double distance5(const Vec& a, const Vec& b) {
    double far = 0;
    for (int j = 0; j < 5; ++j) far = std::max(far, std::abs(a[j] - b[j]));
    return far;
}

}  // namespace

Packet Servos::ask(const Packet& p, int id, int size) {
    if (id < 1 || id > 6 || size < 6) throw Trouble("invalid servo request");
    for (int attempt = 0; attempt < 5; ++attempt) {
        const auto b = bus.talk(p, id, size);
        if (so101_valid_reply(b.data(), b.size(), id, size))
            return Packet(b.begin() + 4, b.end() - 1);
    }
    throw no_reply(id);
}

Packet Servos::read(int id, int address, int count) {
    const Packet p = packet(so101_read_frame(id, address, count));
    const auto r = ask(p, id, count + 6);
    return Packet(r.begin() + 1, r.end());
}

int Servos::pos(int id) {
    return word(read(id, 56, 2));
}

void Servos::send_and_verify(int id, int address, int value, const so101_frame& frame) {
    const auto p = packet(frame);
    for (int attempt = 0; attempt < 3; ++attempt) {
        // The echoed setting is authoritative. A write acknowledgement alone
        // does not verify that a register actually changed.
        bus.talk(p, id, 6);
        const auto r = read(id, address, address == 40 ? 1 : 2);
        if ((r.size() == 1 ? r[0] : word(r)) == value) return;
    }
    throw Trouble("the " + std::string(so101_profile[id - 1].name)
                  + " motor did not take setting " + std::to_string(address));
}

void Servos::write(int id, int address, int value) {
    send_and_verify(id, address, value, so101_write_frame(id, address, value, false));
}

so101_sample Servos::state(int id) {
    const auto p = packet(so101_read_frame(id, 40, 31));
    for (int attempt = 0; attempt < 5; ++attempt) {
        const auto b = bus.talk(p, id, SO101_STATE_BYTES);
        so101_sample s{};
        const auto code = so101_decode(static_cast<uint8_t>(id), b.data(), b.size(), &s);
        if (code == SO101_OK || code == SO101_LENGTH_FIELD) return s;
    }
    throw no_reply(id);
}

bool Servos::off() {
    bool good = true;
    for (int id = 1; id <= 6; ++id) {
        const auto p = packet(so101_write_frame(id, 40, 0, false));
        bool confirmed = false;
        for (int attempt = 0; attempt < 30; ++attempt) {
            try {
                bus.talk(p, id, 6);
                if (read(id, 40, 1)[0] == 0) {
                    confirmed = true;
                    break;
                }
            } catch (const std::exception&) {
                // Still try every remaining motor if a readback fails.
            }
            bus.sleep(.01);
        }
        if (!confirmed) good = false;
    }
    return good;
}

Vec Servos::ready() {
    for (int id = 1; id <= 6; ++id)
        if (read(id, 40, 1)[0]) throw Trouble("a motor is already on");
    for (int id = 1; id <= 6; ++id) {
        const int offset = so101_profile[id - 1].offset;
        const int home = std::abs(offset) | (offset < 0 ? 1 << 11 : 0);
        if (word(read(id, 31, 2)) != home)
            throw Trouble("calibration differs from the saved file");
    }
    Vec initial{};
    for (int j = 0; j < 6; ++j) initial[j] = pos(j + 1);
    bus.sleep(.6);
    for (int j = 0; j < 6; ++j)
        if (std::abs(pos(j + 1) - initial[j]) > 3)
            throw Trouble("the arm is moving, not turning it on");
    return initial;
}

void Arm::begin(const Vec& initial) {
    for (int j = 0; j < 6; ++j) {
        ref[j] = bounded(j, initial[j]);
        sent[j] = std::nearbyint(ref[j]);  // nearest even
    }
    t0 = bus.now();
    for (int j = 0; j < 6; ++j) {
        write(j + 1, 48, so101_profile[j].limit);
        write(j + 1, 46, quick && j < 5 ? SO101_FASTCAP : SO101_SPEED);
        write(j + 1, 42, static_cast<int>(sent[j]));
    }
    // Any failure during enable must run the all-motor shutdown.
    live = true;
    for (int id = 1; id <= 6; ++id) write(id, 40, 1);
}

void Arm::tick(bool watch) {
    if (ease_jaw && has_at && ref[5] < at[5] - 22.) ref[5] = at[5] - 22.;
    bus.before(*this, watch);
    try {
        control_step(watch);
    } catch (...) {
        bus.after(*this, watch);
        throw;
    }
    bus.after(*this, watch);
}

void Arm::control_step(bool watch) {
    const double end = bus.now() + tick_step;
    Vec next{};
    for (int j = 0; j < 6; ++j) {
        const double wanted = bounded(j, std::nearbyint(ref[j] + trim[j]));
        next[j] = sent[j] + std::clamp(wanted - sent[j], -double(most), double(most));
    }
    for (int j = 0; j < 6; ++j)
        if (next[j] != sent[j]) write(j + 1, 42, static_cast<int>(next[j]));
    sent = next;

    // Commit a poll only after receiving every sample in servo order.
    std::array<so101_sample, SO101_MOTORS> poll{};
    for (int j = 0; j < 6; ++j) poll[j] = state(j + 1);
    so101_summary summary{};
    if (!so101_summarize(poll.data(), poll.size(), &summary))
        throw Trouble("incomplete servo poll");
    samples = poll;
    for (int j = 0; j < 6; ++j) {
        at[j] = samples[j].position;
        lag[j] = ref[j] - at[j];
    }
    has_at = true;
    bus.measured(*this, summary.total_half_ma / 2., summary.min_voltage_tenths / 10.,
                 summary.max_temperature_c);

    if (watch) {
        for (int j = 0; j < 5; ++j) {
            const double gain = moving.count(j) ? .03 : .12;
            trim[j] = std::clamp(trim[j] + std::clamp(gain * lag[j], -1.5, 1.5), -60., 60.);
        }
        int stopped = so101_monitor(samples.data(), &summary, sent.data(), lag.data(),
                                    trail.data(), strikes.data(), &strike_count);
        if (stopped >= 0) throw fault(stopped);
    }
    while (bus.now() < end)
        bus.sleep(std::min(.005, std::max(end - bus.now(), .0005)));
}

void Arm::rest(int count) {
    moving.clear();
    for (int i = 0; i < count; ++i) tick();
}

void Arm::go(const Vec& goal, const std::vector<int>& joints, double speed) {
    check_speed(speed);
    const Move move(ref, goal, joints);
    const double steps = std::max(std::ceil(move.far / speed), 1.);
    if (steps >= std::numeric_limits<int>::max()) throw Trouble("movement too long");
    const int n = static_cast<int>(steps);
    moving.clear();
    for (int id : joints) moving.insert(id - 1);
    for (int k = 1; k <= n; ++k) {
        for (int id : joints) {
            int j = id - 1;
            ref[j] = move.start[j] + move.delta[j] * k / n;
        }
        tick();
    }
    moving.clear();
}

void Arm::dash(const Vec& goal, const std::vector<int>& joints, double top) {
    check_speed(top);
    const Move move(ref, goal, joints);
    const Vec keep = trim;
    moving.clear();
    for (int id : joints) moving.insert(id - 1);
    most = static_cast<int>(top) + 2;
    auto advance = [&] {
        tick();
        for (int id : joints) trim[id - 1] = keep[id - 1];
    };
    auto finish = [&] { moving.clear(); most = 4; };

    try {
        double x = 0., velocity = 0.;
        while (x < move.far - 1e-6) {
            const bool first = (x == 0.);
            const double stop = std::sqrt(6. * std::max(move.far - x, 0.));
            velocity = std::min({velocity + 3., top, std::max(stop, 2.)});
            x = std::min(x + velocity, move.far);
            if (!first) {
                for (int wait = 0; wait <= 30; ++wait) {
                    const auto late = std::find_if(joints.begin(), joints.end(), [&](int id) {
                        return std::abs(sent[id - 1] - at[id - 1]) > 60.;
                    });
                    if (late == joints.end()) break;
                    if (wait == 30) throw fault(5 + 3 * (*late - 1));
                    advance();
                }
            }
            for (int id : joints) {
                int j = id - 1;
                ref[j] = move.start[j] + move.delta[j] * x / move.far;
            }
            advance();
        }
    } catch (...) {
        finish();
        throw;
    }
    finish();
}

void Arm::settle(int limit, double close) {
    for (int k = 0; k < limit; ++k) {
        tick();
        if (k > 6 && distance5(lag, Vec{}) <= close) break;
    }
}

void Arm::power(bool on) {
    for (int j = 0; j < 5; ++j) {
        const auto& m = so101_profile[j];
        if (m.air_limit <= m.limit) continue;
        const int value = on ? m.air_limit : m.limit;
        send_and_verify(j + 1, 48, value, so101_write_frame(j + 1, 48, value, on));
    }
}

double Arm::height(const Vec&) const {
    throw Trouble("flight requires a simulated arm height model");
}

void Arm::fly(const std::vector<Vec>& way, double top, bool feel) {
    constexpr Vec delay{.17, .13, .16, .13, .12, .12};
    constexpr double step = .025;
    std::vector<Vec> points{ref};
    std::vector<double> length{0.};
    const Vec* previous = &ref;
    for (const auto& point : way) {
        // The half-count test compares adjacent original samples. Distances
        // are then accumulated between the retained waypoints.
        if (distance5(point, *previous) > .5) {
            length.push_back(length.back() + distance5(point, points.back()));
            points.push_back(point);
        }
        previous = &point;
    }
    if (points.size() < 2) return;
    check_speed(top);
    const double far = length.back();
    const auto interp = [&](double x, int axis) {
        if (x >= far) return points.back()[axis];
        const auto right = std::upper_bound(length.begin(), length.end(), x);
        const size_t i = static_cast<size_t>(right - length.begin() - 1);
        if (x == length[i]) return points[i][axis];
        const double slope = (points[i + 1][axis] - points[i][axis]) /
                             (length[i + 1] - length[i]);
        return slope * (x - length[i]) + points[i][axis];
    };

    const double max_v = top / .05;
    const double acc = 5000. * max_v / 1200.;
    const Vec keep = trim;
    moving = {0, 1, 2, 3, 4};
    most = static_cast<int>(top * step / .05 * 1.8) + 3;
    const bool boost = top > 24. && far > 60.;
    const double old_step = tick_step;
    double x = 0., v = 0.;
    int wait = 0;
    Vec offset{}, free{};
    for (int j = 0; j < 6; ++j) {
        offset[j] = has_at ? at[j] - sent[j] : 0.;
        free[j] = sent[j] + offset[j];
    }
    std::array<bool, 5> slow{};

    // Predict the unconstrained joint response. Trim is restored only after
    // a successful step, as in the reference's exception path.
    const auto advance = [&](double t) {
        for (int j = 0; j < 5; ++j)
            trail[j] = std::min(std::abs(sent[j] - free[j]), 260.);
        tick();
        std::copy_n(keep.begin(), 5, trim.begin());
        const double h = bus.now() - t;
        for (int j = 0; j < 6; ++j)
            free[j] += (sent[j] + offset[j] - free[j]) * (1. - std::exp(-h / delay[j]));
    };
    const auto finish = [&] {
        tick_step = old_step;
        trail.fill(0.);
        moving.clear();
        most = 4;
        if (boost) power(false);
    };

    try {
        if (boost) power(true);
        tick_step = step;
        double last = bus.now();
        while (x < far - .3 || (v > 1e-6 && x < far)) {
            std::array<double, 5> gap{};
            if (x > 0.)
                for (int j = 0; j < 5; ++j) gap[j] = std::abs(at[j] - free[j]);
            const double n = bus.now();
            const double dt = std::clamp(n - last, step, .08);
            last = n;
            const int late = static_cast<int>(std::max_element(gap.begin(), gap.end()) - gap.begin());

            if (feel && std::max({gap[1], gap[2], gap[3]}) > 24.) {
                if (++hit >= 4) {
                    for (int j = 0; j < 5; ++j) ref[j] = sent[j] - trim[j];
                    throw Down{};
                }
            } else if (feel) {
                hit = 0;
            }
            if (gap[late] > 45. && v > 0.) {
                ++wait;
                v = std::max(v - 3. * acc * dt, 0.);
                if (!slow[late] && wait > 4) {
                    slow[late] = true;
                    write(late + 1, 46, SO101_FASTCAP);
                }
                if (wait > 60) throw fault(5 + 3 * late);
            } else {
                wait = 0;
                const double stop = std::sqrt(2. * acc * std::max(far - x, 0.));
                v = std::min({v + acc * dt, max_v, std::max(stop, 40.)});
            }

            x = std::min(x + v * dt, far);
            Vec planned{};
            for (int j = 0; j < 5; ++j) planned[j] = interp(x, j);
            planned[5] = ref[5] + (!jawto || height(at) < 30. ? 0. :
                                   std::clamp(*jawto - ref[5], -2., 2.));
            for (int j = 0; j < 5; ++j)
                ref[j] = interp(std::min(x + v * delay[j], far), j);
            ref[5] = planned[5];

            if (top > 8. && v > 0. && height(at) < height(planned) - 7. && height(at) < 34.) {
                v = std::max(v - 4. * acc * dt, 0.);
                ++low;
            }
            advance(last);
        }
        for (int k = 0; k < 6; ++k) advance(bus.now());
        for (int k = 0; k < 40 && distance5(sent, at) >= 45.; ++k)
            advance(bus.now());
    } catch (...) {
        finish();
        throw;
    }
    finish();
}

void Arm::freeze(const Vec& start, int hold_ticks) {
    if (!live || !(ref[1] > start[1] + 40. || ref[2] < start[2] - 40.)) return;
    part = "frozen";
    if (test_freeze) most = 4;
    for (int attempt = 0; attempt < 3; ++attempt) {
        try {
            Vec positions{};
            for (int j = 0; j < 6; ++j) positions[j] = pos(j + 1);
            trim.fill(0.);
            for (int j = 0; j < 6; ++j)
                ref[j] = std::abs(positions[j] - sent[j]) > 45. ? positions[j] : sent[j];
            if (test_freeze) {
                // speedtest and still reset all targets and return each
                // arm joint to its ordinary tester power and speed.
                for (int j = 0; j < 6; ++j) sent[j] = std::nearbyint(ref[j]);
                for (int j = 0; j < 6; ++j)
                    write(j + 1, 42, static_cast<int>(bounded(j, sent[j])));
                for (int j = 0; j < 5; ++j) {
                    write(j + 1, 48, so101_profile[j].limit);
                    write(j + 1, 46, 620);
                }
            }
            break;
        } catch (const std::exception&) {
            // Retry the entire six-joint snapshot. No partial hold targets.
        }
    }
    // Simulated hand-support interval. Continue sampling without accumulating
    // new strikes or sag corrections during the hold.
    for (int k = 0; k < hold_ticks; ++k) {
        try {
            tick(false);
        } catch (const std::exception&) {
            bus.sleep(.05);
        }
    }
}

void require_folded(const Vec& c, int shoulder_max) {
    if (c[1] < shoulder_max && c[2] > 2900. && c[3] >= 1600. && c[3] <= 2700.
        && c[5] >= 2048. && c[5] <= 2290.) return;
    std::ostringstream msg;
    msg << "the arm is not folded the way I expect: [";
    for (int j = 0; j < 6; ++j) msg << (j ? ", " : "") << static_cast<int>(c[j]);
    throw Trouble(msg.str() + "]");
}

Result run_checked(Arm& arm, const std::function<void(Vec&, Result&)>& routine) {
    Vec start{};
    Result result;
    auto hold = [&] {
        if (start[1] == 0.) return;
        auto* operator_bus = dynamic_cast<OperatorSupport*>(&arm.bus);
        if (!operator_bus) { arm.freeze(start); return; }
        arm.freeze(start, 0);
        if (arm.part == "frozen") operator_bus->support(arm, result.why);
    };
    try {
        try {
            routine(start, result);
        } catch (const Interrupt&) {
            result.why = "stopped by you";
            hold();
        } catch (const std::exception& e) {
            result.why = std::string("STOPPED: ") + e.what();
            hold();
        }
    } catch (...) {
        if (arm.live) arm.off();
        throw;
    }
    result.off = !arm.live || arm.off();
    return result;
}

}  // namespace so
