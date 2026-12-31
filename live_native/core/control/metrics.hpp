#pragma once
#include "common.hpp"
#include <optional>

namespace so {
// Offline exercise summaries. As in the reference the rounded speed peak
// determines the end of the speed ladder. Other metrics are diagnostic.
struct PickReport {
    std::optional<Vec> target;
    std::optional<std::array<double,3>> above_mm, at_block_mm;
    bool gripped=false, checked=false;
};
struct StillReport {
    struct Round { double seconds; std::array<double,3> by_motors_mm; };
    double planned_miss_mm = 0.;
    bool started = false;
    std::vector<Round> rounds;
};
struct SwingReport {
    double asked=0., real=0., over=0., mA=0., volts=0., off=0.;
    int effort=0;
    std::optional<double> seconds, tick_ms;
    std::string stopped;
    std::vector<double> trails;
};
struct SpeedReport {
    std::array<std::vector<SwingReport>, 5> joints;
    std::array<bool, 5> started{};
    std::vector<SwingReport> together;
};
}
