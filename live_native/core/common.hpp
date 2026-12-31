#pragma once
#include <array>
#include "packet.hpp"
#include <cstdint>
#include <exception>
#include <stdexcept>
#include <string>
#include <vector>
namespace so {
using Vec = std::array<double,6>;
struct Trouble : std::runtime_error { using std::runtime_error::runtime_error; };
struct Interrupt {};
struct Down : std::exception {};
struct Arm;
struct Bus {
    virtual ~Bus() = default;
    virtual double now() const = 0;
    virtual void sleep(double seconds) = 0;
    virtual Packet talk(const Packet&, int id, int size) = 0;
    virtual void before(const Arm&, bool watch) = 0;
    virtual void after(const Arm&, bool watch) = 0;
    virtual void measured(const Arm&, double total_ma, double min_volts, int max_temp) = 0;
};
struct Result {
    std::string why = "finished normally";
    bool off = false;
    std::vector<std::array<double,2>> holds;
    bool still_holding = false;
    double grip = -1;
};
}
