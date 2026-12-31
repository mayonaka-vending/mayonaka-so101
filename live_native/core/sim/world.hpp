#pragma once

#include "control/control.hpp"
#include "plan/plan.hpp"
#include "feedback/trace.hpp"
#include "plant/abi.h"
#include "thermal.hpp"

#include <optional>
#include <array>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <map>
#include <nlohmann/json.hpp>
#include <mujoco/mujoco.h>

namespace so {
using Json = nlohmann::json;
namespace fs = std::filesystem;
struct Random {
    using Word = __uint128_t;
    Word state, inc;
    explicit Random(const Json& init);
    uint64_t next();
    double uniform();
    double normal(double scale);
};

class ProbePlant;
class World final : public Bus {
    friend class ProbePlant;
    ProbePlant* const probe;
    std::unique_ptr<mjModel,decltype(&mj_deleteModel)> model;
    std::unique_ptr<mjData,decltype(&mj_deleteData)> data;
    Batch batch{};
    std::array<int,8> ids{};
    std::array<int,6> velocity{};
    std::array<std::array<uint8_t,71>,6> mem;
    Vec goal{},filtered{},setpoint{},zero{},lag{},friction{};
    std::array<bool,6> enabled{};
    Random rng;
    bool initialized=false, running=false, washer=false, interrupted=false;
    bool sort_limits=false;
    std::optional<sim::MotorHeat> heat;
    std::optional<double> test_mass_g;
    std::ofstream heat_trace;
    uint64_t heat_start_step=0;
    std::function<void(double,const Vec&,const V3&,const V3&)> site_observer;
    int read_index=0, dropped=0;
    double time=0., remainder=0., at_time=0., write_delay=.0008, state_delay=.0008, read_delay=.0008;
    std::string fault, phase;
    std::vector<V2> bands;
    std::vector<double> constraint, generalized, forces;
    std::vector<int> tags, labels;
    std::vector<std::string> names;
    std::map<std::string,double> hits;
    std::ofstream events;
    Trace diagnostics;
    fs::path output;
    uint64_t advances=0, ticks=0, watches=0, reads=0, writes=0, steps=0, logged=0;
    template<class T> void put(T x) { events.write(reinterpret_cast<const char*>(&x),sizeof x); }
    void put_vec(const double* x,size_t size=6) {
        events.write(reinterpret_cast<const char*>(x),static_cast<std::streamsize>(size*sizeof(double)));
    }
    double assist_torque(double angle) const;
    double poll_time=0.;
    void advance();
    void observe_contacts();
    Packet exchange(const Packet&,int,int);
public:
    World(const fs::path& path,const fs::path& out,const Json& config, ProbePlant* study=nullptr);
    double now() const override { return time; }
    void sleep(double dt) override;
    Packet talk(const Packet&,int,int) override;
    void before(const Arm&,bool watch) override;
    void after(const Arm&,bool watch) override;
    void measured(const Arm&,double total_ma,double min_volts,int max_temp) override;
    void record() { diagnostics.start(); }
    Json finish(bool confirmed=true);
    V2 tip() const;
    V3 tip_m() const {
        const auto* p=data->site_xpos+3*ids[6];
        return {p[0],p[1],p[2]};
    }
    void enable_sort_limits() { sort_limits=true; }
    void enable_heating(const sim::MotorHeat& model);
    void set_test_mass(double grams);
    const std::string& current_phase() const { return phase; }
    // Optional bench diagnostics at each physics batch. The last argument
    // is the gripper site's local X axis expressed in world coordinates.
    void observe_test_site(std::function<void(double,const Vec&,const V3&,const V3&)> callback) {
        site_observer=std::move(callback);
    }
    std::pair<V3,M3> pose(const std::string& body) const;
    std::pair<V2,M3> object() const;
};
}
