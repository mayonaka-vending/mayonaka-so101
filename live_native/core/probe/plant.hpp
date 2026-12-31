#pragma once
#include "sim/world.hpp"

namespace so {
// A study is scoped to one offline World. Legacy scenes have no attached study.
struct ProbeProfile {
    bool zero_i=false, assist=false, loaded=false;
    int stiffness=0;
    static ProbeProfile parse(std::string name);
};

class ProbePlant {
public:
    explicit ProbePlant(ProbeProfile p) : profile(p) {}
    const ProbeProfile profile;
    void setup(World&,const Json&);
    void settled(const World&);
    void observe(const World&);
    void log_tick(const World&,const Arm&);
    uint64_t replay(World&,const Json&,int lead_ms,const fs::path& out);
    Json report(const World&);
    double shoulder_angle(const World&) const;
private:
    std::array<int,6> qb{};
    int slide=-1, mat=-1, desk=-1, plate=-1;
    std::vector<bool> hand;
    std::vector<double> start;
    std::ofstream trace;
    double normal=0, desk_n=0, plate_n=0, depth=0, travel=0;
    double peak=0, rebound=0, mat_peak=0, desk_peak=0, plate_peak=0, depth_peak=0;
    double peak_band=0, cap_excess=0;
    Vec peak_play{}, min_caps{100,100,100,100,100,100};
    int observations=0;
    Json reference=Json::object();
    void seat(World&,const Json&);
};
} // namespace so
