// Offline SO-101 planning. Units: joint radians, plate millimetres, arm metres.
#pragma once

#include "common.hpp"
#include <array>
#include <functional>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace so {

using V2 = std::array<double, 2>;
using V3 = std::array<double, 3>;
using M3 = std::array<V3, 3>;
using Base = std::array<double, 4>; // x, y, yaw, z
using Camera = std::array<double, 8>;

double radians(double deg);
double degrees(double rad);
double py_round(double x, int precision=1);
double np_round(double x, int precision=1);
double norm2(const V2& v);
double norm3(const V3& v);
V3 matvec(const M3& m, const V3& v);
M3 matmul(const M3& a, const M3& b);
M3 transpose(const M3& a);
M3 rotz(double rad);

struct FK {
    V3 p;
    M3 R;
    std::array<double, 30> weighted; // 6x5, column-major, orientation rows multiplied by 0.1
    std::array<V3, 5> axes; // unscaled angular Jacobian columns
};

struct IK {
    Vec q;
    double miss, lean, twist;
    double cost() const { return miss + lean + twist; }
    bool accepted() const { return miss < 1.5 && lean < 4 && twist < 5; }
};

FK kinematics(const Vec& q);
const Vec& arm_lower();
const Vec& arm_upper();
Vec rad(const Vec& counts);
Vec cnt(const Vec& q);

struct Link {
    Camera cam{};
    Base b{};
    M3 R{};
    V3 t{};
    Vec e{}, lo{}, hi{};
    std::optional<V2> slope;
    double lean = 0, pitch = 0;
    explicit Link(int calibration=3);
    void set_base(const Base& base);
    void update_limits();
    V3 arm(const V3& p) const;
    V3 plate(const V3& p) const;
    V3 side(const V3& v) const; // plate direction -> arm direction
    Vec q(const Vec& counts) const;
    Vec c(const Vec& q) const;
    IK ik(const V3& target, const V3& side, const Vec& seed) const;
};

Link link_only(double reach=270., double phi=0.);
Link link_and_cam(); // archived matview calibration
Link corrected(const Link& link, double turn, const V2& shift);
double bearing(const Link& link, const V2& target);

// Shown-spot checks (pick.py). Empty results mean no usable solution.
std::optional<Vec> straight(const Vec& counts);
std::optional<Vec> raise_to(const Vec& counts, double dz);
std::string check_shown(const Vec& counts); // empty if valid

// Preserve the reference input order for equal scores and unreachable names.
using Things = std::vector<std::pair<std::string, Vec>>; // x, y, yaw, length, width, height
using Tried = std::map<std::string, std::vector<int>>;
using Views = std::map<int, double>;
struct Fixture { V2 c, size; double height; };
struct PlanConfig {
    double max_pitch = 0, jaw_correction = 3.3;
    double thin = 9, low = 6, narrow = 2.5;
    bool plate_sort = false;
    bool grip_screen = false; // live plate only, including preview and every replan
    std::set<std::string> slipped;
    double GROUND=8., PAD=2.3, WIDEST=29., GAP=5., LEAN=7.;
    double MINROOM=-1.5, WIDEST_GRIP=22., VIEWS=3.;
    Views VIEW;
    std::set<std::string> ONLY, WAIT, ROUND;
    std::vector<Fixture> FIX{
        {{-29,-18},{6,18},18}, {{-22,-24},{20,6},18},
        {{15,-20},{10,10},10}, {{-20,-13},{9,6},10}
    };
    void set_free(); // free-mat simulator fixtures, view weights, ground, room
};
extern thread_local PlanConfig plan;

// Enable the exact repeated-state shortcut for the lifetime of this scope.
bool previewing();
class Preview {
    bool previous;
public:
    Preview();
    ~Preview();
    Preview(const Preview&) = delete;
    Preview& operator=(const Preview&) = delete;
};

using Corners = std::array<V2, 4>;
Corners corners(const V2& c, const V2& u, double l, double w);
double room(const Corners& a, const Corners& b);

struct Grip {
    double reach_pitch=0;
    double score=0, fix=0, loose=0, room=0;
    std::string near;
    bool head=false;
    double lean_by=0, gap=0;
    V2 u{};
    double wide=0;
    int turn=0;
    double grip=0, open=0;
    V2 T{};
    double miss=0, lean=0, twist=0;
    int roll=0;
    V3 side{};
    Vec q{};
    std::optional<bool> high;
    bool accepted() const { return miss < 1.5 && lean < 4 && twist < 5; }
};
using Todo = std::vector<std::pair<std::string, Grip>>;
using Order = std::pair<Todo, std::vector<std::string>>;
std::vector<Grip> options(const std::string& k, const Things& things, const Link& link,
                          std::optional<double> pad={}, double up=3.);
std::vector<Grip> grips(const std::string& k, const Things& things,
                        const std::vector<int>& tried={});
bool reachable(Grip& o, const Link& link, double up=3.);
bool reach(const Link& link, Grip& o);
double seen(int turn);
Order order(const Things& things, const Link& link, const Tried& tried={}, bool first=false);

// armview.view enumerates five seeds per angle. Visibility is supplied by
// an offline geometry evaluator for the pair of fingertip positions.
using Share = std::function<V2(const Vec&, const Link&)>;
Views view(const Link& link, const Share& visibility, const V2& at={8.,-10.});

} // namespace so
