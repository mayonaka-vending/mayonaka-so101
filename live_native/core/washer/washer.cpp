// Offline pick-and-place control, following clear.py and trace.py.
// Coordinates in the work frame are millimetres. Public servo IDs are
// one-based, arrays and Arm::moving use zero-based joint indices.
#include "washer.hpp"
#include "../control/control.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <future>
#include <thread>
#include <limits>
#include <set>
#include <sstream>
#include <tuple>
#include <utility>

namespace so {
namespace {

using std::abs;
using std::clamp;
using std::max;
using std::min;
using std::optional;
using std::string;
using std::vector;
using Todo = vector<std::pair<string, Grip>>;

constexpr double high_z = 22, low_z = 6, safe_z = 42, reach_m = .205;
constexpr double air_speed = 60, carry_speed = 30, fold_speed = 26, vertical_speed = 20;
constexpr double shut = 2048, ease = 22, touched = 24, felt_lag = 13, trim_limit = 60;
constexpr double hard_stop = 45, thin_mm = 9, pinch = 6;
constexpr int camera_rest = 26, max_tries = 3;
constexpr V2 mat_tap{-30, 60};
const vector<V2> drop_spots{
    {-55,55}, {-80,55}, {-105,55}, {-55,80}, {-80,80}, {-105,80}, {-60,30}, {-85,30}
};
const vector<vector<int>> joint_pairs{{2,3}, {4,1}};
const vector<vector<int>> straight_groups{{2,3}, {4,1}, {5}};

struct TooFar : Trouble {
    TooFar() : Trouble("that spot is out of reach") {}
};

double jaw_counts(double mm) { return 2187 + (mm + plan.jaw_correction - 18.3) / .127; }
double opening(double mm) { return clamp(jaw_counts(mm), shut, 2290.); }

template<size_t N> V2 xy(const std::array<double,N>& a) { return {a[0], a[1]}; }
V2 add(V2 a, V2 b) { return {a[0]+b[0], a[1]+b[1]}; }
V2 sub(V2 a, V2 b) { return {a[0]-b[0], a[1]-b[1]}; }
V2 scale(V2 a, double w) { return {a[0]*w, a[1]*w}; }
V2 rounded(V2 a) { return {np_round(a[0]), np_round(a[1])}; }
double length(V2 a) { return std::hypot(a[0],a[1]); }
V3 tool_point(V2 a, double z) { return {a[0], a[1], 8+z+11}; }

double max_diff(const Vec& a, const Vec& b, int begin = 0, int end = 5) {
    double d = 0;
    for (int i = begin; i < end; ++i) d = max(d, abs(a[i]-b[i]));
    return d;
}

void steer(V2& offset, V2 err, double gain, double step, double bound) {
    for (int i = 0; i < 2; ++i)
        offset[i] = clamp(offset[i] + gain * clamp(err[i], -step, step), -bound, bound);
}

Vec roll_start(Vec q, double roll) {
    q[4] = roll;
    q[5] = 0;
    return q;
}

struct Clear final : Arm {
    Link k;
    WashResult& result;
    double dz = 0, calm = 0, sunk = 0;
    bool full = false;
    vector<Fixture> tall;

    Clear(Bus& b, Link link, WashResult& out) : Arm(b), k(std::move(link)), result(out) {
        quick = air_speed > 4;
    }
    Vec now() const { return k.q(ref); }
    V3 here() const { return k.plate(kinematics(now()).p); }
    double height(const Vec& counts) const override {
        return k.plate(kinematics(k.q(counts)).p)[2]-19;
    }
    Vec target(Vec q) const {
        auto c = k.c(q);
        c[5] = ref[5];
        return c;
    }
    V3 side(double angle) const {
        const double a = radians(angle);
        return k.side({std::cos(a),std::sin(a),0});
    }

    void straight(V2 T, double z, V3 axis, double step = 9, bool contact = false, double air = 0);
    void glide(V2 T, double z, V3 axis, double top, bool contact = false);
    void hop(V2 T, double z, V3 axis, double air, bool must = true);
    void over(V2 T, V3 axis);
    double clearance(V2 a, double za, V2 b, double zb) const;
    void turn(V3 axis);
    void jaw(double gap);
    V2 drift(V2 T) const;
    void setdown(V2 T, V3 axis, double z);
    void hold_contact();
    double measure_gap(const Vec& keep);
    optional<double> feel(V2 T, V3 axis, double floor);
    optional<double> probe(V2 T, V3 axis, double floor = 0);
    optional<double> tap(V2 T, V3 axis);
    double near(double wide, const Vec* keep = nullptr);
    optional<double> close_jaw(double extra = 0, optional<double> wide = {});
    optional<double> close_low(V2 T, V3 axis, double z, double press, double wide, bool soft);
};

// Keep the interpolation order of a + (b - a) * i / n. Replacing i / n
// with a precomputed fraction can change the IK solution by a servo count.
V3 interpolate(V3 a, V3 delta, int i, int n) {
    for (int j = 0; j < 3; ++j) a[j] += delta[j] * i / n;
    return a;
}

void Clear::straight(V2 T, double z, V3 axis, double step, bool contact, double air) {
    const V3 a = here(), b = tool_point(T,z);
    const V3 delta{b[0]-a[0], b[1]-a[1], b[2]-a[2]};
    const double lateral = length(xy(delta));
    const bool rough = air == carry_speed && air_speed > 24;
    if (min(a[2]-19,z) < high_z-14+min(dz,0.)) air = 0;
    if (air > 4) step = 10;
    const int n = max(int(std::ceil(norm3(delta)/step)), 1);
    auto q = now();
    vector<Vec> way;
    if (air > 4 && z >= safe_z-1 && a[2]-19 < safe_z-8 && lateral > 12) {
        try {
            straight(xy(a),z,axis,9,false,9);
            return straight(T,z,axis,9,false,air);
        } catch (const TooFar&) {}
    }
    for (int i = 1; i <= n; ++i) {
        const auto pose = k.ik(k.arm(interpolate(a,delta,i,n)),axis,q);
        q = pose.q;
        if (pose.miss > 3 || pose.lean > 6) throw TooFar{};
        const auto c = target(q);
        if (air > 4) {
            way.push_back(c);
            continue;
        }
        for (const auto& js : straight_groups) {
            if (std::any_of(js.begin(), js.end(), [&](int j){ return abs(c[j-1]-ref[j-1]) > .5; }))
                go(c,js,contact || step < 4 ? 2.5 : 3.5);
            if (contact) {
                hit = max_diff(lag,Vec{},1,4) > touched ? hit+1 : 0;
                if (hit >= 2) throw Down{};
            }
        }
    }
    if (!way.empty()) {
        const double limit = lateral > 4 || full ? 9 : vertical_speed;
        fly(way,min(a[2]-19,z)-min(dz,0.) >= safe_z-6 ? air : min(air,limit));
        if (rough) return rest(4);
    }
    settle(40,4);
}

void Clear::glide(V2 T, double z, V3 axis, double top, bool contact) {
    const V3 a = here(), b = tool_point(T,z);
    const V3 delta{b[0]-a[0],b[1]-a[1],b[2]-a[2]};
    const int n = max(int(std::ceil(norm3(delta)/4)),1);
    auto q = now();
    vector<Vec> way;
    for (int i = 1; i <= n; ++i) {
        auto pose = k.ik(k.arm(interpolate(a,delta,i,n)),axis,q);
        q = pose.q;
        if (pose.miss > 3 || pose.lean > 6) throw TooFar{};
        way.push_back(target(q));
    }
    fly(way,top,contact);
    settle(30,4);
}

void Clear::hop(V2 T, double z, V3 axis, double air, bool must) {
    const auto start = now();
    const auto p = k.arm(tool_point(T,z));
    auto best = k.ik(p,axis,start);
    for (double roll : {.8,-.8}) {
        const auto candidate = k.ik(p,axis,roll_start(start,roll));
        if (candidate.miss+candidate.lean+candidate.twist < best.miss+best.lean+best.twist)
            best = candidate;
    }
    const auto c = target(best.q);
    double lowest = std::numeric_limits<double>::infinity();
    for (int i = 0; i <= 16; ++i) {
        auto sample = ref;
        for (int j = 0; j < 6; ++j) sample[j] += (c[j]-ref[j])*(i/16.);
        lowest = min(lowest,height(sample));
    }
    if (best.miss > 2 || best.lean > 4 || lowest < min(safe_z,z)-9) {
        turn(axis);
        if (must) straight(T,z,axis,9,false,air);
        return;
    }
    fly({c},air);
    rest(3);
}

double Clear::clearance(V2 a, double za, V2 b, double zb) const {
    double space = 99;
    for (int i = 0; i <= 24; ++i) {
        const double t = i*(1./24), z = za+(zb-za)*t;
        const V2 p = add(a,scale(sub(b,a),t));
        auto check = [&](const Fixture& f) {
            if (abs(p[0]-f.c[0]) < f.size[0]/2+20 && abs(p[1]-f.c[1]) < f.size[1]/2+20)
                space = min(space,z-f.height+(length(sub(p,b)) < 25 ? 3 : 0));
        };
        for (const auto& f : plan.FIX) check(f);
        for (const auto& f : tall) check(f);
    }
    return space;
}

void Clear::over(V2 T, V3 axis) {
    const auto p = here();
    if (p[2]-19 < safe_z-6) straight(xy(p),safe_z,axis,9,false,9);
    const Vec before = ref;
    hop(T,safe_z,axis,air_speed,false);
    if (max_diff(ref,before) > 1) return;
    turn(axis);
    for (double weight : {1.,.85,.7,.55,.4,.25,.1,0.}) {
        const auto mid = add(xy(p),scale(sub(T,xy(p)),weight));
        for (double z : {36.,32.,28.,25.,22.}) {
            if (weight < 1) {
                if (clearance(mid,safe_z,T,z) < 6) continue;
                const auto pose = k.ik(k.arm(tool_point(T,z+min(dz,0.))),axis,now());
                if (pose.miss >= 1.5 || pose.lean >= 4) continue;
            }
            try {
                straight(mid,safe_z,axis,9,false,air_speed);
                if (weight < 1) straight(T,z+min(dz,0.),axis,9,false,6);
                return;
            } catch (const TooFar&) { break; }
        }
    }
    throw TooFar{};
}

void Clear::turn(V3 axis) {
    const auto start = now();
    const auto p = kinematics(start).p;
    auto best = k.ik(p,axis,start);
    for (double roll : {0.,.8,-.8}) {
        auto pose = k.ik(p,axis,roll_start(start,roll));
        if (pose.twist < best.twist) best = pose;
    }
    auto c = target(best.q);
    dash(c,{5,1},carry_speed);
    dash(c,{2,3},carry_speed);
    dash(c,{4},carry_speed);
}

void Clear::jaw(double gap) {
    auto c = ref;
    c[5] = opening(gap);
    go(c,{6},4);
    rest(4);
}


// Contact feedback uses the tips, 11 mm below the tool point. A tilted
// hand has a nonzero difference even at zero tool-point error.
V2 Clear::drift(V2 T) const {
    auto pose = kinematics(k.q(at));
    for (int i = 0; i < 3; ++i) pose.p[i] += .011 * pose.R[i][2];
    return sub(T,xy(k.plate(pose.p)));
}

void Clear::hold_contact() {
    for (int i = 0; i < 5; ++i) {
        ref[i] = at[i];
        trim[i] = clamp(sent[i]-at[i],-trim_limit,trim_limit);
    }
}

void Clear::setdown(V2 T, V3 axis, double z) {
    glide(xy(here()),z+4,axis,4);
    straight(T,z+4,axis,2);
    rest(6);
    settle(30,2);
    const auto keep = trim;
    V2 offset{};
    auto q = now();
    for (int i = 0; i < 8; ++i) {
        steer(offset,drift(T),.5,2,8);
        q = k.ik(k.arm(tool_point(add(T,offset),z+3.5-.5*i)),axis,q).q;
        auto c = target(q);
        bool hard = false;
        for (const auto& js : joint_pairs) {
            const int a = js[0]-1, b = js[1]-1;
            const double da = c[a]-ref[a], db = c[b]-ref[b];
            const int n = max(int(std::ceil(max(abs(da),abs(db))/3)),1);
            moving = {a,b};
            for (int j = 0; j < n; ++j) {
                if (height(at) < z+2.5 && max_diff(sent,at,1,4) > hard_stop) {
                    hard = true;
                    break;
                }
                ref[a] += da/n;
                ref[b] += db/n;
                tick();
                trim = keep;
            }
            if (hard) break;
        }
        moving.clear();
        tick();
        trim = keep;
        if (hard) break;
    }
    hold_contact();
}

double Clear::measure_gap(const Vec& keep) {
    double sum = 0;
    for (int i = 0; i < 4; ++i) {
        tick();
        trim = keep;
        sum += height(at)-height(sent);
    }
    return sum/4;
}

// Suspend sag compensation while feeling. At contact, transfer the
// measured position and residual demand into the reference and trim.
optional<double> Clear::feel(V2 T, V3 axis, double floor) {
    glide(T,floor+9+dz,axis,7);
    rest(4);
    settle(30,2);
    const auto keep = trim;
    int late = 0;
    auto q = now();
    double z = floor+8, h = 0, gap = 0;
    const double mat = floor+dz;
    V2 offset{};
    optional<double> found;
    for (int i = 0; i < 60; ++i) {
        const auto p = add(T,offset);
        q = k.ik(k.arm({p[0],p[1],8+z+dz+11}),axis,q).q;
        const auto c = target(q);
        for (const auto& js : joint_pairs) {
            go(c,js,3);
            trim = keep;
        }
        gap = measure_gap(keep);
        h = height(at);
        auto err = drift(T);
        result.felt.push_back({part,py_round(z+dz),py_round(h),py_round(gap,2),py_round(length(err))});
        late = gap > .9 ? late+1 : 0;
        if (late >= 2 || gap > 1.6) {
            found = h+gap;
            break;
        }
        if (h < mat-(plan.plate_sort && part=="tap" ? 12. : 5.5)) break;
        steer(offset,err,.5,3,14);
        z -= gap < -4 && h > mat+3.5 ? 2 : 1;
    }
    if (!found && gap > 1 && abs(h+gap-mat) < (plan.plate_sort && part=="tap" ? 12. : 1.5)) found = h+gap;
    hold_contact();
    return found;
}

optional<double> Clear::probe(V2 T, V3 axis, double floor) {
    if (floor != 0) return feel(T,axis,floor);
    straight(T,5+dz,axis,2);
    rest(6);
    settle(30,2);
    const auto keep = trim;
    int late = 0;
    auto q = now();
    double base = 0;
    optional<double> found;
    try {
        for (double z = 4; z >= -9; --z) {
            q = k.ik(k.arm({T[0],T[1],8+z+dz+11}),axis,q).q;
            auto c = target(q);
            for (const auto& js : joint_pairs) {
                go(c,js,1.5);
                trim = keep;
            }
            double seen = measure_gap(keep);
            double gap = height(at)-height(ref);
            if (z == 4) base = gap;
            if (z == 3) base = (base+gap)/2;
            late = gap-base > 1.6 && seen > 0 ? late+1 : 0;
            if (late >= 2) {
                found = height(at);
                break;
            }
        }
    } catch (...) {
        trim = keep;
        throw;
    }
    trim = keep;
    return found;
}

optional<double> Clear::tap(V2 T, V3 axis) {
    straight(T,high_z,axis,9,false,air_speed);
    auto z = probe(T,axis,-8);
    glide(T,high_z,axis,14);
    if (z) {
        *z += 8;
        const auto bound=plan.plate_sort ? 13. : 9.;
        dz = clamp(*z,-bound,bound);
        for (int i = 0; i < 2; ++i) {
            k.b[i] += k.slope.value()[i]*-dz;
            k.t[i] = k.b[i];
        }
        k.t[2] = k.b[3];
    }
    return z;
}

// Measure free jaw lag before using it as the contact threshold.
double Clear::near(double wide, const Vec* keep) {
    auto advance = [&] {
        tick();
        if (keep) trim = *keep;
    };
    vector<double> samples;
    moving = {5};
    const double end = max(jaw_counts(wide+5),shut+20);
    int hits = 0;
    for (int i = 0; i < 120 && ref[5] > end+1 && hits < 2; ++i) {
        ref[5] = max(ref[5]-4,end);
        advance();
        hits = at[5]-sent[5] > ease-4 ? hits+1 : 0;
    }
    for (int i = 0; i < 120 && ref[5] > max(jaw_counts(wide+3),shut+10) && hits < 2; ++i) {
        ref[5] -= 2;
        advance();
        samples.push_back(at[5]-sent[5]);
        hits = samples.back() > ease-4 ? hits+1 : 0;
    }
    if (samples.size() >= 5) {
        std::sort(samples.begin()+2,samples.end());
        const auto n = samples.size()-2;
        calm = (samples[2+n/2]+samples[2+(n-1)/2])/2;
    }
    return min(max(felt_lag,calm+5),ease-6);
}

optional<double> Clear::close_jaw(double extra, optional<double> wide) {
    const double need = wide ? near(*wide) : felt_lag;
    moving = {5};
    int hits = 0;
    optional<double> g;
    for (int i = 0; i < 240 && ref[5] > shut; ++i) {
        ref[5] -= 2;
        tick();
        hits = at[5]-sent[5] >= min(need+extra,ease-2) ? hits+1 : 0;
        if (hits >= 2) {
            if (at[5] > shut+40) g = at[5];
            break;
        }
    }
    moving.clear();
    return g;
}

optional<double> Clear::close_low(V2 T, V3 axis, double z, double press, double wide, bool soft) {
    const auto keep = trim, start = ref;
    auto advance = [&](int count=1) {
        for (int i = 0; i < count; ++i) {
            tick();
            trim = keep;
        }
    };
    const auto down = k.ik(k.arm({T[0],T[1],8+z-press+11}),axis,now());
    const auto c = target(down.q);
    const int n = max(int(std::ceil(max_diff(c,ref,1,4)/1.5)),1);
    V2 offset{};
    const auto q0 = k.ik(k.arm(tool_point(T,z)),axis,now()).q;
    const auto base = k.c(q0);
    for (int i = 0; i < n+(soft ? 4 : 0); ++i) {
        if (max(max_diff(sent,at,1,4),max_diff(ref,at,1,4)) > 55) break;
        if (soft) {
            steer(offset,drift(T),.4,2,8);
            double za = z-press*min((i+1.)/n,1.);
            auto cnts = k.c(k.ik(k.arm(tool_point(add(T,offset),za)),axis,q0).q);
            Vec step{};
            for (int j = 0; j < 5; ++j)
                step[j] = clamp(cnts[j]-base[j]+start[j]-ref[j],-3.,3.);
            for (const auto& js : joint_pairs) {
                moving = {js[0]-1,js[1]-1};
                for (int j : js) ref[j-1] += step[j-1];
                advance();
            }
        } else {
            moving = {1,2};
            for (int j : {1,2}) ref[j] += (c[j]-start[j])/n;
            advance();
            moving = {3};
            ref[3] += (c[3]-start[3])/n;
            advance();
        }
    }
    sunk = py_round(z-height(at));
    const auto need = near(wide,&keep);
    moving = {5};
    int hits = 0;
    optional<double> g;
    for (int i = 0; i < 240 && ref[5] > shut; ++i) {
        ref[5] -= 2;
        advance();
        const double threshold = at[5] <= jaw_counts(wide+1.5) ? need : need+8;
        hits = at[5]-sent[5] >= min(threshold,ease-2) ? hits+1 : 0;
        if (hits < 2) continue;
        if (soft && at[5] > shut+20) {
            const double was = at[5];
            ref[5] = max(min(ref[5],was-min(need+6,ease-1)),shut);
            advance(6);
            if (was-at[5] > 3) {
                hits = 0; // scraping the mat, continue closing
                continue;
            }
        }
        if (at[5] > shut+20) g = at[5];
        break;
    }
    if (g) {
        ref[5] = at[5] - min(pinch+max((calm != 0 ? calm : 9.)-5,0.),ease-1);
        advance(6);
    }
    if (soft) {
        moving = {1,2,3};
        for (int i = 0; i < 60; ++i) {
            if (max_diff(start,ref,1,4) < .5) break;
            for (int j = 1; j < 4; ++j) ref[j] += clamp(start[j]-ref[j],-5.,5.);
            advance();
        }
    }
    moving.clear();
    for (int j = 1; j < 4; ++j) ref[j] = start[j];
    advance(6);
    return g;
}

const Vec* lookup(const Things& objects, const string& id) {
    for (const auto& [key,v] : objects) if (key == id) return &v;
    return nullptr;
}

vector<string> keys(const Things& objects) {
    vector<string> names;
    for (const auto& o : objects) names.push_back(o.first);
    return names;
}

using Renames = std::map<string,string>;

void relabel(std::set<string>& labels, const Renames& ren,
             const std::set<string>* remove = nullptr) {
    std::set<string> out;
    for (const auto& id : labels) {
        if (ren.count(id)) out.insert(ren.at(id));
        if (remove && !remove->count(id)) out.insert(id);
    }
    labels = std::move(out);
}

bool alike(const Vec& x, const Vec& y) {
    const double ratio = max(x[3],x[4])/max({y[3],y[4],1.});
    return ratio > .5 && ratio < 2.;
}

auto distances(const Things& current, const Things& previous) {
    vector<std::tuple<double,string,string>> pairs;
    for (const auto& [a,v] : current) for (const auto& [b,w] : previous)
        pairs.emplace_back(length(sub(xy(v),xy(w))),a,b);
    std::sort(pairs.begin(),pairs.end());
    return pairs;
}

// Preserve the identity and attempt count of a piece across noisy pictures.
// The nearest matches claim an old label first, including ties by name.
struct Tracker {
    int count = 0;
    std::map<string,int> missed;
    std::map<string,V2> last;
    vector<V2> previous_odd;

    Things match(const Things& old, Things current) {
        Renames ren;
        std::set<string> claimed;
        for (const auto& [d,a,b] : distances(current,old)) {
            if (d < 9 && !ren.count(a) && !claimed.count(b)) {
                ren[a] = b;
                claimed.insert(b);
            }
        }
        for (auto& [id,v] : current) {
            if (!ren.count(id))
                ren[id] = (id.substr(0,1) == "m" ? "m" : "")+std::to_string(++count);
            id = ren.at(id);
        }
        for (auto* labels : {&plan.ONLY,&plan.WAIT,&plan.ROUND}) relabel(*labels,ren);
        return current;
    }

    Things sensible(const Things& old, const Things& current,
                    const string& id, bool held, bool shoved) {
        Things out, gone, odd;
        std::set<string> odd_names, changed;
        for (const auto& p : current) {
            if (lookup(old,p.first)) out.push_back(p);
            else {
                odd.push_back(p);
                odd_names.insert(p.first);
            }
        }
        for (const auto& p : old)
            if (!lookup(current,p.first) && !(p.first == id && held)) gone.push_back(p);
        Renames ren;
        for (const auto& [d,a,b] : distances(odd,gone)) {
            const Vec& v = *lookup(current,a);
            if (d >= 45 || ren.count(a) || changed.count(b) || !alike(v,*lookup(old,b))) continue;
            bool sure = shoved || b == id || (last.count(b) && length(sub(xy(v),last.at(b))) < 7);
            last[b] = xy(v);
            if (sure) {
                ren[a] = b;
                changed.insert(b);
                out.emplace_back(b,v);
            }
        }
        if (plan.plate_sort) {
            vector<V2> unclaimed;
            for (const auto& p:odd) if (!ren.count(p.first)) {
                auto pos=xy(p.second);
                unclaimed.push_back(pos);
                // Even a piece displaced more than 45 mm is credible once
                // two consecutive observations agree to within 5 mm.
                if (std::any_of(previous_odd.begin(),previous_odd.end(),
                          [&](V2 q){return length(sub(pos,q))<5.;})) {
                    ren[p.first]=p.first;
                    out.push_back(p);
                }
            }
            previous_odd=std::move(unclaimed);
        }
        for (auto* labels : {&plan.ONLY,&plan.WAIT}) relabel(*labels,ren,&odd_names);
        for (const auto& p : gone) {
            if (lookup(out,p.first) || p.first == id) missed.erase(p.first);
            else if (++missed[p.first] < 3) out.push_back(p);
        }
        for (const auto& p : current) {
            missed.erase(p.first);
            last.erase(p.first);
        }
        return out;
    }
};

struct Session {
    Clear& s;
    WashResult& got;
    Learn& learn;
    ProbePlan* study=nullptr;
    PlateHooks* hooks=nullptr;
    const PlateProfile* profile=nullptr;
    bool live_free=false,hard_surface=false;
    bool free_mode() const { return live_free || !profile; }
    Things things;
    Todo todo;
    Tracker tracker;
    Tried tried;
    vector<std::pair<int,double>> path;
    Vec home{};
    vector<V2> spots = drop_spots, all = drop_spots;
    V3 plate_at{};
    int consecutive_misses = 0;
    bool more = true;
    optional<Picture> early;
    string shifted_before;
    bool on_mat() const { return !profile || plan.GROUND==0.; }
    bool clearing() const { return profile && !hooks && !live_free; }
    struct Shot {
        Picture image;
        std::set<string> wait,only;
        Picture use() {
            if(image.visible) { plan.WAIT=wait; plan.ONLY=only; }
            return std::move(image);
        }
    };
    struct ViewsAtDrop { Shot current; optional<Shot> mat; };
    std::future<ViewsAtDrop> pending;
    // An interrupted tick must reach hold/shutdown before joining a vision
    // job. The enclosing Session outlives run_checked() and its callbacks.
    std::thread worker;
    ~Session(){
        if(worker.joinable())worker.join();
        if(pending.valid())pending.wait();
    }
    optional<Shot> early_mat;
    vector<std::pair<Picture,V2>> mats;
    Shot capture(bool mat,const Vec& at);
    void while_dropping();
    void check_mat();

    Session(Clear& arm, Learn& camera, Things objects)
        : s(arm), got(arm.result), learn(camera), things(std::move(objects)) {}

    void poll(int ticks) {
        for (int i = 0; i < ticks; ++i) s.tick();
    }
    void wait_worker(const string& name) {
        if(study) return; // instantaneous archived hand registration
        constexpr int waits[] = {1,1,3,4,3};
        auto n = got.worker_delays.size();
        int delay = n < 5 ? waits[n] : 3;
        got.worker_delays.emplace_back(name,delay);
        poll(delay);
    }
    template<class F> auto working(const string& name, F fn) {
        if(!profile) {
            auto answer=fn();
            wait_worker(name);
            return answer;
        }
        if(profile->virtual_delay) {
            int delay=profile->virtual_delay(name,things.empty());
            if(delay<0 || delay>10000) throw Trouble("invalid simulated job duration");
            auto answer=fn();
            got.worker_delays.emplace_back(name,delay);
            poll(delay);
            return answer;
        }
        const auto config=plan;
        auto compute=[config,fn](){
            plan=config;
            auto result=fn();
            return std::make_tuple(std::move(result),plan.WAIT,plan.ONLY);
        };
        std::packaged_task<decltype(compute())()> task(std::move(compute));
        auto job=task.get_future();
        worker=std::thread(std::move(task));
        while(job.wait_for(std::chrono::milliseconds(0))!=std::future_status::ready) s.tick();
        worker.join();
        auto [answer,wait,only]=job.get();
        if(name=="again") {
            plan.WAIT=std::move(wait);
            plan.ONLY=std::move(only);
        }
        return answer;
    }
    Link felt() const {
        auto k=s.k;
        if(!free_mode() && s.dz) {
            auto b=k.b;
            b[3]-=s.dz;
            k.set_base(b);
        }
        return k;
    }
    optional<Link> solve() {
        if(profile) return working("solve",[this,k=s.k,d=s.dz]{return learn.solve(k,d);});
        auto correction = learn.solve(s.k,s.dz);
        wait_worker("solve");
        return correction;
    }
    void plan_all() {
        std::tie(todo,got.skipped) = order(things,felt());
        got.order.clear();
        for (const auto& p : todo) got.order.push_back(p.first);
    }
    V2 away(V2 t) const {
        if(!study && free_mode()) return drop_spots.front();
        const double a=bearing(s.k,t);
        return xy(s.k.plate({reach_m*std::cos(a),reach_m*std::sin(a),0}));
    }
    void unfold(Vec& start);
    void calibrate();
    void fold();
    bool follow(V3 movement);
    void deliver(const string& id, const Grip& o, double level);
    void touch(Attempt& r, V2& T, const Grip& o, double z, V2 total);
    void pick_object(const string& id, Grip& o, const Vec& v, double hi,
                     double& dz, double& level, Attempt& r);
    void look_again(const string& id, const Grip& o, const Vec& known,
                    double level, Attempt& r);
    void execute(Vec& start);
};

void Session::unfold(Vec& start) {
    if(study) todo={{"first",study->target}};
    else plan_all();
    if (todo.empty()) throw Trouble("I see nothing I can grab safely");
    auto c0 = s.ready();
    require_folded(c0,(clearing() || live_free) ? 960 : 990);
    const auto& o = todo.front().second;
    const double angle = bearing(s.k,o.T);
    const auto t0 = xy(s.k.plate({reach_m*std::cos(angle),reach_m*std::sin(angle),0}));
    const Vec q0{0,radians(-10),radians(20),radians(80),radians(o.roll),0};
    auto pose = s.k.ik(s.k.arm(tool_point(t0,safe_z)),o.side,q0);
    if (pose.miss > 4 || pose.lean > 6) throw Trouble("the travelling pose is out of reach");
    auto target = s.k.c(pose.q);
    target[5] = jaw_counts(o.open);
    if(profile&&profile->confirm_start)profile->confirm_start(c0);
    if(hooks) hooks->begin(s,c0);
    else s.begin(c0);
    start = s.ref;
    s.part = "unfold";
    s.rest(15);
    const std::pair<int,double> moves[] = {
        {4,1641}, {2,1148}, {3,2827}, {2,1376}, {3,2599}, {2,1546},
        {1,target[0]}, {5,target[4]}, {6,target[5]}, {3,target[2]}, {2,target[1]}, {4,target[3]}
    };
    for (const auto& [j,to] : moves) {
        path.emplace_back(j,s.ref[j-1]);
        Vec goal = s.ref;
        goal[j-1] = to;
        if (j == 6) s.go(goal,{j},2);
        else s.fly({goal},min(air_speed,40.));
    }
    s.settle();
    home = s.ref;
}

void Session::fold() {
    s.k.lean = 0;
    s.k.pitch = 0;
    s.part = "fold";
    const vector<vector<int>> groups{{5,1},{6},{4},{2,3}};
    const double speed = min(air_speed,fold_speed);
    for (const auto& js : groups) {
        Vec g = s.ref;
        for (int j : js) g[j-1] = home[j-1];
        if (js.front() == 6) s.go(home,js,3);
        else s.fly({g},speed);
    }
    for (auto i = path.rbegin(); i != path.rend(); ++i) {
        auto [j,to] = *i;
        Vec g = s.ref;
        g[j-1] = to;
        if (j == 6) s.go(g,{j},3);
        else s.fly({g},speed);
    }
    s.trim.fill(0);
    s.rest(20);
}

void Session::calibrate() {
    s.part = "learn";
    const auto base = away(todo.front().second.T);
    const auto step = xy(matvec(s.k.R,{0,1,0}));
    const vector<std::pair<int,int>> poses[] = {
        {{90,0}, {55,18}, {125,-18}, {160,0}, {90,25}, {90,-25}},
        {{75,12}, {110,-12}, {145,14}, {40,0}}
    };
    int snapshots = 0;
    optional<Link> correction;
    for (const auto& group : poses) {
        for (const auto& [a,w] : group) {
            auto axis = s.side(a);
            try {
                if (abs(w) <= 20) s.turn(axis);
                s.straight(add(base,scale(step,w)),safe_z,axis,9,false,air_speed);
            } catch (const TooFar&) { continue; }
            s.rest(camera_rest);
            if (learn.snap(s.at,s.k,s.dz)) ++snapshots;
        }
        if (snapshots < 4) throw Trouble("I can't see my own hand well enough in the webcam picture");
        correction = solve();
        if (correction) break;
    }
    if (!correction) throw Trouble("I can't tell from the picture where my hand really is");
    s.k = *correction;
    if (s.k.slope) {
        s.part = "tap";
        auto up = s.side(90);
        s.turn(up);
        s.jaw(7);
        auto z = s.tap(study ? study->tap : !free_mode() ? V2{4,profile->half_y_mm+34} : mat_tap,up);
        if(study) {
            study->withdrawn=true;
            study->reading=z;
            study->dz=s.dz;
        }
        if (!z) throw Trouble("I could not feel the mat");
        got.mat_felt_at_mm = py_round(*z);
    }
    if(study) return;
    s.part = "learn";
    if (auto corrected_map = solve()) s.k = *corrected_map;
    plan_all();
    s.straight(todo.empty() ? base : away(todo.front().second.T),safe_z,s.side(90),9,false,air_speed);
}

// Match clear_sim.Learn.replate. The plate frame can move independently
// from the table. Transfer stored drop positions through the old arm frame.
bool Session::follow(V3 movement) {
    V3 d{};
    for (int i = 0; i < 3; ++i) d[i] = movement[i]-plate_at[i];
    if (length(xy(d)) < .8 && abs(d[2]) < .008) return false;
    const double c = std::cos(plate_at[2]), sn = std::sin(plate_at[2]);
    V2 mv{c*d[0]+sn*d[1],-sn*d[0]+c*d[1]};
    const auto old = s.k;
    auto b = old.b;
    auto p = matvec(transpose(rotz(d[2])),{b[0]-mv[0],b[1]-mv[1],0});
    s.k.set_base({p[0],p[1],b[2]-d[2],b[3]});
    learn.update_camera(s.k, movement);
    learn.clear_snaps();
    for (auto* list : {&spots,&all})
        for (auto& pos : *list) pos = xy(s.k.plate(old.arm({pos[0],pos[1],0})));
    plate_at = movement;
    return true;
}

void Session::deliver(const string& id, const Grip& o, double level) {
    if(hooks) {
        auto& r=got.attempts.at(id);
        r.weigh_empty=hooks->deliver(s,home,id,o.turn,r.held,tried,s.full);
        return;
    }
    const auto D = spots.empty() ? all[got.attempts.size()%all.size()] : spots.front();
    if (!spots.empty()) spots.erase(spots.begin());
    auto up = s.k.side({0,1,0});
    auto target = add(D,{0,o.open/2-5+plan.PAD});
    s.hop(target,safe_z,up,carry_speed);
    s.part = "put "+id;
    s.glide(target,-8+level+4.5,up,9);
    if (more && !early && !pending.valid()) {
        if (clearing() || live_free) while_dropping();
        else early = learn.again(true);
    }
    double to = min(s.at[5]+50,2290.);
    s.moving = {5};
    int stuck = 0;
    while (s.ref[5] < to && stuck < 2) {
        s.ref[5] = min(s.ref[5]+3,to);
        s.tick();
        stuck = s.sent[5]-s.at[5] > 16 ? stuck+1 : 0;
    }
    if (stuck >= 2) s.ref[5] = min(s.ref[5],s.at[5]+4);
    s.moving.clear();
    s.rest(3);
    s.full = false;
    s.glide(target,safe_z,up,min(air_speed,22.));
    got.attempts.at(id).placed = D;
}


void Session::touch(Attempt& r, V2& T, const Grip& o, double z, V2 total) {
    const V2 goal = add(T,total), normal{-o.u[1],o.u[0]};
    for (int i = 0; i < 4; ++i) {
        s.rest(camera_rest);
        auto v = learn.touch(s.at,s.k);
        if (!v) {
            r.touch_mm.emplace_back();
            break;
        }
        const auto error = sub(add(scale(s.drift({0,0}),-1),*v),goal);
        auto dot = [&](V2 dir) { return error[0]*dir[0]+error[1]*dir[1]; };
        const double along = dot(o.u), across = dot(normal);
        r.touch_mm.emplace_back(V2{py_round(along),py_round(across)});
        if ((abs(across) <= 1 && abs(along) <= 2) || i == 3 || length(error) > 12) break;
        T = sub(goal,*v);
        s.setdown(T,o.side,z);
    }
}

void Session::pick_object(const string& id, Grip& o, const Vec& v, double hi,
                          double& dz, double& level, Attempt& r) {
    s.k.lean = 0;
    const double base_pitch=o.reach_pitch;
    s.k.pitch = base_pitch;
    const double low_z=plan.low, thin_mm=plan.thin;
    V2 T = o.T;
    V3 axis = o.side;
    const bool screw = plan.ONLY.count(id) != 0;
    const bool flat = v[5] < (hooks ? 4. : 2.2);
    const bool mat=on_mat();
    s.part = "go "+id;
    s.jawto = opening(o.open);
    s.tall.clear();
    for (const auto& [key,obj] : things)
        if (key != id) s.tall.push_back({xy(obj),{obj[3],obj[3]},obj[5]-(mat ? 8 : 0)});
    try {
        s.over(T,axis);
        s.jawto.reset();
        if (abs(s.ref[5]-opening(o.open)) > .5) s.jaw(o.open);
        s.straight(T,hi+dz,axis,9,false,air_speed);
    } catch (const TooFar&) {
        s.jawto.reset();
        s.straight(away(T),safe_z,axis,9,false,carry_speed);
        r.too_far = true;
        return;
    }

    V2 moved{}, total{};
    s.part = "look "+id;
    s.rest(camera_rest);
    if (auto m = learn.plate(plate_at); m && follow(*m)) {
        shifted_before=id;
        auto updated = mat ? order({{id,v}},felt()).first : order(things,felt()).first;
        if(profile) updated.erase(std::remove_if(updated.begin(),updated.end(),
             [&](const auto& entry){return entry.first!=id;}),updated.end());
        if (updated.empty()) {
            s.straight(away(T),safe_z,axis,9,false,carry_speed);
            r.too_far = true;
            return;
        }
        o = updated.front().second;
        T = o.T;
        axis = o.side;
        s.straight(xy(s.here()),safe_z,axis,9,false,9);
        s.turn(axis);
        s.over(T,axis);
        s.jaw(o.open);
        s.straight(T,hi+dz,axis,9,false,9);
        s.rest(camera_rest);
    }
    if (auto adjust = learn.nudge(s.at,s.k,s.dz)) {
        r.nudge_mm = rounded(*adjust);
        if (length(*adjust) > .7) {
            T = sub(T,*adjust);
            moved = total = *adjust;
            s.straight(T,hi+dz,axis,3);
            s.rest(5);
        }
    }
    if (o.lean_by != 0 && !base_pitch) {
        s.k.lean = o.lean_by;
        auto possible = [&](double z) {
            auto pose = s.k.ik(s.k.arm(tool_point(T,z)),axis,s.now());
            return pose.miss < 2.5 && pose.lean < 5;
        };
        if (possible(hi+dz) && possible(2+dz)) s.straight(T,hi+dz,axis,9);
        else s.k.lean = 0;
    }

    s.part = "down "+id;
    s.hit = 0;
    try {
        if (got.attempts.size() == 1 && r.tries == 1 && !got.mat_felt_at_mm) {
            if (auto z = s.probe(T,axis)) {
                got.plate_felt_at_mm = py_round(*z);
                const auto bound=profile ? 13. : 9.;
                s.dz = dz = clamp(*z,-bound,bound);
            }
        }
        level = low_z+dz;
        if (v[5] < thin_mm) {
            const double extra = (max(o.wide,10.)-o.wide)/2;
            const double margin = screw ? min(5.5,o.gap+.5+extra) : !free_mode() ? plan.narrow : flat ? 4. : 2.5;
            const double gap = min(max(o.wide+2*margin,6.),plan.WIDEST);
            T = sub(T,scale(o.u,max(o.gap-margin+extra,0.)));
            const double near_height = max(v[5],3.)+3+dz;
            s.glide(T,near_height,axis,5);
            s.jaw(gap);
            if (v[5] < 3 && (mat || r.tries>1)) {
                s.rest(camera_rest);
                if (auto adjust = learn.nudge(s.at,s.k,s.dz)) {
                    r.nudge_low_mm = rounded(*adjust);
                    auto delta = sub(*adjust,moved);
                    if (length(delta) > .5) {
                        T = sub(T,delta);
                        total = add(total,delta);
                        s.straight(T,near_height,axis,2);
                    }
                }
            }
            auto z = s.probe(T,axis,mat ? -8. : 0.);
            if(!mat && (!z || *z>s.dz+(r.tries<2 ? 2.5 : 1.))) {
                z=s.feel(T,axis,0.);
                if(z) z=s.height(s.at);
            }
            if (z) r.plate_here = py_round(*z);
            r.slid_mm = rounded(s.drift(T));
            for (int i = 0; i < 2 && z && length(s.drift(T)) >= (mat ? 1.2 : 2.); ++i) {
                s.setdown(T,axis,*z);
                r.reset_mm.push_back(rounded(s.drift(T)));
            }
            if (z && flat && free_mode()) touch(r,T,o,*z,total);
            if (!z) {
                s.straight(T,hi+dz,axis);
                s.straight(away(T),safe_z,axis,9,false,carry_speed);
                return;
            }
            if(!mat || hard_surface) std::copy_n(s.at.begin()+1,3,s.ref.begin()+1);
            s.rest(4);
            level = *z+(screw ? 1 : 0);
            if (screw) s.straight(T,level,axis,1.5);
        } else {
            if (hi-low_z > 9) s.glide(T,level+6,axis,7,true);
            s.straight(T,level,axis,2,true);
        }
    } catch (const Down&) {
        r.touched_early = true;
        level = low_z+dz;
        auto actual = s.height(s.at);
        s.straight(T,actual+1.5,axis,2);
        if (actual-dz > 9) {
            s.straight(T,hi-(mat ? 8 : 0),axis);
            s.straight(away(T),safe_z,axis,9,false,carry_speed);
            return;
        }
    }

    s.part = "grip "+id;
    auto g = flat ? s.close_low(T,axis,level,mat && !hard_surface ? 6 : 2,o.wide,mat && !hard_surface) : s.close_jaw(screw ? 7 : 0,o.wide);
    if (free_mode() && flat && g && *g < jaw_counts(.4*o.wide)) g.reset();
    for (int i = 1; i <= 8; ++i) {
        if (flat || screw || v[5] >= thin_mm || !g || *g <= jaw_counts(o.wide+1.5)) break;
        s.straight(T,level+.5*i,axis,1.5);
        g = s.close_jaw();
    }
    if (screw) {
        for (int i = 1; i <= 3 && g; ++i) {
            s.straight(T,level+.8*i,axis,1.5);
            auto old = *g;
            g = s.close_jaw(7);
            if (g && abs(*g-old) < 6) break;
        }
    }
    s.rest(8);
    if (v[5] < thin_mm && !flat && g) {
        s.ref[5] = max({s.ref[5]-8,s.at[5]-21,shut});
        s.rest(6);
    }
    s.full = g.has_value();
    r.grip = g;
    const double stop=s.at[5];
    if (flat) r.sunk_mm = s.sunk;
    s.part = "lift "+id;
    s.glide(T,level+9,axis,4);
    s.straight(T,hi+dz,axis,9,false,carry_speed);
    s.rest(14);
    r.held = g && s.at[5] > shut+(v[5] < thin_mm ? 20 : 40) && abs(s.at[5]-*g) < 15;
    if (screw && r.held) {
        auto was = s.at[5], previous = s.ref[5];
        s.ref[5] = max(was-ease,shut);
        s.rest(10);
        r.held = was-s.at[5] < 7 && s.at[5] > shut+20;
        if (r.held) s.ref[5] = previous;
    }
    if (flat && r.held) r.held = s.at[5]-s.ref[5] >= pinch/2;
    if(profile && !r.held && stop>shut+14 && s.at[5]<stop-8) plan.slipped.insert(id);
    s.k.lean = 0;
    s.part = "carry "+id;
    s.straight(away(T),safe_z,axis,9,false,carry_speed);
    s.k.pitch = 0;
    if (r.held) deliver(id,o,level+(mat ? 8 : 0));
}

Session::Shot Session::capture(bool mat,const Vec& at) {
    // A speculative look at the mat must not replace the current plate's
    // occlusion and orientation labels unless its result is selected.
    auto wait=plan.WAIT,only=plan.ONLY;
    auto photo=learn.again_at(mat,at);
    Shot out{std::move(photo),std::move(plan.WAIT),std::move(plan.ONLY)};
    plan.WAIT=std::move(wait);
    plan.ONLY=std::move(only);
    return out;
}

void Session::while_dropping() {
    // Start the view before opening the gripper. Only the controlling
    // thread accesses the bus, and the worker gets a copy of the counts.
    auto get=[this,config=plan,mat=on_mat(),last=things.size()<=1,at=s.at] {
        plan=config;
        ViewsAtDrop out{capture(mat,at),{}};
        if (!mat && last) out.mat=capture(true,at);
        return out;
    };
    if (profile->virtual_delay) {
        std::promise<ViewsAtDrop> done;
        pending=done.get_future();
        done.set_value(get());
    } else pending=std::async(std::launch::async,get);
}

void Session::check_mat() {
    got.left=keys(things);
    s.part="mat";
    if (!early_mat) {
        s.rest(camera_rest);
        early_mat=working("mat",[this,at=s.at]{return capture(true,at);});
    }
    auto view=early_mat->use();
    things.clear();
    if (view.visible) {
        things=std::move(view.things);
        const auto here=xy(s.here());
        for (const auto& [prior,where]:mats) if (prior.visible && length(sub(where,here))>30.) {
            things.erase(std::remove_if(things.begin(),things.end(),[&](const auto& current){
                return std::none_of(prior.things.begin(),prior.things.end(),[&](const auto& other){
                    return length(sub(xy(current.second),xy(other.second)))<8.;
                });
            }),things.end());
            break;
        }
        if(follow(view.m)) shifted_before.clear();
    }
    tracker.last.clear();
    tracker.missed.clear();
    tracker.previous_odd.clear();
    plan.GROUND=0.;
    plan.FIX.push_back({{0,0},{2*profile->half_x_mm+5,2*profile->half_y_mm+5},8});
    todo=order(things,felt(),tried,true).first;
}

void Session::look_again(const string& id, const Grip& o, const Vec& known,
                         double level, Attempt& r) {
    s.k.lean = 0;
    s.k.pitch = 0;
    s.part = "again "+id;
    Picture picture;
    for (int i = 0; i < 4; ++i) {
        if (i==0 && pending.valid()) {
            while(pending.wait_for(std::chrono::milliseconds(0))!=std::future_status::ready) s.tick();
            auto shots=pending.get();
            picture=shots.current.use();
            early_mat=std::move(shots.mat);
        } else if (i == 0 && early) {
            picture = std::move(*early);
            early.reset();
        } else {
            s.rest(camera_rest);
            if(profile) picture=working("again",[this,at=s.at,mat=on_mat()]{return learn.again_at(mat,at);});
            else picture = learn.again(true);
        }
        if(!profile) poll(60);
        if (i==0 && clearing() && !on_mat() && things.size()<=3) {
            auto side=working("mat",[this,at=s.at]{return capture(true,at);});
            mats.insert(mats.begin(),{std::move(side.image),xy(s.here())});
            if (mats.size()>4) mats.pop_back();
        }
        if (picture.visible) break;
    }
    if (!picture.visible) {
        more = false;
        todo.clear();
        return;
    }
    const bool moved=follow(picture.m);
    if (moved) shifted_before.clear();
    const bool shoved = moved || shifted_before==id;
    auto old = things;
    if (!lookup(old,id)) {
        auto p = sub(o.T,scale(o.u,o.open/2));
        old.emplace_back(id,Vec{p[0],p[1],0,0,0,0});
    }
    auto seen = tracker.match(old,std::move(picture.things));
    if (!lookup(things,id)) old.back().second = known;
    auto fresh = tracker.sensible(old,seen,id,r.held,shoved);
    r.gone = !lookup(fresh,id);
    if(free_mode()) for (auto& [key,obj] : fresh)
        if (const Vec* prior = lookup(old,key)) obj[5] = min(obj[5],(*prior)[5]);
    if (free_mode() && r.held && r.gone) {
        auto dist = [&](const Vec& v) { return length(sub(xy(v),xy(known))); };
        std::stable_sort(seen.begin(),seen.end(),[&](const auto& a,const auto& b) {
            return dist(a.second) < dist(b.second);
        });
        for (const auto& [key,v] : seen) {
            if (!lookup(fresh,key) && dist(v) < 35 && alike(v,known)) {
                fresh.emplace_back(id,v);
                r.gone = false;
                break;
            }
        }
    }
    if (r.held && !r.gone) r.held = false;
    else if (!r.held && !r.weigh_empty && r.gone) {
        // An empty-feeling hand may actually have carried the piece away.
        for (int i = 0; i < 6; ++i) {
            s.ref[5] = max(s.at[5]-ease,shut);
            s.rest(5);
        }
        r.shut_at = s.at[5];
        if (s.at[5] > shut+15) {
            r.held = true;
            s.part = "carry "+id;
            deliver(id,o,level+(on_mat() ? 8 : 0));
            // This second deliver follows the relook itself. No later
            // attempt may inherit the speculative frame from this release.
            if (pending.valid()) {
                while(pending.wait_for(std::chrono::milliseconds(0))!=std::future_status::ready) s.tick();
                early_mat=pending.get().mat;
            }
        }
    }
    things = std::move(fresh);
    Things left;
    for (const auto& p : things) if (tried[p.first].size() < max_tries) left.push_back(p);
    auto next = working("order",[left,k=felt(),tr=tried]{
        auto result=order(left,k,tr,true);
        if(result.first.empty() && !plan.slipped.empty()) {
            auto saved=plan.slipped;
            plan.slipped.clear();
            result=order(left,k,tr,true);
            plan.slipped=std::move(saved);
        }
        return result;
    });
    todo = std::move(next.first);
    consecutive_misses = r.held ? 0 : consecutive_misses+1;
    if (consecutive_misses >= 5) {
        todo.clear();
        more = false;
        got.gave_up = true;
    }
}

void Session::execute(Vec& start) {
    unfold(start);
    calibrate();
    double level = plan.low+s.dz;
    if(hooks) hooks->ready(s,home,s.k,s.dz);
    for (const auto& p : things)
        if (!p.first.empty() && p.first.find_first_not_of("0123456789") == string::npos)
            tracker.count = max(tracker.count,std::stoi(p.first));
    for (int n = 0; n < 21 && !todo.empty(); ++n) {
        early.reset();
        early_mat.reset();
        s.full = false;
        auto [id,o] = todo.front();
        todo.erase(todo.begin());
        double dz = s.dz-(on_mat() ? 8 : 0);
        tried[id].push_back(o.turn);
        const auto* selected = lookup(things,id);
        if (!selected) throw Trouble("planned object has no observation");
        const Vec known = *selected;
        double tallest = known[5];
        for (const auto& obj : things)
            if (length(sub(xy(obj.second),xy(known))) < 45) tallest = max(tallest,obj.second[5]);
        double hi = clamp(6+tallest,high_z,34.);
        if(hooks) hooks->before_pick(s,home,id);
        auto& r = got.attempts[id] = Attempt{};
        r.tries = int(tried[id].size());
        r.turn = o.turn;
        r.room = o.room;
        try {
            pick_object(id,o,known,hi,dz,level,r);
        } catch (const TooFar&) {
            s.k.lean = 0;
            r.held = false;
            r.too_far = true;
            try {
                s.straight(add(scale(xy(s.here()),.7),scale(away(o.T),.3)),hi+dz,o.side);
                s.k.pitch = 0;
                s.straight(away(o.T),safe_z,o.side);
            } catch (const TooFar&) {
                s.k.pitch = 0;
                s.straight(add(scale(xy(s.here()),.5),scale(away(o.T),.5)),safe_z,o.side);
            }
        }
        s.k.pitch = 0;
        if (r.held)
            things.erase(std::remove_if(things.begin(),things.end(),
                [&](const auto& p){return p.first == id;}),things.end());
        if (more) look_again(id,o,known,level,r);
        if (more && clearing() && !on_mat() && todo.empty()) check_mat();
    }
    if (!clearing() || !on_mat()) got.left=keys(things);
    if (on_mat()) got.left_on_mat=keys(things);
    if(hooks) hooks->before_fold(s,home);
    fold();
}

} // namespace

WashResult run_probe(Bus& bus, ProbePlan& task) {
    struct Registration final : Learn {
        explicit Registration(const Link& input) : registered(input) {}
        const Link& registered;
        bool snap(const Vec&,const Link&,double) override {return true;}
        optional<Link> solve(const Link&,double) override {return registered;}
        optional<V2> nudge(const Vec&,const Link&,double) override {throw Trouble("probe nudge");}
        optional<V2> touch(const Vec&,const Link&) override {throw Trouble("probe touch");}
        Picture again(bool) override {throw Trouble("probe capture");}
    } registration(task.registered);
    WashResult result;
    Clear arm(bus,task.initial,result);
    Session session(arm,registration,{});
    session.study=&task;
    static_cast<Result&>(result)=run_checked(arm,[&](Vec& start,Result&) {
        if(previewing()) throw Trouble("preview mode cannot enter control");
        session.unfold(start);
        session.calibrate();
    });
    return result;
}

static WashResult plate_session(Bus& bus, Things objects, Link link, Learn& learn,
                                PlateHooks* hooks, const PlateProfile& profile) {
    if(!std::isfinite(profile.half_y_mm) || profile.half_y_mm<=0 ||
       !std::isfinite(profile.half_x_mm) || profile.half_x_mm<=0)
        throw Trouble("invalid plate bounds");
    WashResult result;
    Clear arm(bus,std::move(link),result);
    Session run(arm,learn,std::move(objects));
    run.hooks=hooks;
    run.profile=&profile;
    struct Restore { PlanConfig saved=plan; ~Restore(){plan=std::move(saved);} } restore;
    plan.plate_sort=true;
    plan.slipped.clear();
    plan.PAD=-.3;
    plan.GROUND=8;
    plan.max_pitch=12;
    plan.WIDEST=27;
    plan.MINROOM=-4;
    plan.thin=9;
    plan.low=6;
    plan.narrow=2.5;
    plan.jaw_correction=profile.geometry==PlateProfile::Geometry::nominal ? 0. : 3.3;
    if (!hooks) {
        plan.grip_screen=true;
        run.spots.clear();
        for (double x:{-54.,-27.,0.,27.,54.,-40.,-13.,13.,40.})
            run.spots.push_back({x,profile.half_y_mm+42.});
        run.all=run.spots;
    } else if (profile.geometry==PlateProfile::Geometry::calibrated) {
        plan.thin=25;
        plan.low=2.5;
        plan.narrow=4;
    }
    static_cast<Result&>(result)=run_checked(arm,[&](Vec& start,Result&){
        if(previewing()) throw Trouble("preview mode cannot enter control");
        run.execute(start);
    });
    return result;
}

WashResult run_plate(Bus& bus, Things objects, Link link, Learn& learn,
                     PlateHooks& hooks, const PlateProfile& profile) {
    return plate_session(bus,std::move(objects),std::move(link),learn,&hooks,profile);
}

WashResult run_clear_plate(Bus& bus, Things objects, Link link, Learn& learn,
                           const PlateProfile& profile) {
    return plate_session(bus,std::move(objects),std::move(link),learn,nullptr,profile);
}

WashResult run_free_surface(Bus& bus, Things things, Link link, Learn& learn, bool hard,std::function<void(const Vec&)> confirm_start) {
    if(previewing() || plan.GROUND!=0. || plan.grip_screen || !plan.plate_sort)
        throw Trouble("invalid free-surface profile");
    PlateProfile profile;
    profile.confirm_start=std::move(confirm_start);
    WashResult result;
    Clear arm(bus,std::move(link),result);
    Session run(arm,learn,std::move(things));
    run.profile=&profile;
    run.live_free=true;
    run.hard_surface=hard;
    static_cast<Result&>(result)=run_checked(arm,[&](Vec& start,Result&){run.execute(start);});
    return result;
}

WashResult run_washer(Bus& bus, Things things, Link link, Learn& learn) {
    WashResult result;
    Clear arm(bus,std::move(link),result);
    Session run(arm,learn,std::move(things));
    const auto saved = plan;
    plan.set_free();
    plan.grip_screen = plan.plate_sort = false;
    plan.max_pitch = 0;
    plan.slipped.clear();
    plan.jaw_correction=3.3;
    plan.thin=9;
    plan.low=6;
    plan.narrow=2.5;
    plan.PAD = -.3;
    plan.WIDEST = 27;
    static_cast<Result&>(result) = run_checked(arm,[&](Vec& start, Result&) {
        if (previewing()) throw Trouble("preview mode cannot enter control");
        run.execute(start);
    });
    plan = saved;
    return result;
}

} // namespace so
