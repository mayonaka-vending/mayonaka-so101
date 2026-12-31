#include "visibility.hpp"
#include "abi.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <tuple>

namespace so {

thread_local PlanConfig plan;

void PlanConfig::set_free() {
    GROUND=0.;
    MINROOM=-4.;
    FIX={{{500.,500.},{1.,1.},0.}};
    VIEW={{0,0.},{30,.08},{60,.36},{90,.31},{120,.31},{150,.26},{180,0.},
          {210,0.},{240,0.},{270,0.},{300,0.},{330,0.}};
}

namespace {
constexpr double thickness=15.3, half_width=10.5;
constexpr double pi=0x1.921fb54442d18p+1;
constexpr int rolls[]={-100,-45,0,45,90};

int nearest(double x) { return static_cast<int>(std::nearbyint(x)); }
int mod(int x,int base) { return ((x%base)+base)%base; }
V2 unit(double angle) { return {std::cos(angle),std::sin(angle)}; }
V2 shifted(const V2& p, const V2& v, double d) {
    return {p[0]+v[0]*d,p[1]+v[1]*d};
}

const Vec& find_thing(const Things& things, const std::string& k) {
    for (const auto& item:things)
        if (item.first==k) return item.second;
    throw std::out_of_range("no object named "+k);
}

using Range=std::pair<double,double>;
Range project(const Corners& box, const V2& n) {
    std::array<double,8> coords;
    static_assert(sizeof(coords)==sizeof(box));
    std::memcpy(coords.data(),&box,sizeof(box));
    std::array<double,4> values;
    scipy_cblas_dgemv64_(101,111,4,2,1.,coords.data(),2,n.data(),1,0.,values.data(),1);
    const auto mm=std::minmax_element(values.begin(),values.end());
    return {*mm.first,*mm.second};
}

struct Obstacles {
    std::vector<Corners> fixed;
    std::vector<std::pair<Corners,std::string>> loose;
    Obstacles(const Things& things,const std::string& k) {
        for (const auto& [name,v]:things) if (name!=k)
            loose.emplace_back(corners({v[0],v[1]},unit(v[2]),v[3],v[4]),name);
        for (const auto& f:plan.FIX) fixed.push_back(corners(f.c,{1.,0.},f.size[0],f.size[1]));
        if (fixed.empty()) throw std::invalid_argument("empty fixture list");
    }
};

struct Direction { int deg; double cost; };
std::vector<Direction> directions(const Vec& v, bool only) {
    const bool round=v[3]==v[4] && v[5]>=4.5;
    const bool flat=v[5]<3 && std::max(v[3],v[4])<1.15*std::min(v[3],v[4]);
    std::vector<Direction> ways;
    if (only) {
        for (int base:{0,180})
            for (int d:{0,-20,20,-40,40}) ways.push_back({base+d,std::abs(d)/12.});
    } else if (round || flat) {
        for (int d=0;d<360;d+=30) ways.push_back({d, round || d%90==0 ? 0. : 1.});
    } else {
        for (int d=0;d<360;d+=90) ways.push_back({d,0.});
    }
    return ways;
}

Grip candidate(const Vec& v, const Obstacles& obstacles, bool only, int quarter,
               double angle, double allowance, double pad, bool legacy=false) {
    Grip o;
    o.u=unit(angle);
    o.wide=only || quarter%2==0 ? v[3] : v[4];
    o.grip=std::max(o.wide,10.);
    o.open=std::min(o.grip+2*allowance+1,plan.WIDEST);
    o.gap=std::min(allowance,(o.open-o.grip)/2);
    o.T=shifted({v[0],v[1]},o.u,o.grip/2+o.gap+pad);
    const auto f=corners(shifted(o.T,o.u,thickness/2-pad),o.u,thickness,2*half_width);
    const auto j=corners(shifted(o.T,o.u,-(pad+o.open+thickness/2)),o.u,thickness,2*half_width);
    auto gap=[&](const Corners& b){return std::min(room(f,b),room(j,b));};
    o.fix=std::numeric_limits<double>::infinity();
    for (const auto& b:obstacles.fixed) o.fix=std::min(o.fix,gap(b));
    std::pair<double,std::string> closest{std::numeric_limits<double>::infinity(),""};
    for (const auto& [b,name]:obstacles.loose)
        closest=std::min(closest,std::make_pair(gap(b),name));
    if (obstacles.loose.empty() && !legacy) closest.first=99.;
    o.loose=closest.first;
    o.near=legacy ? std::min(closest,std::make_pair(o.fix,std::string("fixture"))).second
                  : (o.fix<o.loose ? "fixture" : closest.second);
    const double r=std::min(o.fix,o.loose);
    o.room=legacy ? np_round(r) : py_round(r);
    o.head=only && quarter==2;
    o.lean_by=only && !o.head ? plan.LEAN : 0.;
    o.turn=nearest(degrees(std::atan2(o.u[1],o.u[0])));
    return o;
}

IK solve(const Link& link, const V3& target, const V3& side, bool stop_early,
         std::vector<IK>* solutions=nullptr) {
    IK best{};
    bool first=true;
    for (int roll:rolls) {
        const Vec seed{0.,radians(10.),radians(10.),radians(70.),radians(roll),radians(30.)};
        const auto q=link.ik(target,side,seed);
        if (solutions) solutions->push_back(q);
        if (first || q.cost()<best.cost()) best=q;
        first=false;
        if (stop_early && best.cost()<1.) break;
    }
    return best;
}

void solve_grip(Grip& o, const Link& link, double height, bool stop_early) {
    o.side=link.side({o.u[0],o.u[1],0.});
    const V3 p=link.arm({o.T[0],o.T[1],height});
    const auto best=solve(link,p,o.side,stop_early);
    o.miss=np_round(best.miss);
    o.lean=np_round(best.lean);
    o.twist=np_round(best.twist);
    o.q=best.q;
    o.roll=nearest(degrees(best.q[4]));
    o.high.reset();
}
void sort_grips(std::vector<Grip>& v) {
    std::stable_sort(v.begin(),v.end(),[](const Grip& a,const Grip& b){return a.score>b.score;});
}
} // namespace

Corners corners(const V2& c, const V2& u, double l, double w) {
    const V2 v{-u[1],u[0]};
    Corners box;
    constexpr int signs[4][2]={{1,1},{1,-1},{-1,-1},{-1,1}};
    for (int i=0;i<4;++i)
        for (int j=0;j<2;++j)
            box[i][j]=c[j]+signs[i][0]*u[j]*l/2+signs[i][1]*v[j]*w/2;
    return box;
}

// Separating axis test. The maximal projection gap is negative for overlap.
double room(const Corners& a, const Corners& b) {
    double best=-1e9;
    for (const auto* p:{&a,&b})
        for (int i=0;i<4;++i) {
            const auto& x=(*p)[i];
            const auto& y=(*p)[(i+1)%4];
            const V2 e{y[0]-x[0],y[1]-x[1]};
            const double length=norm2(e);
            if (length==0.) continue;
            const V2 n{e[1]/length,-e[0]/length};
            const auto pa=project(a,n), pb=project(b,n);
            best=std::max({best,pb.first-pa.second,pa.first-pb.second});
        }
    return best;
}

std::vector<Grip> options(const std::string& k, const Things& things, const Link& link,
                          std::optional<double> pad, double up) {
    const auto& v=find_thing(things,k);
    const bool only=plan.ONLY.count(k);
    const Obstacles obstacles(things,k);
    std::vector<Grip> out;
    for (int i=0;i<4;++i) {
        if (only && i%2) continue;
        Grip o=candidate(v,obstacles,only,i,v[2]+i*pi/2,plan.GAP,pad.value_or(plan.PAD),true);
        solve_grip(o,link,8+up+11,false);
        o.score=o.accepted() ? o.room+(o.head && o.room>-1. ? 50 : 0) : -99.;
        out.push_back(o);
    }
    sort_grips(out);
    return out;
}

std::vector<Grip> grips(const std::string& k, const Things& things, const std::vector<int>& tried) {
    if (plan.grip_screen) {
        if (plan.WAIT.count(k)) return {};
        for (const auto& item:things)
            for (double x:item.second) if (!std::isfinite(x)) throw Trouble("nonfinite plate observation");
    }
    const auto& v=find_thing(things,k);
    const bool only=plan.ONLY.count(k);
    const Obstacles obstacles(things,k);
    std::vector<Grip> out;
    for (const auto& [d,cost]:directions(v,only)) {
        const int quarter=mod(nearest(d/90.),4);
        for (double gp:{plan.GAP,3.}) {
            auto o=candidate(v,obstacles,only,quarter,v[2]+radians(d),gp,plan.PAD);
            // Preserve hidden objects as obstacles. Screen the unrounded fixed
            // and loose clearances individually before ranking eligible grips.
            if (plan.grip_screen && (!std::isfinite(o.fix) || !std::isfinite(o.loose) ||
                !std::isfinite(o.room) || std::min({o.fix,o.loose,o.room})< -4.)) continue;
            int again=0;
            for (int t:tried) if (std::abs(mod(t-o.turn+180,360)-180)<20) again+=4;
            o.score=std::min({o.fix,o.loose,8.})-cost-(gp<plan.GAP ? 1.5 : 0.)
                    +(o.head ? 4 : 0)-(plan.WAIT.count(k) ? 6 : 0)-again;
            out.push_back(o);
        }
    }
    sort_grips(out);
    return out;
}

bool reachable(Grip& o, const Link& link, double up) {
    solve_grip(o,link,plan.GROUND+up+11,true);
    return o.accepted();
}

bool reach(const Link& link, Grip& o) {
    if (!o.high) {
        const V2 delta{link.b[0]-o.T[0],link.b[1]-o.T[1]};
        const double d=norm2(delta);
        if (d==0.) {o.high=false;return false;}
        const V3 p=link.arm({o.T[0]-4*delta[0]/d,o.T[1]-4*delta[1]/d,plan.GROUND+22.+11});
        const auto ik=link.ik(p,o.side,o.q);
        o.high=ik.miss<2.5 && ik.lean<5.;
    }
    return *o.high;
}

double seen(int turn) {
    if (plan.VIEW.empty()) return 0.;
    const int d=mod(turn,360);
    auto hi=plan.VIEW.lower_bound(d);
    auto lo=hi==plan.VIEW.begin() ? std::prev(plan.VIEW.end()) : std::prev(hi);
    const int a=lo->first-(hi==plan.VIEW.begin() ? 360 : 0);
    const bool wrap=hi==plan.VIEW.end();
    if (wrap) hi=plan.VIEW.begin();
    const int b=hi->first+(wrap ? 360 : 0);
    const double slope=(hi->second-lo->second)/(b-a);
    const double v=d==b ? hi->second : slope*(d-a)+lo->second;
    return std::min(1.,v/.25);
}

Order order(const Things& things, const Link& link, const Tried& tried, bool first) {
    struct Ranked { double rank; std::string name; Grip grip; };
    using Key=std::tuple<std::string,int,double,double>;
    std::map<Key,std::optional<Grip>> known;
    const std::vector<int> none;
    Order result;
    Things left=things;
    while (!left.empty()) {
        std::vector<Ranked> list;
        for (const auto& [k,v]:left) {
            const auto it=tried.find(k);
            const bool look=!plan.VIEW.empty() && v[5]<2.2 && !plan.ONLY.count(k);
            for (const auto& o:grips(k,left,it==tried.end() ? none : it->second))
                if (o.fix>=plan.MINROOM && o.grip<plan.WIDEST_GRIP && (!plan.slipped.count(k) || o.room>=0))
                    list.push_back({o.score+(look ? plan.VIEWS*seen(o.turn) : 0.),k,o});
        }
        std::stable_sort(list.begin(),list.end(),[](const Ranked& a, const Ranked& b){
            return a.rank>b.rank;
        });
        bool found=false;
        std::vector<double> pitches{0.};
        if(plan.max_pitch>0) pitches.push_back(std::min(8.,plan.max_pitch));
        if(plan.max_pitch>8) pitches.push_back(plan.max_pitch);
        for(double pitch:pitches) {
          Link local=link;
          local.pitch=pitch;
          for (auto& entry:list) {
            auto& k=entry.name;
            auto& o=entry.grip;
            auto [it,inserted]=known.try_emplace(Key{k,o.turn,py_round(o.open),pitch});
            auto& saved=it->second;
            if (inserted) {
                o.high.reset();
                if (reachable(o,local) && reach(local,o)) saved=o;
            }
            if (!saved) continue;
            // Nearby objects can have changed, only reuse the solved pose.
            o.miss=saved->miss; o.lean=saved->lean; o.twist=saved->twist;
            o.roll=saved->roll; o.side=saved->side; o.q=saved->q; o.high=saved->high;
            o.reach_pitch=pitch;
            result.first.emplace_back(k,o);
            left.erase(std::find_if(left.begin(),left.end(),[&](const auto& p){return p.first==k;}));
            found=true;
            break;
          }
          if(found) break;
        }
        if (!found || first) break;
    }
    for (const auto& item:left) result.second.push_back(item.first);
    return result;
}

Views view(const Link& link, const Share& visibility, const V2& at, std::vector<IK>* solutions) {
    Views out;
    for (int d=0;d<360;d+=30) {
        const auto u=unit(radians(d));
        const V3 side=link.side({u[0],u[1],0.});
        const V2 t=shifted(at,u,9.);
        const auto best=solve(link,link.arm({t[0],t[1],13.}),side,false,solutions);
        out[d]=0.;
        if (best.accepted()) {
            Vec c=link.c(best.q);
            c[5]=2200.;
            const V2 fractions=visibility(c,link);
            out[d]=py_round(std::min(fractions[0],fractions[1]),2);
        }
    }
    return out;
}

Views view(const Link& link, const Share& visibility, const V2& at) {
    return view(link,visibility,at,nullptr);
}

} // namespace so
