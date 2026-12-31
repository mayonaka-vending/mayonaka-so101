#include "plan.hpp"
#include "abi.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstring>
#include <limits>

extern "C" double scipy_cblas_ddot64_(BlasInt, const double*, BlasInt, const double*, BlasInt);
extern "C" void current_arm_ik(const double*,double*,const double*,const double*,
    const double*,const double*,const double*,double*,double*);

namespace so {
namespace {
#include "model.inc"

constexpr double pi = 0x1.921fb54442d18p+1;
constexpr int row_major=101, no_trans=111, trans=112;
thread_local bool preview=false;

using Flat = std::array<double, 9>;
static_assert(sizeof(Flat) == sizeof(M3));

Flat flat(const M3& m) {
    Flat out;
    std::memcpy(out.data(), &m, sizeof(out));
    return out;
}

M3 matrix(const Flat& a) {
    M3 out;
    std::memcpy(&out, a.data(), sizeof(out));
    return out;
}

V3 product(const M3& m, const V3& v, int op) {
    V3 out;
    scipy_cblas_dgemv64_(row_major,op,3,3,1.,flat(m).data(),3,v.data(),1,0.,out.data(),1);
    return out;
}

double angle(const M3& m, int column, const V3& v) {
    const double dot = scipy_cblas_ddot64_(3,flat(m).data()+column,3,v.data(),1);
    return degrees(std::acos(std::clamp(dot,-1.,1.)));
}

V3 minus(const V3& a, const V3& b) {
    return {a[0]-b[0], a[1]-b[1], a[2]-b[2]};
}

template<size_t n>
bool finite(const std::array<double,n>& a) {
    return std::all_of(a.begin(),a.end(),[](double x){return std::isfinite(x);});
}

} // namespace

bool previewing() { return preview; }
Preview::Preview() : previous(preview) { preview=true; }
Preview::~Preview() { preview=previous; }

double radians(double deg) { return deg * (pi / 180.); }
double degrees(double rad) { return rad * (180. / pi); }

// NumPy rounds scaled binary64 values, while round(float(...), n) in
// CPython rounds directly to the nearest decimal and converts back.
double np_round(double x, int precision) {
    const double factor = std::pow(10.,std::abs(precision));
    return precision>=0 ? std::nearbyint(x*factor)/factor : std::nearbyint(x/factor)*factor;
}
double py_round(double x, int precision) {
    if (!std::isfinite(x) || precision > 323) return x;
    if (precision < 0) throw std::invalid_argument("negative decimal precision");
    if (precision == 0) return std::nearbyint(x);
    char buf[640];
    const auto r = std::to_chars(buf,buf+sizeof(buf),x,std::chars_format::fixed,precision);
    if (r.ec != std::errc{}) throw std::runtime_error("rounding failed");
    double out;
    const auto f = std::from_chars(buf,r.ptr,out,std::chars_format::fixed);
    if (f.ec != std::errc{}) throw std::runtime_error("rounded result outside binary64 range");
    return out;
}
double norm2(const V2& v) { return std::sqrt(scipy_cblas_ddot64_(2,v.data(),1,v.data(),1)); }
double norm3(const V3& v) { return std::sqrt(scipy_cblas_ddot64_(3,v.data(),1,v.data(),1)); }
V3 matvec(const M3& m, const V3& v) { return product(m,v,no_trans); }
M3 matmul(const M3& a, const M3& b) {
    Flat out;
    scipy_cblas_dgemm64_(row_major,no_trans,no_trans,3,3,3,1.,flat(a).data(),3,
                         flat(b).data(),3,0.,out.data(),3);
    return matrix(out);
}
M3 transpose(const M3& a) {
    M3 out;
    for (int i=0;i<3;++i)
        for (int j=0;j<3;++j) out[i][j]=a[j][i];
    return out;
}
M3 rotz(double rad) {
    const double c=std::cos(rad), s=std::sin(rad);
    return {{{c,-s,0},{s,c,0},{0,0,1}}};
}

const Vec& arm_lower() { return lower; }
const Vec& arm_upper() { return upper; }

FK kinematics(const Vec& q) {
    FK fk;
    Flat r;
    std::array<double,15> axes;
    static_assert(sizeof(axes)==sizeof(fk.axes));
    forward_with_axes(chain,q.data(),fk.p.data(),r.data(),fk.weighted.data(),axes.data());
    std::memcpy(&fk.axes,axes.data(),sizeof(axes));
    fk.R=matrix(r);
    return fk;
}

Vec rad(const Vec& counts) {
    Vec q;
    for (int i=0;i<6;++i) q[i]=(counts[i]-zero[i])*quantum;
    return q;
}
Vec cnt(const Vec& q) {
    Vec c;
    for (int i=0;i<6;++i) c[i]=q[i]/quantum+zero[i];
    return c;
}

Link::Link(int calibration) {
    switch (calibration) {
        case 3: cam=cam3; slope=slope3; e=e3; set_base(b3); break;
        case 4: cam=cam4; slope=slope4; e=e4; set_base(b4); break;
        default: throw std::invalid_argument("unknown offline arm calibration");
    }
    update_limits();
}
void Link::set_base(const Base& base) {
    b=base;
    R=rotz(b[2]);
    t={b[0],b[1],b[3]};
}
void Link::update_limits() {
    for (int i=0;i<6;++i) {
        lo[i]=lower[i]-e[i];
        hi[i]=upper[i]-e[i];
    }
}
V3 Link::arm(const V3& p) const {
    V3 a=side(minus(p,t));
    for (auto& x:a) x/=1000.;
    return a;
}
V3 Link::plate(const V3& p) const {
    V3 a=matvec(R,{p[0]*1000.,p[1]*1000.,p[2]*1000.});
    for (int i=0;i<3;++i) a[i]+=t[i];
    return a;
}
V3 Link::side(const V3& v) const { return product(R,v,trans); }
Vec Link::q(const Vec& counts) const {
    Vec a=rad(counts);
    for (int i=0;i<6;++i) a[i]-=e[i];
    return a;
}
Vec Link::c(const Vec& q) const {
    Vec a;
    for (int i=0;i<6;++i) a[i]=q[i]+e[i];
    return cnt(a);
}

IK Link::ik(const V3& target, const V3& side, const Vec& seed) const {
    if (!finite(target) || !finite(side) || !finite(seed) || !finite(lo) ||
        !finite(hi) || !std::isfinite(lean)) throw Trouble("nonfinite inverse kinematics input");
    for (int i=0;i<6;++i) if (lo[i]>hi[i]) throw Trouble("invalid arm limits");
    if (!std::isfinite(pitch)) throw Trouble("nonfinite wrist pitch");
    const double f=radians(pitch ? pitch : lean), co=std::cos(f), si=std::sin(f);
    V3 down, axis, goal;
    V3 direction{target[0]-.0388,target[1],0};
    double dist=norm3(direction);
    if(dist>1e-6) for(auto& x:direction) x/=dist;
    else direction={1,0,0};
    for (int j=0;j<3;++j) {
        down[j]=pitch ? (j==2 ? -co : 0.)+direction[j]*si : (j==2 ? -co : 0.)-side[j]*si;
        axis[j]=side[j]*co-(j==2 ? si : 0.);
        goal[j]=target[j]-.011*(down[j]-(j==2 ? -1. : 0.));
    }
    if(pitch) {
        const double projection=scipy_cblas_ddot64_(3,side.data(),1,down.data(),1);
        for(int j=0;j<3;++j) axis[j]=side[j]-projection*down[j];
        const double h=norm3(axis);
        if(h>1e-6) for(auto& x:axis) x/=h;
        else axis=side;
    }
    Vec q=seed;
    if(plan.plate_sort) {
        V3 p{};
        Flat r{};
        current_arm_ik(chain,q.data(),goal.data(),down.data(),pitch ? axis.data() : side.data(),
                       lo.data(),hi.data(),p.data(),r.data());
        const auto R=matrix(r);
        if(!finite(q) || !finite(p)) throw Trouble("invalid inverse kinematics result");
        return {q,norm3(minus(goal,p))*1000.,angle(R,2,down),angle(R,0,axis)};
    }
    const int n=native_ik(chain,goal.data(),pitch ? axis.data() : side.data(),down.data(),lo.data(),hi.data(),
                          q.data(),previewing(),nullptr);
    if (n<=0) throw Trouble("inverse kinematics failed ("+std::to_string(n)+")");
    const auto fk=kinematics(q);
    return {q, norm3(minus(goal,fk.p))*1000., angle(fk.R,2,down), angle(fk.R,0,axis)};
}

Link link_only(double reach, double phi) {
    Link k(4);
    k.set_base({0.,reach,-pi/2-phi,-3.4});
    return k;
}
Link link_and_cam() {
    Link k(4);
    k.set_base(mat_base);
    k.cam=mat_camera;
    return k;
}
Link corrected(const Link& link, double turn, const V2& shift) {
    Link k=link;
    const double a=radians(turn);
    k.b[0]+=shift[0];
    k.b[1]+=shift[1];
    k.b[2]+=a;
    // Preserve accumulated orientation. Rebuilding from yaw changes rounding.
    k.R=matmul(rotz(a),link.R);
    k.t={k.b[0],k.b[1],k.b[3]};
    return k;
}
double bearing(const Link& link, const V2& target) {
    const auto p=link.arm({target[0],target[1],0});
    return std::atan2(p[1],p[0]);
}

} // namespace so
