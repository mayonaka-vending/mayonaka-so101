// Pick at a pose shown by hand. All inputs and outputs are simulated counts.
#include "plan.hpp"
#include "abi.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace so {
namespace {
#include "model.inc"

constexpr double tip=.011, aside=.003, up=.004, lift=.040;

V3 column(const M3& a, int j) { return {a[0][j],a[1][j],a[2][j]}; }
V3 cross(const V3& a, const V3& b) {
    return {a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]};
}
V3 delta(const V3& a, const V3& b) { return {a[0]-b[0],a[1]-b[1],a[2]-b[2]}; }

// Both inversions omit roll and jaw. Vertical moves also hold the base still.
struct ShownSolve {
    BlasInt m=6, n, nrhs=1, rank=0, info=0, lwork=-1;
    BlasInt iwork[128]{};
    double work[4096]{}, sv[4]{}, a[24]{}, rhs[6]{}, rcond;
    int skip;

    void gelsd() {
        scipy_dgelsd_64_(&m,&n,&nrhs,a,&m,rhs,&m,sv,&rcond,&rank,work,&lwork,iwork,&info);
        if (info) throw Trouble("least-squares failure for shown spot");
    }
    explicit ShownSolve(bool vertical)
        : n(vertical ? 3 : 4),
          rcond(vertical ? std::numeric_limits<double>::epsilon()*6 : .001),
          skip(vertical ? 1 : 0) {
        gelsd();
        if (!(work[0]>=1 && work[0]<=4096) || iwork[0]>128)
            throw Trouble("unexpected workspace for shown spot");
        lwork=static_cast<BlasInt>(work[0]);
    }
    void step(Vec& q, const FK& fk, const V3& goal, const V3& w) {
        for (int i=0;i<n;++i) {
            for (int j=0;j<6;++j)
                a[6*i+j]=fk.weighted[6*(i+skip)+j]*(j<3 ? 1. : 2.);
        }
        for (int j=0;j<3;++j) {
            rhs[j]=goal[j]-fk.p[j];
            rhs[j+3]=.2*w[j];
        }
        gelsd();
        for (int i=0;i<n;++i) {
            if (!std::isfinite(rhs[i])) throw Trouble("invalid step for shown spot");
            q[i+skip]+=std::clamp(rhs[i],-.1,.1);
            if (!skip) q[i]=std::clamp(q[i],lower[i],upper[i]);
        }
    }
};

std::string rounded(double x) { return std::to_string(static_cast<int>(std::nearbyint(x))); }

} // namespace

std::optional<Vec> straight(const Vec& counts) {
    auto q=rad(counts);
    const auto start=kinematics(q);
    const auto& r=start.R;
    const V3 side{r[0][0],r[1][0],r[2][0]*0.};
    const double d=norm3(side);
    if (d==0.) return {};
    V3 goal;
    for (int j=0;j<3;++j)
        goal[j]=start.p[j]+aside*side[j]/d+tip*r[j][2]+(j==2 ? tip+up : 0.);
    ShownSolve solver(false);
    for (int i=0;i<300;++i) {
        const auto fk=kinematics(q);
        if (fk.R[2][2]>0.) return {};
        solver.step(q,fk,goal,cross(column(fk.R,2),{0.,0.,-1.}));
    }
    const auto fk=kinematics(q);
    if (!(norm3(delta(fk.p,goal))<.0015 && fk.R[2][2]<-.998)) return {};
    auto out=cnt(q);
    out[5]=counts[5];
    return out;
}

std::optional<Vec> raise_to(const Vec& counts, double dz) {
    auto q=rad(counts);
    const auto start=kinematics(q);
    auto goal=start.p;
    goal[2]+=dz;
    ShownSolve solver(true);
    for (int i=0;i<200;++i) {
        const auto fk=kinematics(q);
        V3 w{};
        for (int k=0;k<3;++k) {
            const auto v=cross(column(fk.R,k),column(start.R,k));
            for (int j=0;j<3;++j) w[j]+=v[j];
        }
        for (auto& x:w) x*=.5;
        solver.step(q,fk,goal,w);
    }
    if (norm3(delta(kinematics(q).p,goal))>.002) return {};
    for (int i=1;i<=3;++i) if (q[i]<lower[i] || q[i]>upper[i]) return {};
    auto out=cnt(q);
    out[5]=counts[5];
    return out;
}

std::string check_shown(const Vec& counts) {
    const auto q=rad(counts);
    const auto fk=kinematics(q);
    V3 p=fk.p;
    for (int i=0;i<3;++i) p[i]+=tip*fk.R[i][2];
    const double tilt=degrees(std::acos(std::clamp(-fk.R[2][2],-1.,1.)));
    const double reach=std::hypot(p[0],p[1])*1000.;
    if (tilt>40) return "the gripper leans "+rounded(tilt)+" degrees, point it more downwards";
    if (reach<150) return "the spot is "+rounded(reach)+" mm from the base, move block and gripper further away";
    if (reach>265) return "the spot is "+rounded(reach)+" mm from the base, bring block and gripper closer";
    if (p[2]>.030) return "the finger tips are "+rounded(p[2]*1000)+" mm up, let them rest on the table";
    if (p[2]<-.035) return "the finger tips seem to be below the table, is the arm clamped flat?";
    if (std::abs(q[0])>radians(60.)) return "the block is too far to the side";
    const auto aligned=straight(counts);
    if (!aligned || !raise_to(*aligned,lift)) return "the arm cannot work straight down there, move block and gripper a few cm";
    return {};
}
} // namespace so
