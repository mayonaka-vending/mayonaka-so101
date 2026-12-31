#include "sim/thermal.hpp"
#include <cassert>
#include <cmath>
#include <limits>
using Heat=so::sim::MotorHeat;
using A=Heat::Axes;
template<class F> void reject(F f) {
    try { f();assert(false); } catch(const std::invalid_argument&) {}
}
int main() {
    const A t{30.,32.,34.,36.,38.,40.};
    Heat a(t),b(t);
    assert(a.sensor(0)==30 && a.sensor(5)==40);
    A effort{0.,-100.,0.,0.,0.,0.};
    std::array<bool,6> on{false,true,false,false,false,false};
    a.advance(100.,effort,on);
    effort[1]=100.;
    for(int i=0;i<20000;++i)b.advance(.005,effort,on);
    for(int j=0;j<6;++j) {
        const double u=(j==1?100.*.5852503198/50.:0.);
        const double target=35.4488218166+8.18656736656*u*u;
        const double expected=target+(t[j]-target)*std::exp(-100./1650.);
        assert(std::abs(a.temperature()[j]-expected)<1e-10);
        assert(std::abs(b.temperature()[j]-expected)<1e-9);
        assert(std::abs(a.dose()[j]-100.*u*u)<1e-10);
        assert(a.peak()[j]==std::max(t[j],a.temperature()[j]));
    }
    Heat threshold({42.49,42.50,44.49,44.50,50.49,50.50});
    for(int j=0;j<6;++j)assert(threshold.sensor(j)==A({42,43,44,45,50,51})[j]);
    threshold.advance(5000.,effort,{});
    assert(threshold.temperature()[5]<40. && threshold.peak()[5]==50.5);
    Heat stress(t,Heat::Drive::current,1.25);
    stress.advance(100.,effort,on);
    assert(std::abs(stress.dose()[1]-a.dose()[1]*1.5625)<1e-9);
    Heat other(t,Heat::Drive::load);
    assert(other.input(1,100.)==100.*Heat::load.ratio[1]);
    assert(other.input(0,0.)==Heat::load.floor[0]);
    reject([&]{a.advance(-.01,effort,on);});
    reject([&]{a.input(0,std::numeric_limits<double>::infinity());});
    reject([&]{Heat h(t,Heat::Drive::current,0.);});
    reject([&]{Heat h({34,34,34,-1,34,34});});
    reject([&]{Heat h({34,34,34,NAN,34,34});});
}
