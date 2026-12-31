#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>

namespace so::sim {

// First-order sensor temperature, not winding temperature. The same servos
// share a fit but have independent starting temperatures and heat histories.
class MotorHeat {
public:
    using Axes=std::array<double,6>;
    enum class Drive { current, load };
    struct Fit { double tau_s,idle_c,rise_c,unit; Axes ratio,floor; };
    // Primary input is squared current in units of 50 mA. The alternate fit
    // uses squared reported load / (100 counts)^2 for sensitivity analysis.
    static constexpr Fit current{
        1650.,35.4488218166,8.18656736656,50.,
        {.1346295852,.5852503198,.5532737455,.1273692842,.1171286179,.2217021161},
        {3.25541216,0.,0.,0.,4.236888037,7.380536663}};
    static constexpr Fit load{
        1270.,33.7172326214,6.48259593929,100.,
        {1.,.8955817818,1.047894482,.7521295897,1.,1.},
        {25.48370161,0.,0.,0.,23.42160175,41.12406317}};

    explicit MotorHeat(Axes initial,Drive drive=Drive::current,double multiplier=1.)
        : fit_(drive==Drive::current?current:load),scale_(multiplier),
          initial_(initial),temp_(initial),peak_(initial) {
        if(!std::isfinite(scale_) || scale_<=0 || scale_>4)
            throw std::invalid_argument("invalid thermal input multiplier");
        for(double t:initial)
            if(!std::isfinite(t)||t<0||t>255)
                throw std::invalid_argument("invalid virtual motor temperature");
    }

    // MuJoCo effort is signed, normalized to 1000 at stall. It is not the
    // servo current register. Convert only inside this thermal estimate.
    double input(size_t j,double effort) const {
        if(!std::isfinite(effort)) throw std::invalid_argument("nonfinite motor effort");
        return scale_*std::max(fit_.floor.at(j),std::min(1000.,std::abs(effort))*fit_.ratio.at(j));
    }
    void advance(double dt,const Axes& effort,const std::array<bool,6>& enabled) {
        if(!std::isfinite(dt)||dt<0) throw std::invalid_argument("invalid thermal interval");
        const double b=-std::expm1(-dt/fit_.tau_s);
        for(size_t j=0;j<6;++j) {
            const double u=enabled[j]?input(j,effort[j])/fit_.unit:0.;
            const double q=u*u;
            dose_[j]+=q*dt;
            temp_[j]+=b*(fit_.idle_c+fit_.rise_c*q-temp_[j]);
            peak_[j]=std::max(peak_[j],temp_[j]);
        }
    }
    uint8_t sensor(size_t j) const {
        return static_cast<uint8_t>(std::round(std::clamp(temp_.at(j),0.,255.)));
    }
    const Axes& initial() const { return initial_; }
    const Axes& temperature() const { return temp_; }
    const Axes& peak() const { return peak_; }
    const Axes& dose() const { return dose_; }
    double multiplier() const { return scale_; }
    Drive drive() const { return fit_.unit==current.unit?Drive::current:Drive::load; }
private:
    Fit fit_;
    double scale_;
    Axes initial_,temp_,peak_,dose_{};
};
} // namespace so::sim
