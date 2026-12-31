#pragma once

#include "control.hpp"
#include <algorithm>
#include <cmath>

namespace so::transfer {

// Keep every joint target and every feedback poll. Change only the minimum
// time between monitored ticks in the middle of an eligible transit.
enum class Timing { original, shorter };
enum class Segment { transport, approach };
enum class Period { normal, three, four };
inline constexpr double seconds(Period period) {
    // Reserve extra spacing for interleaved writes and readback on four-count steps.
    return period==Period::three ? .030 : period==Period::four ? .038 : .040;
}
static_assert(3./seconds(Period::three)<=SO101_SPEED && 4./seconds(Period::four)<=SO101_SPEED);
inline bool warning(const Arm& arm) {
    return !arm.has_at || std::any_of(arm.strikes.begin(),arm.strikes.end(),
                                      [](int n){return n!=0;});
}
inline Period transit(Timing timing, Segment segment, double speed, int k, int ticks,
                      const Arm& arm) {
    const int tail=segment==Segment::approach ? 50 : 20;
    if(timing==Timing::original || k<=8 || k>ticks-tail || speed>3.5 || warning(arm))
        return Period::normal;
    return speed<=3. ? Period::three : Period::four;
}

// This window owns no motor I/O. Every observation follows a normal
// monitored tick. An outstanding strike vetoes the shortcut for this stop.
// Compare motion, not absolute loading error (gravity biases the encoders).
class QuietWindow {
    Vec lo{}, hi{}, targets{};
    int consecutive=0;
    bool veto=false;
public:
    bool observe(const Arm& arm) {
        if (warning(arm)) veto=true;
        if (veto) return false;
        bool reset=!consecutive || targets!=arm.sent;
        for(int j=0;j<6;++j) {
            lo[j]=std::min(lo[j],arm.at[j]);
            hi[j]=std::max(hi[j],arm.at[j]);
            if(hi[j]-lo[j]>1.) reset=true;
        }
        if(reset) {
            lo=hi=arm.at;
            targets=arm.sent;
            consecutive=0;
        }
        return ++consecutive>=5;
    }
};

// Keep all twelve samples. Only the last four dwell intervals may shrink,
// and only after observing a quiet window. Keep all eight pre-leg holds.
template<class Tick>
void settle(const Arm& arm, Timing timing, Tick tick) {
    QuietWindow window;
    bool quiet=false;
    for (int i=1;i<=12;++i) {
        tick(i>8 && quiet ? Period::three : Period::normal);
        quiet=timing==Timing::shorter && window.observe(arm);
    }
}
} // namespace so::transfer
