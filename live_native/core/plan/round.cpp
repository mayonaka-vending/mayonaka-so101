#include "round.hpp"
#include <charconv>
#include <cmath>
#include <stdexcept>

namespace so {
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
}
