#pragma once
#include "control/control.hpp"
#include <array>
#include <filesystem>
#include <vector>

namespace so {
// Bounded diagnostic storage. Recording never issues a bus request.
class Trace {
    struct Reply {
        uint64_t ns;
        uint32_t offset;
        uint16_t count;
        uint8_t id;
    };
    struct Row {
        std::array<char,96> phase;
        double time, total_ma, min_volts;
        int max_temp;
        Vec ref, sent;
        std::array<so101_sample,6> samples;
    };
    std::vector<Reply> records;
    std::vector<uint8_t> raw;
    size_t limit;
    std::vector<Row> rows;
    bool enabled=false, truncated=false;
public:
    explicit Trace(size_t capacity=420000);
    void start() noexcept { enabled=true; }
    void observe(int id, const Packet& raw) noexcept;
    void measure(const Arm&,double time,double ma,double volts,int temp) noexcept;
    struct Status {
        size_t replies=0, matched=0, partial=0, unmatched=0, unlinked=0;
        bool truncated=false;
    };
    Status save(const std::filesystem::path& directory,bool all_off) const;
};
}
