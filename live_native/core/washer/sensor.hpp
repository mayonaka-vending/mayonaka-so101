#pragma once

#include "washer.hpp"
#include "../sim/world.hpp"

namespace so {

// Simulated hand and washer observations for clear_sim.one's plate-free
// scene. All queries use the current world state and an independent PCG stream.
class Sensor final : public Learn {
    World& world;
    Random rng;
    std::array<double,4> rotation;
    V2 shift;
    Vec geometry;
    std::vector<std::pair<V2,Vec>> snapshots;

    V2 rotate(V2 p) const;
    V2 table(V2 p) const;
    V2 error(const Vec& at, const Link& link) const;

public:
    Sensor(World& world, const Json& config);
    bool snap(const Vec& at, const Link&, double dz) override;
    std::optional<Link> solve(const Link& link, double dz) override;
    std::optional<V2> nudge(const Vec& at, const Link& link, double dz) override;
    std::optional<V2> touch(const Vec& at, const Link& link) override;
    Picture again(bool mat) override;
    std::optional<V3> plate(const V3&) override { return {}; }
    void clear_snaps() override { snapshots.clear(); }
    V2 end() const;
};

} // namespace so
