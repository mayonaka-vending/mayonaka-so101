#pragma once
#include "plan.hpp"
#include <filesystem>
#include <memory>

namespace so {

// Ray tests against the archived nominal arm and both printed caps.
// Each instance owns its simulation state. No camera or rendering API.
class Fingertips {
    struct Geometry;
    std::unique_ptr<Geometry> geometry;
public:
    explicit Fingertips(const std::filesystem::path& assets);
    ~Fingertips();
    Fingertips(const Fingertips&) = delete;
    Fingertips& operator=(const Fingertips&) = delete;
    V2 shares(const Vec& counts, const Link& link);
    Views view(const Link& link=link_and_cam(), V2 at={8.,-10.});
};

// Optionally retain the 60 poses in angle-major, seed-minor order for audits.
Views view(const Link& link, const Share& visibility, const V2& at, std::vector<IK>* solutions);

} // namespace so
