#pragma once
#include <ecm/Ecm.h>
#include <random>

namespace ecm
{
// Feet position in stage units and physical surface identity, valid only for the query
// that produced it. Surface identity is independent of overlapping ECM charts.
struct GroundLocation
{
    Vec3 position;
    uint32_t surface = uint32_t(-1);
};

// Immutable floor/topology query. Owns its preparation; the source Map may be released.
// Grounds movement through connected physical surfaces. Optional horizontal radius checks
// use immutable ECM boundary indices. This is not a triangle/capsule physics sweep.
class GroundQuery
{
  public:
    explicit GroundQuery(const Map &map);
    // Select nearest physical height first, then reject forbidden surfaces (no fall-through).
    bool locate(Vec3 point, GroundLocation &result) const;
    // Trace the horizontal segment through every crossed column, using physical neighbor
    // links only. Input target elevation is ignored. Positive radius additionally checks
    // the entire segment against an overlapping ECM chart. Failure leaves result unchanged.
    bool move(const GroundLocation &from, Vec3 target, GroundLocation &result, double radius = 0) const;
    // Physical connectivity along the short straight segment, ignoring permissions. Used
    // to distinguish overlapping floors while still interacting across chart seams.
    bool sameFloor(const GroundLocation &a, const GroundLocation &b) const;
    bool sharesScene(const GroundQuery &other) const;
    // Uniform proposals over permitted physical surface cells, then radius rejection.
    // Lazily caches permitted IDs; includes stacked floors. Failure leaves result unchanged.
    // With connectedTo, proposals come only from surfaces physically connected to it through
    // permitted links, so the result is never on an unreachable island. Radius clearance can
    // still separate regions (narrow passages), which this check cannot see.
    bool randomPoint(std::mt19937_64 &random, double radius, GroundLocation &result,
                     std::size_t maxAttempts = 128, const GroundLocation *connectedTo = nullptr) const;
    // True when both surfaces lie in one connected region of permitted physical links.
    bool connected(const GroundLocation &a, const GroundLocation &b) const;

  private:
    struct Impl;
    std::shared_ptr<const Impl> impl_;
    bool trace(const GroundLocation &from, Vec3 target, GroundLocation &result, bool permissions) const;
};
} // namespace ecm
