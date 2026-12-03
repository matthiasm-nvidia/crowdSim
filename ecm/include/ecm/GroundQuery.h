#pragma once
#include <ecm/Ecm.h>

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
// This grounds movement along an already clearance-checked route. It is not a capsule
// collision sweep: static radius clearance is supplied by findPath, not by this class.
class GroundQuery
{
  public:
    explicit GroundQuery(const Map &map);
    // Select nearest physical height first, then reject forbidden surfaces (no fall-through).
    bool locate(Vec3 point, GroundLocation &result) const;
    // Trace the horizontal segment through every crossed column, using physical neighbor
    // links only. Input target elevation is ignored. Failure leaves result unchanged.
    bool move(const GroundLocation &from, Vec3 target, GroundLocation &result) const;

  private:
    struct Impl;
    std::shared_ptr<const Impl> impl_;
};
} // namespace ecm
