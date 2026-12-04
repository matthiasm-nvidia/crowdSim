#pragma once
#include <crowdsim/Crowd.h>

namespace crowdsim
{
// Propose up to count (0..1000) new axis-aligned boxes, with independent world-axis
// lengths in [0.5, 1.5] meters. Existing obstacles are not included in the result.
// Uses the map's permitted floor and clearance, rejects slopes/steps under the full
// footprint, and checks box bounds against existing obstacles and actor cylinders.
// Actor current/start/goal positions are protected, with extra room for rasterization.
// Bounds of existing obstacles are conservative for arbitrary affine mesh transforms.
// Seeded and bounded: crowded scenes return fewer boxes rather than relaxing clearance.
// Does not modify the map or actors. Apply the combined set with Crowd::setObstacles
// (or ecm::updateObstacles) after placement. This is not a triangle physics query.
std::vector<ecm::Obstacle> placeRandomBoxObstacles(const ecm::Map &map,
    const std::vector<CrowdActor> &actors, const std::vector<ecm::Obstacle> &existing,
    std::size_t count, uint64_t seed);

struct ObstacleMotionBatch
{
    std::vector<ecm::Obstacle> obstacles; // complete proposed set; stable IDs, order and meshes
    std::size_t moved = 0;
};

// Reuses a floor query for an obstacle-free map of the required permission profile.
// Visits at most count boxes per call in rotation, so blocked boxes cannot starve others.
// Proposes nearby horizontal jumps, retaining size and floor height. Only final positions
// are checked against actors/obstacles: these are relocations, not swept physical movement.
// Apply the result transactionally through Crowd::setObstacles before moving actors again.
class BoxObstacleMotion
{
  public:
    BoxObstacleMotion(const ecm::Map &obstacleFreeMap, uint64_t seed);
    ~BoxObstacleMotion();
    BoxObstacleMotion(const BoxObstacleMotion &) = delete;
    BoxObstacleMotion &operator=(const BoxObstacleMotion &) = delete;
    ObstacleMotionBatch propose(const std::vector<CrowdActor> &actors,
        const std::vector<ecm::Obstacle> &existing, std::size_t count, double maxDistance = 1.0);
  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
} // namespace crowdsim
