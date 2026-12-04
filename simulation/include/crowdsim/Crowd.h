#pragma once
#include <crowdsim/Simulation.h>
#include <ecm/Obstacles.h>
#include <cstdint>

namespace crowdsim
{
using ActorId = uint64_t;
struct CrowdActor
{
    ActorId id = 0;
    ActorSettings settings;
    Actor state;
    ecm::Vec3 start, destination;
    double waitingSeconds = 0;
    std::size_t neighbors = 0, replans = 0;
    bool routePending = true;
};
struct CrowdStats
{
    std::size_t pathsThisStep = 0, neighborChecks = 0;
};
// Cumulative wall-clock milliseconds, collected only when profiling is enabled.
struct CrowdTimings
{
    std::size_t steps = 0, paths = 0, pathFailures = 0;
    double planning = 0, neighbors = 0, steering = 0, separation = 0, safety = 0, update = 0;
};

// Fixed-step crowd with shared immutable navigation profiles and per-actor routes.
// Maps must come from the same PreparedScene (different permission variants are allowed).
// add/setDestination queue route work; at most two paths are computed per tick.
class Crowd
{
  public:
    static constexpr double fixedStep = Simulation::fixedStep;
    static constexpr double arrivalTolerance = 0.10; // meters, full 3D feet-to-goal distance
    // Random goals leave room around a stopped actor for others to pass: at least
    // 1.25 m obstacle clearance, or three actor radii plus 0.2 m for larger actors.
    static double randomGoalClearance(double actorRadius);
    Crowd();
    ~Crowd();
    Crowd(const Crowd &) = delete;
    Crowd &operator=(const Crowd &) = delete;
    ActorId add(std::shared_ptr<const ecm::Map> map, ecm::Vec3 start, ecm::Vec3 destination,
                const ActorSettings &settings = {});
    // Add up to count (1..1000) randomly placed, nonoverlapping actors. Returns the number
    // placed; cramped scenes may fit fewer. Seeded for reproducible scenarios. Initial
    // Goals are separated by body diameters, arrival tolerances and a passing margin.
    // Goals require randomGoalClearance(); no narrow-passage fallback. Throws when no
    // open goal can be sampled. Unreachable goals are resampled through the route queue.
    std::size_t addRandom(std::shared_ptr<const ecm::Map> map, std::size_t count,
                          const ActorSettings &settings, uint64_t seed);
    bool remove(ActorId id);
    bool setDestination(ActorId id, ecm::Vec3 destination);
    // Replace all scene obstacles between ticks. Builds changed charts synchronously and
    // switches every permission profile together. Valid remaining routes are retained;
    // invalid/previously blocked routes enter the normal two-per-tick planning queue.
    // Throws without changing the crowd if geometry is invalid or a live actor would be
    // covered (including radius clearance). Blocked destinations are allowed and can reopen.
    // New actors automatically use the current obstacles with their supplied base map.
    // Requires an existing actor for a nonempty set; before spawning use updateObstacles().
    void setObstacles(const std::vector<ecm::Obstacle> &obstacles);
    const CrowdActor *find(ActorId id) const;
    const std::vector<CrowdActor> &actors() const;
    const CrowdStats &stats() const;
    void setProfiling(bool enabled); // Resets cumulative timings; disabled by default.
    const CrowdTimings &timings() const;
    // Restore the collision-free group checkpoint recorded on the last successful add.
    // Throws without resetting if an obstacle now covers a checkpoint position.
    void reset();
    void setPaused(bool paused);
    bool paused() const;
    void advance(double frameSeconds);
    void singleStep();
    ecm::Vec3 renderPosition(ActorId id) const;

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
} // namespace crowdsim
