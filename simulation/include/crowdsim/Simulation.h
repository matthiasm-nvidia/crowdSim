#pragma once
#include <ecm/GroundQuery.h>
#include <memory>
#include <vector>

namespace crowdsim
{
enum class ActorStatus { Walking, Arrived, Blocked, Waiting };
struct ActorSettings
{
    double radius = 0.3, height = 1.8; // meters; height includes both hemispheres
    double speed = 1.4, acceleration = 2.0; // m/s, m/s²
};
struct Actor
{
    ecm::GroundLocation ground; // feet, not capsule center
    ecm::Vec3 velocity; // meters/second, including stair height changes
    double speed = 0; // horizontal speed, m/s
    double distance = 0; // horizontal meters: route progress in Simulation, distance traveled in Crowd
    ActorStatus status = ActorStatus::Walking;
};

// One-actor milestone. No renderer, USD, wall clock, threads, or actor avoidance.
// The route must be produced by findPath on this map with settings.radius clearance.
// Horizontal route geometry is followed exactly; floor connections supply elevation.
class Simulation
{
  public:
    static constexpr double fixedStep = 1.0 / 60.0;
    Simulation(std::shared_ptr<const ecm::Map> map, ecm::Path route, const ActorSettings &settings = {});
    const Actor &actor() const { return actor_; }
    const ActorSettings &settings() const { return settings_; }
    void reset();
    void setPaused(bool paused)
    {
        if (paused_ == paused) return;
        paused_ = paused;
        accumulator_ = 0;
        previousFeet_ = actor_.ground.position;
    }
    bool paused() const { return paused_; }
    // At most 0.25 seconds is consumed per frame, avoiding unbounded catch-up after a stall.
    void advance(double frameSeconds);
    void singleStep(); // advances one tick, even while paused
    // Feet blended between the previous and current tick by the unconsumed frame time, so
    // display is smooth at any refresh rate. Simulation state itself is not interpolated.
    ecm::Vec3 renderPosition() const;

  private:
    std::shared_ptr<const ecm::Map> map_;
    ecm::GroundQuery ground_;
    ecm::Path route_;
    ActorSettings settings_;
    Actor actor_;
    ecm::GroundLocation start_, goal_;
    ecm::Vec3 previousFeet_;
    std::vector<double> lengths_;
    double total_ = 0, accumulator_ = 0;
    std::size_t segment_ = 1;
    bool paused_ = true;
};
} // namespace crowdsim
