#include <crowdsim/Simulation.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace crowdsim
{
namespace
{
const ecm::Map &checked(const std::shared_ptr<const ecm::Map> &map)
{
    if (!map) throw std::invalid_argument("Simulation needs a navigation map.");
    return *map;
}
}
Simulation::Simulation(std::shared_ptr<const ecm::Map> map, ecm::Path route, const ActorSettings &settings)
    : map_(std::move(map)), ground_(checked(map_)), route_(std::move(route)), settings_(settings)
{
    for (double value : {settings.radius, settings.height, settings.speed, settings.acceleration})
        if (!std::isfinite(value) || value <= 0) throw std::invalid_argument("Actor parameters must be finite and positive.");
    if (settings.height < 2 * settings.radius || settings.height > map_->settings.actorHeight + 1e-9)
        throw std::invalid_argument("Capsule height must cover its diameter and fit the prepared actor height.");
    if (route_.points.empty()) throw std::invalid_argument("Simulation needs a nonempty route.");
    for (auto p : route_.points)
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
            throw std::invalid_argument("Route points must be finite.");
    if (!ground_.locate(route_.points.front(), start_) || !ground_.locate(route_.points.back(), goal_))
        throw std::invalid_argument("Route endpoints need allowed physical floor surfaces.");
    lengths_.push_back(0);
    for (std::size_t i = 1; i < route_.points.size(); ++i)
    {
        auto a = route_.points[i - 1], b = route_.points[i];
        const double dv = map_->settings.up == ecm::UpAxis::Z ? b.y - a.y : b.z - a.z;
        total_ += std::hypot(b.x - a.x, dv) * map_->settings.metersPerUnit;
        lengths_.push_back(total_);
    }
    if (!std::isfinite(total_)) throw std::invalid_argument("Route length overflow.");
    reset();
}

void Simulation::reset()
{
    actor_ = {};
    actor_.ground = start_;
    previousFeet_ = start_.position;
    segment_ = 1;
    accumulator_ = 0;
    paused_ = true;
    if (total_ <= 1e-10)
        actor_.status = start_.surface == goal_.surface ? ActorStatus::Arrived : ActorStatus::Blocked;
}

void Simulation::advance(double frameSeconds)
{
    if (!std::isfinite(frameSeconds) || frameSeconds < 0)
        throw std::invalid_argument("Frame duration must be finite and nonnegative.");
    if (paused_) return;
    accumulator_ += std::min(frameSeconds, 0.25);
    while (accumulator_ + 1e-12 >= fixedStep)
    {
        singleStep();
        accumulator_ = std::max(0.0, accumulator_ - fixedStep);
    }
}

ecm::Vec3 Simulation::renderPosition() const
{
    const double t = paused_ ? 1.0 : std::clamp(accumulator_ / fixedStep, 0.0, 1.0);
    const auto a = previousFeet_, b = actor_.ground.position;
    return {a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), a.z + t * (b.z - a.z)};
}

void Simulation::singleStep()
{
    if (actor_.status != ActorStatus::Walking)
    {
        previousFeet_ = actor_.ground.position;
        return;
    }
    const auto previous = actor_.ground.position;
    previousFeet_ = previous;
    const double remaining = total_ - actor_.distance;
    const double desired = std::min(settings_.speed, std::sqrt(2 * settings_.acceleration * remaining));
    const double change = settings_.acceleration * fixedStep;
    const double speed = std::clamp(desired, std::max(0.0, actor_.speed - change), actor_.speed + change);
    const double destination = std::min(total_, actor_.distance + (actor_.speed + speed) * 0.5 * fixedStep);
    while (segment_ < route_.points.size())
    {
        const double length = lengths_[segment_] - lengths_[segment_ - 1];
        if (length <= 1e-12) { ++segment_; continue; }
        const double progress = std::min(destination, lengths_[segment_]);
        const double t = std::clamp((progress - lengths_[segment_ - 1]) / length, 0.0, 1.0);
        const auto a = route_.points[segment_ - 1], b = route_.points[segment_];
        const ecm::Vec3 target{a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), a.z + t * (b.z - a.z)};
        ecm::GroundLocation next;
        if (!ground_.move(actor_.ground, target, next))
        {
            actor_.status = ActorStatus::Blocked;
            actor_.speed = 0;
            actor_.velocity = {};
            return;
        }
        actor_.ground = next;
        actor_.distance = progress;
        if (destination < lengths_[segment_]) break;
        ++segment_;
    }
    actor_.speed = speed;
    const double scale = map_->settings.metersPerUnit / fixedStep;
    const auto now = actor_.ground.position;
    actor_.velocity = {(now.x - previous.x) * scale, (now.y - previous.y) * scale, (now.z - previous.z) * scale};
    if (actor_.distance >= total_ - 1e-10)
    {
        actor_.status = actor_.ground.surface == goal_.surface ? ActorStatus::Arrived : ActorStatus::Blocked;
        actor_.speed = 0;
        actor_.velocity = {};
    }
}
} // namespace crowdsim
