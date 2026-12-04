#include <crowdsim/Crowd.h>
#include "LocalAvoidance.h"
#include "SpatialGrid.h"
#include <algorithm>
#include <chrono>
#include <limits>
#include <stdexcept>

namespace crowdsim
{
using detail::V2;
namespace
{
bool finite(ecm::Vec3 p){return std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.z);}
void validateSettings(const ActorSettings &settings, const ecm::Map &map)
{
    for(double v:{settings.radius,settings.height,settings.speed,settings.acceleration})
        if(!std::isfinite(v)||v<=0||v>10000)throw std::invalid_argument("Actor parameters must be finite, positive, and at most 10000.");
    if(settings.height<2*settings.radius||settings.height>map.settings.actorHeight+1e-9)
        throw std::invalid_argument("Capsule dimensions do not fit the prepared actor height.");
}
struct Navigation
{
    std::shared_ptr<const ecm::Map> base;
    std::shared_ptr<const ecm::Map> map;
    ecm::GroundQuery ground;
    explicit Navigation(std::shared_ptr<const ecm::Map> source, const std::vector<ecm::Obstacle> &obstacles = {})
        :base(source),map(obstacles.empty()?std::move(source):
            std::make_shared<const ecm::Map>(ecm::updateObstacles(*source,obstacles))),ground(*map){}
    Navigation(std::shared_ptr<const ecm::Map> source, std::shared_ptr<const ecm::Map> updated)
        :base(std::move(source)),map(std::move(updated)),ground(*map){}
};
struct Agent
{
    std::shared_ptr<Navigation> navigation;
    ecm::GroundLocation origin;
    ecm::Vec3 previous;
    ecm::Path route;
    std::vector<double> remaining;
    std::size_t waypoint=0;
    double bestRemaining=INFINITY,cooldown=0;
    bool randomGoal=false;
    bool directGoal=false;
    bool reachedGoal=false;
    double yieldSeconds=0;
    ecm::Vec3 yieldTarget;
    V2 heading;
};
}
struct Crowd::Impl
{
    std::vector<CrowdActor> actors;
    std::vector<Agent> agents;
    std::vector<std::shared_ptr<Navigation>> navigation;
    std::vector<ecm::Obstacle> obstacles;
    ActorId nextId=1;
    std::size_t planCursor=0;
    bool paused=true;
    double accumulator=0;
    CrowdStats stats;
    bool profiling=false;
    CrowdTimings timings;
    std::mt19937_64 random;
    V2 plane(ecm::Vec3 p)const
    {
        const auto &s=navigation.front()->map->settings;
        return {p.x*s.metersPerUnit,(s.up==ecm::UpAxis::Z?p.y:p.z)*s.metersPerUnit};
    }
    double height(ecm::Vec3 p)const
    {
        const auto &s=navigation.front()->map->settings;
        return (s.up==ecm::UpAxis::Z?p.z:p.y)*s.metersPerUnit;
    }
    ecm::Vec3 offset(ecm::Vec3 p,V2 v)const
    {
        const auto &s=navigation.front()->map->settings;
        p.x+=v.x/s.metersPerUnit;
        (s.up==ecm::UpAxis::Z?p.y:p.z)+=v.y/s.metersPerUnit;
        return p;
    }
    bool interact(std::size_t a,std::size_t b)const
    {
        const auto &x=actors[a],&y=actors[b];
        const double ah=height(x.state.ground.position),bh=height(y.state.ground.position);
        if(ah+x.settings.height<=bh+1e-6||bh+y.settings.height<=ah+1e-6)return false;
        return agents[a].navigation->ground.sameFloor(x.state.ground,y.state.ground)||
               agents[b].navigation->ground.sameFloor(y.state.ground,x.state.ground);
    }
    bool targetOnFloor(std::size_t i,ecm::Vec3 target,ecm::GroundLocation &next)const
    {
        const auto &a=actors[i];const auto &q=agents[i].navigation->ground;
        ecm::GroundLocation endpoint;
        return q.locate(target,endpoint)&&q.move(a.state.ground,target,next,a.settings.radius)&&next.surface==endpoint.surface;
    }
    bool yieldForTraffic(std::size_t i,const std::vector<std::size_t> &nearby)
    {
        auto &a=actors[i];auto &m=agents[i];
        if(!m.reachedGoal)return false;
        const auto p=plane(a.state.ground.position);
        std::size_t incoming=actors.size();double closest=INFINITY;
        for(auto j:nearby)
        {
            const auto &other=actors[j];const auto &brain=agents[j];
            if(brain.reachedGoal||other.routePending||other.state.status==ActorStatus::Blocked||detail::length(brain.heading)<.5)continue;
            const auto relative=p-plane(other.state.ground.position);
            const double sum=a.settings.radius+other.settings.radius;
            const double ahead=detail::dot(relative,brain.heading);
            const auto right=detail::rightOf(brain.heading,m.navigation->map->settings.up==ecm::UpAxis::Z);
            const double distance=detail::length(relative);
            if(ahead>-sum&&ahead<1.5+sum&&std::abs(detail::dot(relative,right))<sum+.3&&distance<closest)
            {incoming=j;closest=distance;}
        }
        if(incoming<actors.size())
        {
            const auto &other=actors[incoming];
            const double step=a.settings.radius+other.settings.radius+.25;
            const auto right=detail::rightOf(agents[incoming].heading,m.navigation->map->settings.up==ecm::UpAxis::Z);
            const auto clearOfTraffic=[&](ecm::Vec3 target)
            {
                const auto offset=plane(target)-plane(other.state.ground.position);
                const double ahead=detail::dot(offset,agents[incoming].heading);
                const double margin=a.settings.radius+other.settings.radius+.15;
                const double goalGap=std::hypot(detail::length(plane(target)-plane(other.destination)),height(target)-height(other.destination));
                return goalGap>=margin&&(ahead<-(margin-.15)||ahead>1.5+margin||std::abs(detail::dot(offset,right))>=margin);
            };
            if(m.yieldSeconds>0&&clearOfTraffic(m.yieldTarget))
            {m.yieldSeconds=1.0;return true;}
            const double side=detail::dot(p-plane(other.state.ground.position),right)>.05?1.0:-1.0;
            for(double scale:{1.0,.5,.25})for(double sign:{side,-side})
            {
                ecm::GroundLocation target;
                if(targetOnFloor(i,offset(a.destination,right*(step*scale*sign)),target)&&clearOfTraffic(target.position))
                {m.yieldTarget=target.position;m.yieldSeconds=1.0;return true;}
            }
        }
        return m.yieldSeconds>0;
    }
    bool chooseGoal(const Navigation &nav, const ecm::GroundLocation &origin, double radius, ecm::Vec3 &result, ActorId ignore=0)
    {
        for (int attempt=0;attempt<16;++attempt)
        {
            ecm::GroundLocation goal;
            if (!nav.ground.randomPoint(random,Crowd::randomGoalClearance(radius),goal,128,&origin)) return false;
            const auto p=goal.position,start=origin.position;
            const double distance=std::hypot(std::hypot(p.x-start.x,p.y-start.y),p.z-start.z)*nav.map->settings.metersPerUnit;
            if(distance<std::max(0.5,2*radius))continue;
            bool occupied=false;
            for(const auto &other:actors)
            {
                if(other.id==ignore)continue;
                const double gap=radius+other.settings.radius+2*Crowd::arrivalTolerance+.1;
                if(std::abs(height(p)-height(other.destination))<std::max(nav.map->settings.actorHeight,other.settings.height)&&
                   detail::length(plane(p)-plane(other.destination))<gap)
                {occupied=true;break;}
            }
            if(!occupied){result=p;return true;}
        }
        return false;
    }
    void plan(std::size_t i)
    {
        auto &a=actors[i];auto &m=agents[i];
        ecm::PathSettings settings;
        settings.actorRadius=a.settings.radius;settings.smooth=true;
        settings.sampleSpacing=0.2;settings.maxPoints=100000;
        a.routePending=false;++a.replans;++stats.pathsThisStep;
        m.route={};m.remaining.clear();m.waypoint=0;m.bestRemaining=INFINITY;m.directGoal=false;
        m.cooldown=3.0+double(a.id%7)*0.1;
        if(!ecm::findPath(*m.navigation->map,a.state.ground.position,a.destination,m.route,settings))
        {
            if(profiling)++timings.pathFailures;
            a.state.status=ActorStatus::Blocked;
            // A replacement goal still waits for the normal retry cooldown. A small
            // disconnected spawn island may never have a reachable open random goal.
            if(m.randomGoal&&!m.reachedGoal)
                chooseGoal(*m.navigation,a.state.ground,a.settings.radius,a.destination,a.id);
            return;
        }
        m.remaining.resize(m.route.points.size());
        for(std::size_t k=m.route.points.size()-1;k>0;--k)
            m.remaining[k-1]=m.remaining[k]+detail::length(plane(m.route.points[k])-plane(m.route.points[k-1]));
        a.waitingSeconds=0;
        a.state.status=ActorStatus::Walking;
    }
};

Crowd::Crowd():impl_(std::make_unique<Impl>()){}
Crowd::~Crowd()=default;
double Crowd::randomGoalClearance(double radius)
{
    if(!std::isfinite(radius)||radius<=0)throw std::invalid_argument("Actor radius must be finite and positive.");
    return std::max(1.25,3*radius+0.2);
}
const std::vector<CrowdActor> &Crowd::actors()const{return impl_->actors;}
const CrowdStats &Crowd::stats()const{return impl_->stats;}
void Crowd::setProfiling(bool enabled){impl_->profiling=enabled;impl_->timings={};}
const CrowdTimings &Crowd::timings()const{return impl_->timings;}
bool Crowd::paused()const{return impl_->paused;}
const CrowdActor *Crowd::find(ActorId id)const
{
    const auto &actors=impl_->actors;
    auto found=std::find_if(actors.begin(),actors.end(),[&](const auto &a){return a.id==id;});
    return found==actors.end()?nullptr:&*found;
}
ActorId Crowd::add(std::shared_ptr<const ecm::Map> map,ecm::Vec3 start,ecm::Vec3 destination,const ActorSettings &settings)
{
    if(!map||!finite(start)||!finite(destination))throw std::invalid_argument("Actor needs a map and finite endpoints.");
    validateSettings(settings,*map);
    auto &w=*impl_;
    auto found=std::find_if(w.navigation.begin(),w.navigation.end(),[&](const auto &n){return n->base==map;});
    const bool known=found!=w.navigation.end();
    auto nav=known?*found:std::make_shared<Navigation>(map,w.obstacles);
    if(!w.navigation.empty()&&!nav->ground.sharesScene(w.navigation.front()->ground))
        throw std::invalid_argument("All crowd maps must share the same prepared physical scene.");
    ecm::GroundLocation ground,checked;
    if(!nav->ground.locate(start,ground)||!nav->ground.move(ground,ground.position,checked,settings.radius))
        throw std::invalid_argument("Spawn must have physical floor and radius clearance in its permission map.");
    ecm::GroundLocation goal;
    if(!nav->ground.locate(destination,goal)||!nav->ground.move(goal,goal.position,checked,settings.radius))
        throw std::invalid_argument("Destination must have floor and radius clearance in its permission map.");
    if(w.navigation.empty())w.navigation.push_back(nav);
    const auto pos=w.plane(ground.position);
    for(std::size_t i=0;i<w.actors.size();++i)
    {
        const auto &other=w.actors[i];
        if(detail::length(pos-w.plane(other.state.ground.position))<settings.radius+other.settings.radius+0.02&&
           (nav->ground.sameFloor(ground,other.state.ground)||w.agents[i].navigation->ground.sameFloor(other.state.ground,ground)))
            throw std::invalid_argument("Spawn overlaps another actor on the same floor.");
    }
    ecm::preparePathQueries(*nav->map,settings.radius);
    if(!known&&std::find(w.navigation.begin(),w.navigation.end(),nav)==w.navigation.end())w.navigation.push_back(nav);
    CrowdActor actor;
    actor.id=w.nextId++;actor.settings=settings;actor.state.ground=ground;
    actor.start=ground.position;actor.destination=goal.position;actor.state.status=ActorStatus::Waiting;
    Agent meta;meta.navigation=nav;meta.origin=ground;meta.previous=ground.position;
    w.actors.push_back(actor);w.agents.push_back(std::move(meta));
    // Record a collision-free reset checkpoint for the current roster. An occupied old
    // spawn point may have been reused after its previous actor walked away.
    for(std::size_t i=0;i<w.actors.size();++i)
    {w.agents[i].origin=w.actors[i].state.ground;w.actors[i].start=w.actors[i].state.ground.position;}
    return actor.id;
}
std::size_t Crowd::addRandom(std::shared_ptr<const ecm::Map> map, std::size_t count,
                             const ActorSettings &settings, uint64_t seed)
{
    if(!map||count<1||count>1000)throw std::invalid_argument("Random spawning needs a map and a count from 1 to 1000.");
    validateSettings(settings,*map);
    auto &w=*impl_;
    auto found=std::find_if(w.navigation.begin(),w.navigation.end(),[&](const auto &n){return n->base==map;});
    auto nav=found!=w.navigation.end()?*found:std::make_shared<Navigation>(map,w.obstacles);
    if(!w.navigation.empty()&&!nav->ground.sharesScene(w.navigation.front()->ground))
        throw std::invalid_argument("All crowd maps must share the same prepared physical scene.");
    w.random.seed(seed);
    ecm::GroundLocation openGoal;
    if(!nav->ground.randomPoint(w.random,randomGoalClearance(settings.radius),openGoal,4096))
        throw std::runtime_error("No open random goal positions were found. Goals need at least " +
            std::to_string(randomGoalClearance(settings.radius)) + " m of obstacle clearance; narrow passages are excluded.");
    std::size_t placed=0;
    // Bound placement work when the scene is too small for the requested batch.
    const std::size_t budget=count*40+128;
    for(std::size_t attempt=0;attempt<budget&&placed<count;++attempt)
    {
        ecm::GroundLocation start;
        ecm::Vec3 goal;
        if(!nav->ground.randomPoint(w.random,settings.radius,start))break;
        if(!w.chooseGoal(*nav,start,settings.radius,goal))continue;
        try
        {
            add(map,start.position,goal,settings);
            w.agents.back().randomGoal=true;
            ++placed;
        }
        catch(const std::invalid_argument &)
        {
            // Both points have already passed floor/permission/radius checks. A live
            // actor can still occupy the sampled spawn; try another location.
        }
    }
    return placed;
}
bool Crowd::remove(ActorId id)
{
    auto &w=*impl_;
    for(std::size_t i=0;i<w.actors.size();++i)if(w.actors[i].id==id)
    {
        w.actors.erase(w.actors.begin()+i);w.agents.erase(w.agents.begin()+i);
        if(w.actors.empty()){w.navigation.clear();w.planCursor=0;}
        else w.planCursor%=w.actors.size();
        return true;
    }
    return false;
}
bool Crowd::setDestination(ActorId id,ecm::Vec3 destination)
{
    if(!finite(destination))throw std::invalid_argument("Destination must be finite.");
    auto &w=*impl_;
    for(std::size_t i=0;i<w.actors.size();++i)if(w.actors[i].id==id)
    {
        auto &a=w.actors[i];auto &m=w.agents[i];ecm::GroundLocation goal,checked;
        if(!m.navigation->ground.locate(destination,goal)||!m.navigation->ground.move(goal,goal.position,checked,a.settings.radius))return false;
        a.destination=goal.position;a.routePending=true;a.waitingSeconds=0;
        m.randomGoal=false;
        m.reachedGoal=false;m.yieldSeconds=0;
        a.state.status=ActorStatus::Waiting;a.state.speed=0;a.state.velocity={};
        m.route={};m.remaining.clear();m.cooldown=0;m.previous=a.state.ground.position;
        return true;
    }
    return false;
}
void Crowd::setObstacles(const std::vector<ecm::Obstacle> &obstacles)
{
    auto &w=*impl_;
    if(w.navigation.empty()&&!obstacles.empty())
        throw std::logic_error("Add an actor before updating crowd obstacles, or update its ECM map before spawning.");
    // Build and validate everything before publishing any state, including all profiles.
    auto nextObstacles=obstacles;
    std::vector<std::shared_ptr<Navigation>> navigation;
    navigation.reserve(w.navigation.size());
    for(const auto &old:w.navigation)
        navigation.push_back(std::make_shared<Navigation>(old->base,
            std::make_shared<const ecm::Map>(ecm::updateObstacles(*old->map,obstacles))));
    std::vector<std::shared_ptr<Navigation>> assignments;
    std::vector<bool> replan;
    assignments.reserve(w.actors.size());replan.reserve(w.actors.size());
    for(std::size_t i=0;i<w.actors.size();++i)
    {
        const auto &a=w.actors[i];const auto &m=w.agents[i];
        const auto index=std::size_t(std::find(w.navigation.begin(),w.navigation.end(),m.navigation)-w.navigation.begin());
        const auto &nav=navigation[index];
        ecm::GroundLocation checked;
        if(!nav->ground.move(a.state.ground,a.state.ground.position,checked,a.settings.radius))
            throw std::invalid_argument("Obstacle update would cover a live actor or its radius clearance.");
        if(nav->map->stats.rebuiltCharts)ecm::preparePathQueries(*nav->map,a.settings.radius);
        bool invalid=a.routePending||a.state.status==ActorStatus::Blocked;
        auto from=a.state.ground;
        if(!m.reachedGoal&&!invalid)
            for(std::size_t k=m.waypoint;k<m.route.points.size();++k)
            {
                ecm::GroundLocation target,next;
                if(!nav->ground.locate(m.route.points[k],target)||
                   !nav->ground.move(from,m.route.points[k],next,a.settings.radius)||next.surface!=target.surface)
                {invalid=true;break;}
                from=next;
            }
        assignments.push_back(nav);replan.push_back(invalid);
    }
    w.navigation.swap(navigation);w.obstacles.swap(nextObstacles);
    for(std::size_t i=0;i<w.actors.size();++i)
    {
        auto &a=w.actors[i];auto &m=w.agents[i];
        m.navigation=std::move(assignments[i]);m.yieldSeconds=0;
        if(!replan[i])continue;
        a.routePending=true;a.waitingSeconds=0;a.state.status=ActorStatus::Waiting;
        a.state.speed=0;a.state.velocity={};
        m.cooldown=0;m.route={};m.remaining.clear();m.waypoint=0;m.bestRemaining=INFINITY;
        m.directGoal=false;m.previous=a.state.ground.position;
    }
}
void Crowd::reset()
{
    auto &w=*impl_;
    for(std::size_t i=0;i<w.actors.size();++i)
    {
        ecm::GroundLocation checked;
        if(!w.agents[i].navigation->ground.move(w.agents[i].origin,w.agents[i].origin.position,checked,w.actors[i].settings.radius))
            throw std::invalid_argument("An obstacle covers an actor reset position.");
    }
    w.accumulator=0;w.paused=true;w.planCursor=0;
    for(std::size_t i=0;i<w.actors.size();++i)
    {
        auto &a=w.actors[i];auto &m=w.agents[i];
        a.state={};a.state.ground=m.origin;a.state.status=ActorStatus::Waiting;
        a.routePending=true;a.waitingSeconds=0;a.replans=0;a.neighbors=0;
        m.previous=m.origin.position;m.route={};m.remaining.clear();m.cooldown=0;
        m.heading={};m.directGoal=false;m.reachedGoal=false;m.yieldSeconds=0;
    }
}
void Crowd::setPaused(bool paused)
{
    auto &w=*impl_;if(w.paused==paused)return;
    w.paused=paused;w.accumulator=0;
    for(std::size_t i=0;i<w.actors.size();++i)w.agents[i].previous=w.actors[i].state.ground.position;
}
void Crowd::advance(double frameSeconds)
{
    if(!std::isfinite(frameSeconds)||frameSeconds<0)throw std::invalid_argument("Frame duration must be finite and nonnegative.");
    auto &w=*impl_;if(w.paused)return;
    w.accumulator+=std::min(frameSeconds,0.25);
    while(w.accumulator+1e-12>=fixedStep){singleStep();w.accumulator=std::max(0.0,w.accumulator-fixedStep);}
}
ecm::Vec3 Crowd::renderPosition(ActorId id)const
{
    const auto &w=*impl_;
    for(std::size_t i=0;i<w.actors.size();++i)if(w.actors[i].id==id)
    {
        const auto a=w.agents[i].previous,b=w.actors[i].state.ground.position;
        const double t=w.paused?1:std::clamp(w.accumulator/fixedStep,0.0,1.0);
        return {a.x+t*(b.x-a.x),a.y+t*(b.y-a.y),a.z+t*(b.z-a.z)};
    }
    throw std::out_of_range("Unknown actor ID.");
}
void Crowd::singleStep()
{
    auto &w=*impl_;w.stats={};
    const auto count=w.actors.size();if(!count)return;
    using Clock=std::chrono::steady_clock;
    auto stamp=w.profiling?Clock::now():Clock::time_point{};
    const auto record=[&](double &milliseconds) {
        if(!w.profiling)return;
        const auto now=Clock::now();
        milliseconds+=std::chrono::duration<double,std::milli>(now-stamp).count();stamp=now;
    };
    double maxRadius=0,maxSpeed=0,maxHeight=0;
    for(std::size_t i=0;i<count;++i)
    {
        auto &a=w.actors[i];auto &m=w.agents[i];m.previous=a.state.ground.position;
        m.cooldown=std::max(0.0,m.cooldown-fixedStep);
        m.yieldSeconds=std::max(0.0,m.yieldSeconds-fixedStep);
        if(a.state.status==ActorStatus::Blocked&&m.cooldown==0)a.routePending=true;
        maxRadius=std::max(maxRadius,a.settings.radius);maxSpeed=std::max(maxSpeed,a.settings.speed);
        maxHeight=std::max(maxHeight,a.settings.height);
    }
    const auto planStart=w.planCursor%count;
    for(std::size_t scan=0;scan<count&&w.stats.pathsThisStep<2;++scan)
    {
        const auto i=(planStart+scan)%count;
        if(w.actors[i].routePending){w.plan(i);w.planCursor=(i+1)%count;}
    }
    record(w.timings.planning);
    if(w.profiling){++w.timings.steps;w.timings.paths+=w.stats.pathsThisStep;}
    const double reach=2*maxRadius+3*maxSpeed+0.2;
    detail::SpatialGrid grid(std::max({reach,maxHeight,1.0}));
    for(std::size_t i=0;i<count;++i)
    {const auto p=w.plane(w.actors[i].state.ground.position);grid.add(p.x,p.y,w.height(w.actors[i].state.ground.position),i);}
    std::vector<std::vector<std::size_t>> neighbors(count);
    std::vector<std::pair<std::size_t,std::size_t>> pairs;
    for(std::size_t i=0;i<count;++i)
    {
        const auto p=w.plane(w.actors[i].state.ground.position);
        grid.nearby(p.x,p.y,w.height(w.actors[i].state.ground.position),[&](std::size_t j)
        {
            if(j<=i)return;
            ++w.stats.neighborChecks;
            if(detail::length(w.plane(w.actors[j].state.ground.position)-p)>reach)return;
            const double ih=w.height(w.actors[i].state.ground.position),jh=w.height(w.actors[j].state.ground.position);
            if(ih+w.actors[i].settings.height<=jh+1e-6||jh+w.actors[j].settings.height<=ih+1e-6)return;
            // The safety pass also covers actors whose line of sight is currently hidden by
            // a corner; their proposed moves can bring them into contact this tick.
            pairs.push_back({i,j});
            if(w.interact(i,j)){neighbors[i].push_back(j);neighbors[j].push_back(i);}
        });
    }
    record(w.timings.neighbors);
    std::vector<ecm::GroundLocation> proposals(count);
    std::vector<V2> moves(count);
    std::vector<bool> displaced(count,false);
    for(std::size_t i=0;i<count;++i)
    {
        auto &a=w.actors[i];auto &m=w.agents[i];
        a.neighbors=neighbors[i].size();proposals[i]=a.state.ground;
        if(a.routePending||a.state.status==ActorStatus::Blocked)continue;
        const bool yielding=w.yieldForTraffic(i,neighbors[i]);
        const auto p=w.plane(a.state.ground.position);
        ecm::GroundLocation goal;
        const double goalDistance=detail::length(w.plane(a.destination)-p);
        const double arrivalDistance=std::hypot(goalDistance,w.height(a.destination)-w.height(a.state.ground.position));
        if(!yielding&&arrivalDistance<=arrivalTolerance&&m.navigation->ground.locate(a.destination,goal)&&
           m.navigation->ground.sameFloor(a.state.ground,goal))
        {m.reachedGoal=true;a.state.status=ActorStatus::Arrived;a.state.speed=0;a.state.velocity={};continue;}
        a.state.status=yielding?ActorStatus::Waiting:ActorStatus::Walking;
        if(m.route.points.empty()){a.routePending=true;continue;}
        // Advance along a local, visible section of the route; never snap to a later stacked leg.
        while(m.waypoint+1<m.route.points.size())
        {
            const auto next=m.route.points[m.waypoint+1];ecm::GroundLocation grounded;
            if(detail::length(w.plane(next)-p)>0.8||!w.targetOnFloor(i,next,grounded))break;
            ++m.waypoint;
        }
        auto target=m.route.points[m.waypoint];
        ecm::GroundLocation visibleGoal;
        // After a local detour, an old axis waypoint can keep pulling toward a parked
        // actor. Finish directly when the complete goal connector is statically safe.
        m.directGoal=(goalDistance<4||a.waitingSeconds>.5||m.directGoal)&&w.targetOnFloor(i,a.destination,visibleGoal);
        if(m.directGoal)target=visibleGoal.position;
        if(yielding)target=m.yieldTarget;
        const auto delta=w.plane(target)-p;
        const double distance=detail::length(delta);
        const double routeDistance=distance+((m.directGoal||yielding)?0:m.remaining[m.waypoint]);
        const bool zUp=m.navigation->map->settings.up==ecm::UpAxis::Z;
        if(distance>1e-9)m.heading=delta*(1/distance);
        const double speed=std::min({a.settings.speed,std::sqrt(2*a.settings.acceleration*routeDistance),distance/fixedStep});
        const V2 preferred=distance>1e-10?delta*(speed/distance):V2{};
        std::vector<detail::Neighbor> nearby;
        for(auto j:neighbors[i])
        {
            const auto &other=w.actors[j];
            const bool stationary=other.state.status==ActorStatus::Arrived||other.state.status==ActorStatus::Blocked||other.routePending;
            const double responsibility=m.reachedGoal!=w.agents[j].reachedGoal?(m.reachedGoal?.9:.1):
                (stationary?1.0:(a.id<other.id?.1:.9));
            nearby.push_back({w.plane(other.state.ground.position)-p,w.plane(other.state.velocity),other.settings.radius,
                              responsibility,stationary?V2{}:w.agents[j].heading});
        }
        // Actor velocity is in meters/second, whereas plane() converts stage units.
        for(std::size_t n=0;n<nearby.size();++n)
            nearby[n].velocity=nearby[n].velocity*(1/m.navigation->map->settings.metersPerUnit);
        const auto current=yielding&&distance<.03?V2{}:w.plane(a.state.velocity)*(1/m.navigation->map->settings.metersPerUnit);
        const auto velocity=detail::avoid(current,preferred,a.settings.radius,a.settings.acceleration,fixedStep,nearby,[&](V2 v)
        {
            ecm::GroundLocation next;
            return m.navigation->ground.move(a.state.ground,w.offset(a.state.ground.position,v*fixedStep),next,a.settings.radius);
        },zUp);
        moves[i]=velocity*fixedStep;
        if(!m.navigation->ground.move(a.state.ground,w.offset(a.state.ground.position,moves[i]),proposals[i],a.settings.radius))
        {moves[i]={};proposals[i]=a.state.ground;}
    }
    record(w.timings.steering);
    // Small, bounded position corrections make room when velocity changes alone stall.
    // IDs split the correction 10/90; geometry can transfer responsibility to the actor
    // that has space. Every final segment is checked again by the swept safety pass.
    {
        std::vector<double> pushed(count,0);
        for(int iteration=0;iteration<3;++iteration)
            for(const auto &[i,j]:pairs)
            {
                const auto delta=w.plane(proposals[j].position)-w.plane(proposals[i].position);
                const double distance=detail::length(delta);
                const double clearance=w.actors[i].settings.radius+w.actors[j].settings.radius+.08;
                if(distance>=clearance||distance<1e-9)continue;
                if(!w.interact(i,j))continue;
                if(w.actors[i].state.status==ActorStatus::Arrived&&w.actors[j].state.status==ActorStatus::Arrived)continue;
                const double shareI=w.agents[i].reachedGoal!=w.agents[j].reachedGoal?(w.agents[i].reachedGoal?.9:.1):
                    (w.actors[i].id<w.actors[j].id?.1:.9);
                const auto normal=delta*(1/distance);
                const double correction=std::min(clearance-distance,.04);
                const auto attempt=[&](std::size_t id,V2 shift,ecm::GroundLocation &result)
                {
                    const double amount=detail::length(shift);
                    if(pushed[id]+amount>.04+1e-9)return false;
                    return w.agents[id].navigation->ground.move(w.actors[id].state.ground,
                        w.offset(proposals[id].position,shift),result,w.actors[id].settings.radius);
                };
                const auto shiftI=normal*(-correction*shareI),shiftJ=normal*(correction*(1-shareI));
                ecm::GroundLocation pi,pj;
                bool okI=attempt(i,shiftI,pi),okJ=attempt(j,shiftJ,pj);
                V2 usedI=shiftI,usedJ=shiftJ;
                if(!okI)
                {usedI={};usedJ=normal*correction;pi=proposals[i];okI=true;okJ=attempt(j,usedJ,pj);}
                else if(!okJ)
                {usedJ={};usedI=normal*(-correction);pj=proposals[j];okJ=true;okI=attempt(i,usedI,pi);}
                if(!okI||!okJ)continue;
                proposals[i]=pi;proposals[j]=pj;
                displaced[i]=displaced[i]||detail::length(usedI)>1e-9;
                displaced[j]=displaced[j]||detail::length(usedJ)>1e-9;
                pushed[i]+=detail::length(usedI);pushed[j]+=detail::length(usedJ);
                moves[i]=w.plane(pi.position)-w.plane(w.actors[i].state.ground.position);
                moves[j]=w.plane(pj.position)-w.plane(w.actors[j].state.ground.position);
            }
    }
    record(w.timings.separation);
    // Resolve simultaneous swept conflicts. Stopping a proposal can expose another conflict,
    // so repeat until stable. With nonoverlapping spawns the all-stopped result is always safe.
    for(std::size_t pass=0;pass<count;++pass)
    {
        bool changed=false;
        for(const auto &[i,j]:pairs)
        {
            const auto offset=w.plane(w.actors[j].state.ground.position)-w.plane(w.actors[i].state.ground.position);
            const double safe=w.actors[i].settings.radius+w.actors[j].settings.radius+0.01;
            if(detail::resolveConflict(offset,moves[i],moves[j],safe,w.actors[i].id<w.actors[j].id))
            {
                changed=true;
                if(detail::length(moves[i])<=1e-12)proposals[i]=w.actors[i].state.ground;
                if(detail::length(moves[j])<=1e-12)proposals[j]=w.actors[j].state.ground;
            }
        }
        if(!changed)break;
    }
    record(w.timings.safety);
    for(std::size_t i=0;i<count;++i)
    {
        auto &a=w.actors[i];auto &m=w.agents[i];
        const auto old=a.state.ground.position,next=proposals[i].position;
        a.state.ground=proposals[i];
        a.state.speed=detail::length(moves[i])/fixedStep;
        const double scale=m.navigation->map->settings.metersPerUnit/fixedStep;
        a.state.velocity={(next.x-old.x)*scale,(next.y-old.y)*scale,(next.z-old.z)*scale};
        a.state.distance+=detail::length(moves[i]);
        if(a.routePending||a.state.status==ActorStatus::Blocked)continue;
        if(m.reachedGoal)
        {
            const double goalDistance=std::hypot(detail::length(w.plane(a.destination)-w.plane(next)),w.height(a.destination)-w.height(next));
            if(goalDistance<=arrivalTolerance)a.state.status=ActorStatus::Arrived;
            else
            {
                if(a.state.status!=ActorStatus::Blocked)a.state.status=ActorStatus::Walking;
                if(displaced[i]&&m.yieldSeconds==0)
                {m.yieldTarget=next;m.yieldSeconds=1.0;}
            }
            if(m.yieldSeconds>0&&goalDistance>arrivalTolerance)
            {a.state.status=ActorStatus::Waiting;a.waitingSeconds=0;continue;}
        }
        if(a.routePending||a.state.status==ActorStatus::Arrived||a.state.status==ActorStatus::Blocked)continue;
        const double remaining=m.directGoal?detail::length(w.plane(a.destination)-w.plane(next)):
            detail::length(w.plane(m.route.points[m.waypoint])-w.plane(next))+m.remaining[m.waypoint];
        if(remaining<m.bestRemaining-0.03){m.bestRemaining=remaining;a.waitingSeconds=0;}
        else a.waitingSeconds+=fixedStep;
        a.state.status=a.waitingSeconds>0.75?ActorStatus::Waiting:ActorStatus::Walking;
        if(a.waitingSeconds>2.5&&m.cooldown==0)
        {a.routePending=true;m.cooldown=3.0+double(a.id%7)*0.1;}
    }
    record(w.timings.update);
}
} // namespace crowdsim
