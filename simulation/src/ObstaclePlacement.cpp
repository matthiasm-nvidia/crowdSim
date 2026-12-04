#include <crowdsim/ObstaclePlacement.h>
#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>

namespace crowdsim
{
namespace
{
struct Bounds
{
    ecm::Vec3 lo{INFINITY,INFINITY,INFINITY}, hi{-INFINITY,-INFINITY,-INFINITY};
    void include(ecm::Vec3 p)
    {
        lo={std::min(lo.x,p.x),std::min(lo.y,p.y),std::min(lo.z,p.z)};
        hi={std::max(hi.x,p.x),std::max(hi.y,p.y),std::max(hi.z,p.z)};
    }
    bool overlaps(const Bounds &b,double gap)const
    {
        return lo.x<b.hi.x+gap&&b.lo.x<hi.x+gap&&lo.y<b.hi.y+gap&&b.lo.y<hi.y+gap&&
               lo.z<b.hi.z+gap&&b.lo.z<hi.z+gap;
    }
};
Bounds bounds(const ecm::Obstacle &obstacle)
{
    Bounds result;const auto &m=obstacle.transform;
    for(const auto p:obstacle.mesh.vertices)
    {
        const ecm::Vec3 world{m[0]*p.x+m[4]*p.y+m[8]*p.z+m[12],
                              m[1]*p.x+m[5]*p.y+m[9]*p.z+m[13],
                              m[2]*p.x+m[6]*p.y+m[10]*p.z+m[14]};
        if(!std::isfinite(world.x)||!std::isfinite(world.y)||!std::isfinite(world.z))
            throw std::invalid_argument("Obstacle placement needs finite obstacle bounds.");
        result.include(world);
    }
    return result;
}
bool hitsActor(const Bounds &b,ecm::Vec3 feet,const ActorSettings &actor,bool zUp,double units,double padding)
{
    const double foot=zUp?feet.z:feet.y,lo=zUp?b.lo.z:b.lo.y,hi=zUp?b.hi.z:b.hi.y;
    if(foot+actor.height/units<=lo||hi<=foot)return false;
    const double u=feet.x-std::clamp(feet.x,b.lo.x,b.hi.x);
    const double v=zUp?feet.y-std::clamp(feet.y,b.lo.y,b.hi.y):feet.z-std::clamp(feet.z,b.lo.z,b.hi.z);
    return std::hypot(u,v)*units<actor.radius+padding;
}
bool clearOfActors(const Bounds &b,const std::vector<CrowdActor> &actors,bool zUp,double units,double padding)
{
    for(const auto &actor:actors)
        for(const auto feet:{actor.state.ground.position,actor.start,actor.destination})
            if(hitsActor(b,feet,actor.settings,zUp,units,padding))return false;
    return true;
}
bool flatFootprint(const ecm::GroundQuery &ground,const Bounds &b,bool zUp,double units,double cellSize)
{
    const double width=(b.hi.x-b.lo.x)*units,depth=(zUp?b.hi.y-b.lo.y:b.hi.z-b.lo.z)*units;
    const double foot=zUp?b.lo.z:b.lo.y;
    const auto nx=std::max(std::size_t(1),std::size_t(std::ceil(width/cellSize)));
    const auto ny=std::max(std::size_t(1),std::size_t(std::ceil(depth/cellSize)));
    for(std::size_t y=0;y<=ny;++y)for(std::size_t x=0;x<=nx;++x)
    {
        ecm::Vec3 p{b.lo.x+width*double(x)/(nx*units),foot,foot};
        (zUp?p.y:p.z)=(zUp?b.lo.y:b.lo.z)+depth*double(y)/(ny*units);
        ecm::GroundLocation floor;
        if(!ground.locate(p,floor)||std::abs((zUp?floor.position.z:floor.position.y)-foot)*units>1e-5)return false;
    }
    return true;
}
ecm::Obstacle box(uint64_t id,ecm::Vec3 feet,ecm::Vec3 size,bool zUp,double units)
{
    const ecm::Vec3 lo{-size.x/(2*units),zUp?-size.y/(2*units):0,zUp?0:-size.z/(2*units)};
    const ecm::Vec3 hi{size.x/(2*units),zUp?size.y/(2*units):size.y/units,zUp?size.z/units:size.z/(2*units)};
    ecm::Obstacle result;result.id=id;
    result.mesh.vertices={{lo.x,lo.y,lo.z},{hi.x,lo.y,lo.z},{hi.x,hi.y,lo.z},{lo.x,hi.y,lo.z},
                          {lo.x,lo.y,hi.z},{hi.x,lo.y,hi.z},{hi.x,hi.y,hi.z},{lo.x,hi.y,hi.z}};
    result.mesh.indices={0,2,1,0,3,2,4,5,6,4,6,7,0,1,5,0,5,4,3,7,6,3,6,2,0,4,7,0,7,3,1,2,6,1,6,5};
    result.transform[12]=feet.x;result.transform[13]=feet.y;result.transform[14]=feet.z;
    return result;
}
}

std::vector<ecm::Obstacle> placeRandomBoxObstacles(const ecm::Map &map,const std::vector<CrowdActor> &actors,
    const std::vector<ecm::Obstacle> &existing,std::size_t count,uint64_t seed)
{
    if(count>1000)throw std::invalid_argument("Obstacle count must be at most 1000.");
    std::vector<ecm::Obstacle> result;
    if(!count)return result;
    ecm::GroundQuery ground(map);
    if(!std::isfinite(map.stats.cellSize)||map.stats.cellSize<=0)
        throw std::invalid_argument("Obstacle placement needs a positive prepared cell size.");
    const bool zUp=map.settings.up==ecm::UpAxis::Z;
    const double units=map.settings.metersPerUnit;
    // Contours can conservatively expand an occupied cell while simplifying its outline.
    const double padding=.1+3*map.stats.cellSize;
    std::vector<Bounds> occupied;
    std::set<uint64_t> ids;
    uint64_t nextId=1;
    for(const auto &obstacle:existing)
    {
        if(!ids.insert(obstacle.id).second)throw std::invalid_argument("Obstacle IDs must be unique.");
        if(obstacle.id==std::numeric_limits<uint64_t>::max())throw std::invalid_argument("No obstacle IDs remain.");
        nextId=std::max(nextId,obstacle.id+1);occupied.push_back(bounds(obstacle));
    }
    if(count>std::numeric_limits<uint64_t>::max()-nextId)throw std::invalid_argument("No obstacle IDs remain.");
    std::mt19937_64 random(seed);std::uniform_real_distribution<double> length(.5,1.5);
    for(std::size_t attempt=0;attempt<count*80+128&&result.size()<count;++attempt)
    {
        const ecm::Vec3 size{length(random),length(random),length(random)};
        if((zUp?size.z:size.y)>map.settings.actorHeight)continue;
        const double width=size.x,depth=zUp?size.y:size.z;
        const double radius=.5*std::hypot(width,depth)+map.stats.cellSize;
        ecm::GroundLocation location;
        if(!ground.randomPoint(random,radius,location,8))continue;
        auto candidate=box(nextId,location.position,size,zUp,units);
        const auto extent=bounds(candidate);
        bool clear=true;
        for(const auto &other:occupied)if(extent.overlaps(other,.1/units)){clear=false;break;}
        clear=clear&&clearOfActors(extent,actors,zUp,units,padding);
        if(!clear)continue;
        // Sample every footprint cell, rather than just the corners, so a box cannot
        // straddle stair treads or conceal a raised floor cell under its interior.
        if(!flatFootprint(ground,extent,zUp,units,map.stats.cellSize))continue;
        occupied.push_back(extent);result.push_back(std::move(candidate));++nextId;
    }
    return result;
}

struct BoxObstacleMotion::Impl
{
    ecm::GroundQuery ground;
    bool zUp;
    double units,cellSize;
    std::mt19937_64 random;
    std::size_t cursor=0;
    Impl(const ecm::Map &map,uint64_t seed):ground(map),zUp(map.settings.up==ecm::UpAxis::Z),
        units(map.settings.metersPerUnit),cellSize(map.stats.cellSize),random(seed)
    {
        if(!std::isfinite(cellSize)||cellSize<=0)throw std::invalid_argument("Obstacle motion needs a positive prepared cell size.");
    }
};
BoxObstacleMotion::BoxObstacleMotion(const ecm::Map &map,uint64_t seed):impl_(std::make_unique<Impl>(map,seed)){}
BoxObstacleMotion::~BoxObstacleMotion()=default;
ObstacleMotionBatch BoxObstacleMotion::propose(const std::vector<CrowdActor> &actors,
    const std::vector<ecm::Obstacle> &existing,std::size_t count,double maxDistance)
{
    if(count>1000||!std::isfinite(maxDistance)||maxDistance<=0||maxDistance>10)
        throw std::invalid_argument("Obstacle motion needs count <= 1000 and distance in (0,10] meters.");
    ObstacleMotionBatch result{existing,0};
    if(existing.empty()||!count)return result;
    auto &m=*impl_;
    std::set<uint64_t> ids;std::vector<Bounds> occupied;
    for(const auto &obstacle:existing)
    {
        if(!ids.insert(obstacle.id).second)throw std::invalid_argument("Obstacle IDs must be unique.");
        occupied.push_back(bounds(obstacle));
    }
    std::uniform_real_distribution<double> offset(-maxDistance,maxDistance);
    const auto visits=std::min(count,existing.size());
    for(std::size_t visit=0;visit<visits;++visit)
    {
        const auto index=m.cursor%existing.size();m.cursor=(index+1)%existing.size();
        const auto &old=occupied[index];
        const double width=(old.hi.x-old.lo.x)*m.units;
        const double depth=(m.zUp?old.hi.y-old.lo.y:old.hi.z-old.lo.z)*m.units;
        ecm::Vec3 feet{(old.lo.x+old.hi.x)/2,m.zUp?(old.lo.y+old.hi.y)/2:old.lo.y,
                      m.zUp?old.lo.z:(old.lo.z+old.hi.z)/2};
        ecm::GroundLocation origin;
        if(!m.ground.locate(feet,origin)||std::abs((m.zUp?origin.position.z-feet.z:origin.position.y-feet.y))*m.units>1e-5)continue;
        for(int attempt=0;attempt<24;++attempt)
        {
            const double u=offset(m.random),v=offset(m.random),distance=std::hypot(u,v);
            if(distance>maxDistance||distance<std::min(.15,maxDistance*.25))continue;
            auto target=feet;target.x+=u/m.units;(m.zUp?target.y:target.z)+=v/m.units;
            ecm::GroundLocation grounded;
            if(!m.ground.move(origin,target,grounded,.5*std::hypot(width,depth)+m.cellSize)||
               std::abs((m.zUp?grounded.position.z-feet.z:grounded.position.y-feet.y))*m.units>1e-5)continue;
            auto candidate=existing[index];
            candidate.transform[12]+=u/m.units;candidate.transform[m.zUp?13:14]+=v/m.units;
            const auto extent=bounds(candidate);
            bool clear=clearOfActors(extent,actors,m.zUp,m.units,.1+3*m.cellSize);
            for(std::size_t j=0;j<occupied.size()&&clear;++j)
                if(j!=index&&extent.overlaps(occupied[j],.1/m.units))clear=false;
            if(!clear||!flatFootprint(m.ground,extent,m.zUp,m.units,m.cellSize))continue;
            result.obstacles[index]=std::move(candidate);occupied[index]=extent;++result.moved;break;
        }
    }
    return result;
}
} // namespace crowdsim
