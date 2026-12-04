#include <crowdsim/ObstaclePlacement.h>
#include <algorithm>
#include <cmath>
#include <chrono>
#include <cstdio>
#include <stdexcept>

namespace
{
void expect(bool value,const char *message){if(!value)throw std::runtime_error(message);}
struct Bounds
{
    ecm::Vec3 lo{INFINITY,INFINITY,INFINITY},hi{-INFINITY,-INFINITY,-INFINITY};
};
Bounds bounds(const ecm::Obstacle &box)
{
    Bounds result;
    for(const auto p:box.mesh.vertices)
    {
        const ecm::Vec3 q{p.x+box.transform[12],p.y+box.transform[13],p.z+box.transform[14]};
        result.lo={std::min(result.lo.x,q.x),std::min(result.lo.y,q.y),std::min(result.lo.z,q.z)};
        result.hi={std::max(result.hi.x,q.x),std::max(result.hi.y,q.y),std::max(result.hi.z,q.z)};
    }
    return result;
}
ecm::Map floor(bool zUp,double units,double width=40,double depth=30,bool slope=false)
{
    const auto point=[&](double x,double y,double h){return zUp?ecm::Vec3{x/units,y/units,h/units}:
        ecm::Vec3{x/units,h/units,y/units};};
    ecm::TriangleMesh mesh{{point(0,0,0),point(width,0,slope?2:0),point(width,depth,slope?2:0),point(0,depth,0)},
                           {0,1,2,0,2,3}};
    ecm::BuildSettings settings;settings.up=zUp?ecm::UpAxis::Z:ecm::UpAxis::Y;
    settings.metersPerUnit=units;settings.cellSize=.1;settings.minIslandArea=0;
    return ecm::build(mesh,settings);
}
void separated(const std::vector<ecm::Obstacle> &boxes,double units)
{
    for(std::size_t i=0;i<boxes.size();++i)
    {
        const auto a=bounds(boxes[i]);
        const ecm::Vec3 size{(a.hi.x-a.lo.x)*units,(a.hi.y-a.lo.y)*units,(a.hi.z-a.lo.z)*units};
        for(const auto edge:{size.x,size.y,size.z})expect(edge>=.5-1e-9&&edge<=1.5+1e-9,"Every axis length is within 0.5-1.5 meters.");
        for(std::size_t j=0;j<i;++j)
        {
            const auto b=bounds(boxes[j]);
            expect(boxes[i].id!=boxes[j].id,"Repeated batches retain unique IDs.");
            expect(a.lo.x>=b.hi.x||b.lo.x>=a.hi.x||a.lo.y>=b.hi.y||b.lo.y>=a.hi.y||a.lo.z>=b.hi.z||b.lo.z>=a.hi.z,
                "Boxes never intersect other boxes.");
        }
        // Every triangle winds outward, so the renderer and collision geometry agree.
        const ecm::Vec3 center{(a.lo.x+a.hi.x)/2,(a.lo.y+a.hi.y)/2,(a.lo.z+a.hi.z)/2};
        for(std::size_t t=0;t<boxes[i].mesh.indices.size();t+=3)
        {
            const auto p=boxes[i].mesh.vertices[boxes[i].mesh.indices[t]],q=boxes[i].mesh.vertices[boxes[i].mesh.indices[t+1]],
                       r=boxes[i].mesh.vertices[boxes[i].mesh.indices[t+2]];
            const ecm::Vec3 u{q.x-p.x,q.y-p.y,q.z-p.z},v{r.x-p.x,r.y-p.y,r.z-p.z};
            const ecm::Vec3 n{u.y*v.z-u.z*v.y,u.z*v.x-u.x*v.z,u.x*v.y-u.y*v.x};
            expect(n.x*(p.x+boxes[i].transform[12]-center.x)+n.y*(p.y+boxes[i].transform[13]-center.y)+
                   n.z*(p.z+boxes[i].transform[14]-center.z)>0,"Box mesh triangles face outward.");
        }
    }
}
void placement(bool zUp,double units)
{
    auto map=std::make_shared<const ecm::Map>(floor(zUp,units));
    const auto point=[&](double x,double y){return zUp?ecm::Vec3{x/units,y/units,0}:ecm::Vec3{x/units,0,y/units};};
    crowdsim::Crowd crowd;
    for(int i=0;i<8;++i)crowd.add(map,point(3+4*i,3),point(3+4*i,26));
    const auto first=crowdsim::placeRandomBoxObstacles(*map,crowd.actors(),{},35,42);
    expect(first.size()==35,"An open scene places the requested number of boxes.");
    const auto repeat=crowdsim::placeRandomBoxObstacles(*map,crowd.actors(),{},35,42);
    expect(repeat.size()==first.size(),"Seeded placement is reproducible.");
    for(std::size_t i=0;i<first.size();++i)
        expect(first[i].transform==repeat[i].transform&&first[i].mesh.vertices[0].x==repeat[i].mesh.vertices[0].x,
            "A seed reproduces box positions and sizes.");
    auto combined=first;
    auto updated=ecm::updateObstacles(*map,combined);
    const auto second=crowdsim::placeRandomBoxObstacles(updated,crowd.actors(),combined,35,84);
    expect(second.size()==35,"Another batch adds boxes around existing obstacles.");
    combined.insert(combined.end(),second.begin(),second.end());
    separated(combined,units);
    for(const auto &box:combined)
    {
        const auto b=bounds(box);
        expect(std::abs(zUp?b.lo.z:b.lo.y)<1e-7,"Box bases sit on the floor in either up-axis convention.");
        for(const auto &actor:crowd.actors())for(const auto p:{actor.state.ground.position,actor.start,actor.destination})
        {
            const double x=p.x-std::clamp(p.x,b.lo.x,b.hi.x);
            const double y=zUp?p.y-std::clamp(p.y,b.lo.y,b.hi.y):p.z-std::clamp(p.z,b.lo.z,b.hi.z);
            expect(std::hypot(x,y)*units>=actor.settings.radius+.1,"Actors, reset positions and goals retain body clearance.");
        }
    }
    // Also validates the conservative raster/contour clearance, beyond geometric bounds.
    crowd.setObstacles(combined);
}
void crampedAndSloped()
{
    auto small=floor(true,1,4,4);
    crowdsim::CrowdActor actor;actor.settings.radius=10;actor.settings.height=20;
    actor.state.ground.position=actor.start=actor.destination={2,2,0};
    expect(crowdsim::placeRandomBoxObstacles(small,{actor},{},3,42).empty(),"A crowded scene returns fewer boxes without intersecting actors.");
    auto narrow=floor(true,1,.4,10);
    expect(crowdsim::placeRandomBoxObstacles(narrow,{},{},3,42).empty(),"Boxes do not overhang narrow walkable strips.");
    auto slope=floor(true,1,20,10,true);
    expect(crowdsim::placeRandomBoxObstacles(slope,{},{},3,42).empty(),"Boxes cannot sink into sloped floor.");
    expect(crowdsim::placeRandomBoxObstacles(small,{},{},0,42).empty(),"Zero count is a no-op.");
}
void motion(bool zUp,double units)
{
    const auto base=floor(zUp,units);
    auto boxes=crowdsim::placeRandomBoxObstacles(base,{},{},8,42);
    crowdsim::BoxObstacleMotion motion(base,19),repeat(base,19);
    auto replay=boxes;
    for(std::size_t update=0;update<24;++update)
    {
        const auto next=motion.propose({},boxes,1),same=repeat.propose({},replay,1);
        expect(next.moved<=1&&next.obstacles.size()==boxes.size(),"Each update moves at most the configured number of existing boxes.");
        expect(next.moved==same.moved,"Motion is reproducible for the same seed and scene.");
        for(std::size_t i=0;i<boxes.size();++i)
        {
            expect(next.obstacles[i].id==boxes[i].id&&next.obstacles[i].mesh.indices==boxes[i].mesh.indices&&
                   next.obstacles[i].mesh.vertices.size()==boxes[i].mesh.vertices.size(),"Motion preserves IDs and geometry.");
            const auto &a=next.obstacles[i].transform,&b=boxes[i].transform;
            expect(a==same.obstacles[i].transform,"Replayed motion retains the same transforms.");
            if(i!=update%boxes.size())expect(a==b,"Round-robin scheduling leaves every unselected box untouched.");
            const double du=(a[12]-b[12])*units,dv=(a[zUp?13:14]-b[zUp?13:14])*units;
            expect(std::hypot(du,dv)<=1.0+1e-9,"Local relocation respects its maximum distance in meters.");
            expect(a[zUp?14:13]==b[zUp?14:13],"A relocation never switches floor height.");
        }
        boxes=next.obstacles;replay=same.obstacles;separated(boxes,units);
    }
    crowdsim::CrowdActor blocker;blocker.settings.radius=100;blocker.settings.height=200;
    blocker.start=blocker.destination=blocker.state.ground.position={0,0,0};
    const auto blocked=motion.propose({blocker},boxes,1);
    expect(blocked.moved==0,"A box without a safe new position stays put.");
    const auto after=motion.propose({},boxes,1);
    expect(after.obstacles[0].transform==boxes[0].transform,"An unmovable box does not starve the next one.");
    expect(motion.propose({},boxes,0).moved==0&&motion.propose({},{},1).obstacles.empty(),"Zero count and empty scenes are safe no-ops.");
    bool rejected=false;try{motion.propose({},boxes,1,0);}catch(const std::invalid_argument &){rejected=true;}
    expect(rejected,"Invalid movement distance is rejected.");
}
void movingCrowd()
{
    auto base=std::make_shared<const ecm::Map>(floor(true,1));
    crowdsim::Crowd crowd;
    for(int i=0;i<8;++i)crowd.add(base,{3.0+4*i,3,0},{3.0+4*i,26,0});
    auto boxes=crowdsim::placeRandomBoxObstacles(*base,crowd.actors(),{},20,42);
    crowd.setObstacles(boxes);
    crowdsim::BoxObstacleMotion motion(*base,19);
    double maximum=0,total=0;std::size_t moved=0;
    for(int update=0;update<20;++update)
    {
        const auto started=std::chrono::steady_clock::now();
        auto next=motion.propose(crowd.actors(),boxes,1);
        if(next.moved){crowd.setObstacles(next.obstacles);boxes=std::move(next.obstacles);}
        moved+=next.moved;
        const auto ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count();
        total+=ms;maximum=std::max(maximum,ms);
        for(int tick=0;tick<10;++tick)
        {
            crowd.singleStep();
            expect(crowd.stats().pathsThisStep<=2,"Moving obstacles preserve the planning budget.");
            for(const auto &obstacle:boxes)
            {
                const auto b=bounds(obstacle);
                for(const auto &actor:crowd.actors())
                {
                    const auto p=actor.state.ground.position;
                    const double u=p.x-std::clamp(p.x,b.lo.x,b.hi.x),v=p.y-std::clamp(p.y,b.lo.y,b.hi.y);
                    expect(std::hypot(u,v)>=actor.settings.radius-1e-6,"Actors remain clear of relocated boxes on every tick.");
                }
            }
        }
    }
    expect(moved>0,"The stress scenario successfully moves obstacles while actors advance.");
    bool walked=false;for(const auto &actor:crowd.actors())walked|=actor.state.distance>1;
    expect(walked,"Obstacle updates do not stop the crowd from making progress.");
    std::printf("Synthetic obstacle stress: %zu moves; update mean %.2f ms, max %.2f ms (placement + crowd map update).\n",moved,total/20,maximum);
}
}
int main()
{
    try{for(const bool zUp:{false,true})for(const double units:{1.0,.01}){placement(zUp,units);motion(zUp,units);}
        crampedAndSloped();movingCrowd();std::puts("Obstacle placement/motion tests passed.");return 0;}
    catch(const std::exception &e){std::fprintf(stderr,"Obstacle placement tests failed: %s\n",e.what());return 1;}
}
