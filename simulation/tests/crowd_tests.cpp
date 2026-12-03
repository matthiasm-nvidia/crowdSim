#include <crowdsim/Crowd.h>
#include "LocalAvoidance.h"
#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace
{
void expect(bool value,const char *message){if(!value)throw std::runtime_error(message);}
struct Scene
{
    ecm::TriangleMesh mesh;
    void quad(ecm::Vec3 a,ecm::Vec3 b,ecm::Vec3 c,ecm::Vec3 d)
    {
        const auto n=uint32_t(mesh.vertices.size());mesh.vertices.insert(mesh.vertices.end(),{a,b,c,d});
        mesh.indices.insert(mesh.indices.end(),{n,n+1,n+2,n,n+2,n+3});
    }
    void floor(double x0,double y0,double x1,double y1,double h)
    {quad({x0,y0,h},{x1,y0,h},{x1,y1,h},{x0,y1,h});}
};
ecm::BuildSettings config(){ecm::BuildSettings s;s.up=ecm::UpAxis::Z;s.cellSize=.1;s.minIslandArea=0;return s;}
bool arrived(const crowdsim::Crowd &world)
{
    for(const auto &a:world.actors())if(a.state.status!=crowdsim::ActorStatus::Arrived)return false;
    return true;
}
void separated(const crowdsim::Crowd &world)
{
    const auto &actors=world.actors();
    for(std::size_t i=0;i<actors.size();++i)for(std::size_t j=i+1;j<actors.size();++j)
    {
        const auto &a=actors[i],&b=actors[j];auto p=a.state.ground.position,q=b.state.ground.position;
        if(std::abs(p.z-q.z)<.5)
            expect(std::hypot(p.x-q.x,p.y-q.y)>=a.settings.radius+b.settings.radius-1e-6,"Actors never overlap.");
    }
}
void opposing()
{
    Scene s;s.floor(0,0,20,6,0);
    auto map=std::make_shared<const ecm::Map>(ecm::build(s.mesh,config()));
    crowdsim::Crowd world;
    const auto first=world.add(map,{2,3,0},{18,3,0});
    world.add(map,{18,3,0},{2,3,0});
    world.setPaused(false);
    for(int tick=0;tick<6000&&!arrived(world);++tick){world.advance(world.fixedStep);separated(world);}
    for(const auto &a:world.actors())std::printf("opposing actor %llu status %d position %.3f %.3f replans %zu\n",a.id,int(a.state.status),a.state.ground.position.x,a.state.ground.position.y,a.replans);
    expect(arrived(world),"Opposing actors pass and arrive.");
    world.reset();expect(world.paused()&&world.find(first)->state.distance==0,"Reset restores all actors and pauses.");
    expect(world.setDestination(first,{16,2,0}),"Selected actor can receive a new destination.");
    expect(world.remove(first)&&!world.find(first),"Stable IDs survive removal.");
    bool overlapRejected=false;try{world.add(map,{18,3,0},{4,3,0});}catch(const std::invalid_argument &){overlapRejected=true;}
    expect(overlapRejected,"Overlapping spawn is rejected.");
}
void priorityAndSweeps()
{
    using namespace crowdsim::detail;
    V2 low{2,0},high{0,2};
    expect(resolveConflict({1,-1},low,high,.61,true),"Crossing proposals are resolved.");
    expect(low.x==2&&length(high)==0,"Lower ID keeps its move when a higher ID can safely yield.");
    expect(sweptDistance({1,-1},high-low)>=.61,"Priority never bypasses swept clearance.");
    low={2,0};high={-2,0};
    resolveConflict({2,0},low,high,.61,true);
    expect(length(low)==0&&length(high)==0,"Head-on conflicts stop both when priority alone cannot make movement safe.");
    V2 first{2,0},second{0,2};
    resolveConflict({1,-1},first,second,.61,false);
    expect(length(first)==0&&second.y==2,"Priority follows IDs rather than storage order.");
}
void positionalYielding()
{
    Scene s;s.floor(0,0,10,10,0);s.floor(0,0,10,10,3);
    auto map=std::make_shared<const ecm::Map>(ecm::build(s.mesh,config()));
    crowdsim::Crowd crowd;
    crowd.add(map,{5,5,0},{5,5,3});crowd.add(map,{5.64,5,0},{5.64,5,3});
    crowd.singleStep();
    const double low=5-crowd.actors()[0].state.ground.position.x,high=crowd.actors()[1].state.ground.position.x-5.64;
    expect(low>0&&std::abs(high-9*low)<1e-6,"Positional separation gives the lower ID 10 percent and the higher ID 90 percent of the correction.");
    separated(crowd);

    crowdsim::Crowd wall;
    wall.add(map,{9.05,5,0},{9.05,5,3});wall.add(map,{9.69,5,0},{9.69,5,3});
    wall.singleStep();
    expect(wall.actors()[0].state.ground.position.x<9.02&&std::abs(wall.actors()[1].state.ground.position.x-9.69)<1e-6,
           "The priority actor yields when the other actor has no room against a wall.");
    ecm::GroundQuery ground(*map);
    for(const auto &a:wall.actors())
    {ecm::GroundLocation checked;expect(ground.move(a.state.ground,a.state.ground.position,checked,a.settings.radius),"Position corrections preserve wall clearance.");}
}
void rightHandPassing()
{
    using crowdsim::detail::rightOf;
    expect(rightOf({1,0},true).y<0&&rightOf({1,0},false).y>0,"Right-hand directions respect world-up handedness.");
    for(bool yUp:{false,true})
    {
        Scene s;s.floor(0,0,20,6,0);auto settings=config();
        if(yUp){settings.up=ecm::UpAxis::Y;for(auto &p:s.mesh.vertices)p={p.x,p.z,p.y};}
        auto map=std::make_shared<const ecm::Map>(ecm::build(s.mesh,settings));
        const auto world=[yUp](ecm::Vec3 p){return yUp?ecm::Vec3{p.x,p.z,p.y}:p;};
        crowdsim::Crowd crowd;
        crowd.add(map,world({2,3,0}),world({18,3,0}));crowd.add(map,world({18,3,0}),world({2,3,0}));
        bool passedRight=false;
        for(int tick=0;tick<2000&&!arrived(crowd);++tick)
        {
            crowd.singleStep();
            const auto a=crowd.actors()[0].state.ground.position,b=crowd.actors()[1].state.ground.position;
            if(std::abs(a.x-b.x)<.5)
                passedRight|=yUp?(a.z>3&&b.z<3):(a.y<3&&b.y>3);
            expect(std::hypot(a.x-b.x,yUp?a.z-b.z:a.y-b.y)>=.6-1e-6,"Right-hand passing retains actor separation in both up-axis conventions.");
        }
        expect(arrived(crowd)&&passedRight,"Opposing actors pass on their own right in both up-axis conventions.");
    }
}
void visibleGoalConnections()
{
    Scene s;s.floor(0,0,10,10,0);s.quad({5,0,0},{5,8,0},{5,8,3},{5,0,3});
    auto map=std::make_shared<const ecm::Map>(ecm::build(s.mesh,config()));
    ecm::GroundQuery ground(*map);
    crowdsim::Crowd crowd;
    crowd.add(map,{4,4,0},{6,4,0});
    double maxY=0;
    for(int tick=0;tick<3000&&!arrived(crowd);++tick)
    {
        const auto before=crowd.actors()[0].state.ground;
        crowd.singleStep();
        const auto &a=crowd.actors()[0];
        maxY=std::max(maxY,a.state.ground.position.y);
        ecm::GroundLocation checked;
        expect(ground.move(before,a.state.ground.position,checked,a.settings.radius),"Direct goal finishing validates the entire movement against walls.");
    }
    expect(arrived(crowd)&&maxY>8.25,"A nearby goal across a wall still uses the route around the wall.");
}
void floorsAndPermissions()
{
    Scene s;s.floor(0,0,20,6,0);s.floor(0,0,20,6,3);
    Scene area;area.floor(9,0,11,6,3);
    const auto prepared=ecm::prepare(s.mesh,config(),{{1,area.mesh}});
    auto map=std::make_shared<const ecm::Map>(ecm::build(prepared,{1}));
    auto restricted=std::make_shared<const ecm::Map>(ecm::build(prepared,{-1}));
    crowdsim::Crowd world;
    world.add(restricted,{2,3,0},{18,3,0});world.add(map,{18,3,3},{2,3,3});
    for(int tick=0;tick<1600&&!arrived(world);++tick)
    {
        world.singleStep();
        for(const auto &a:world.actors())expect(a.neighbors==0,"Stacked floors do not interact.");
    }
    expect(arrived(world),"Actors on stacked floors arrive independently with different maps.");
    ecm::GroundQuery q(*restricted);ecm::GroundLocation a,b,out;
    expect(q.locate({2,3,0},a)&&q.locate({2,3,3},b)&&!q.sameFloor(a,b),"Physical surface test distinguishes floors.");
    expect(!q.move(a,{.1,3,0},out,.3),"Radius-aware steering rejects a wall clearance violation.");
}
void waitingAndBudget()
{
    Scene s;s.floor(0,0,20,1,0);
    auto map=std::make_shared<const ecm::Map>(ecm::build(s.mesh,config()));
    crowdsim::Crowd world;
    const auto blocker=world.add(map,{10,.5,0},{10,.5,0});
    const auto walker=world.add(map,{2,.5,0},{18,.5,0});
    for(int tick=0;tick<480;++tick){world.singleStep();separated(world);}
    expect(world.find(walker)->state.status!=crowdsim::ActorStatus::Arrived,"Occupied bottleneck makes actors wait.");
    world.remove(blocker);
    for(int tick=0;tick<2000&&!arrived(world);++tick)world.singleStep();
    expect(arrived(world),"Waiting actor resumes after blocker is removed.");

    Scene disconnected;disconnected.floor(0,0,20,2,0);disconnected.floor(0,0,20,2,3);
    auto disconnectedMap=std::make_shared<const ecm::Map>(ecm::build(disconnected.mesh,config()));
    crowdsim::Crowd retries;
    const auto blocked=retries.add(disconnectedMap,{2,1,0},{18,1,3});
    for(int tick=0;tick<420;++tick)retries.singleStep();
    expect(retries.find(blocked)->replans>1&&retries.find(blocked)->state.status==crowdsim::ActorStatus::Blocked,
           "Unreachable routes retry on a bounded cooldown.");

    Scene room;room.floor(0,0,100,10,0);
    auto open=std::make_shared<const ecm::Map>(ecm::build(room.mesh,config()));
    crowdsim::Crowd many;
    for(int i=0;i<10;++i)many.add(open,{2.+i*8,2,0},{2.+i*8,8,0});
    many.singleStep();expect(many.stats().pathsThisStep==2,"Path work is limited to two requests per tick.");
    expect(many.stats().neighborChecks<45,"Spatial grid avoids all-pairs checks for separated actors.");
    for(int tick=0;tick<4;++tick)
    {
        // Repeated requests from the first actors must not keep everyone else queued.
        for(std::size_t i=0;i<2;++i)
            expect(many.setDestination(many.actors()[i].id,many.actors()[i].destination),"Existing actors can requeue routes.");
        many.singleStep();
        expect(many.stats().pathsThisStep<=2,"Retries respect the route budget.");
    }
    for(std::size_t i=2;i<many.actors().size();++i)
        expect(many.actors()[i].replans>0,"Repeated early requests cannot starve later actors.");
    many.singleStep();
    for(const auto &a:many.actors())expect(!a.routePending,"Queued actors eventually receive routes.");
}
void avoidanceClearanceBudget()
{
    int queries=0;
    const auto velocity=crowdsim::detail::avoid({1,0},{1,0},.3,2,1.0/60,{},
        [&](crowdsim::detail::V2){++queries;return true;},true);
    expect(velocity.x==1&&velocity.y==0,"Unobstructed avoidance preserves the desired velocity.");
    expect(queries==1,"Steering avoids clearance queries for candidates that cannot improve its choice.");
    const auto blocked=crowdsim::detail::avoid({1,0},{1,0},.3,2,1.0/60,{},
        [](crowdsim::detail::V2 v){return v.x<.99;},true);
    expect(blocked.x<.99,"A better-scoring invalid candidate cannot suppress a valid alternative.");
}
void randomGoalRetryCooldown()
{
    Scene s;s.floor(0,0,10,10,0);
    for(int i=0;i<10;++i)s.floor(30+i*4,0,32+i*4,2,0);
    auto map=std::make_shared<const ecm::Map>(ecm::build(s.mesh,config()));
    crowdsim::Crowd crowd;
    crowd.setProfiling(true);
    expect(crowd.addRandom(map,20,{},42)==20,"Random spawning places actors only where an open goal is reachable.");
    for(const auto &a:crowd.actors())
        expect(a.start.x<30&&a.destination.x<30,"Random starts and goals share one connected region, never a small island.");
    // Explicit unreachable destinations still exercise the retry cooldown.
    for(int i=0;i<3;++i)crowd.add(map,{31+i*4.,1,0},{5,5,0});
    int isolated=0;for(const auto &a:crowd.actors())isolated+=a.start.x>=30;
    expect(isolated==3,"The retry regression includes starts with no reachable goal.");
    for(int tick=0;tick<120;++tick)
    {
        crowd.singleStep();
        expect(crowd.stats().pathsThisStep<=2,"Random-goal retries respect the shared query budget.");
    }
    for(const auto &a:crowd.actors())if(a.start.x>=30)
        expect(a.replans==1&&!a.routePending&&a.state.status==crowdsim::ActorStatus::Blocked,
               "Failed random routes wait for the cooldown instead of immediately rejoining the queue.");
    for(int tick=0;tick<120;++tick)crowd.singleStep();
    for(const auto &a:crowd.actors())if(a.start.x>=30)
        expect(a.replans==2,"Random goals remain eligible for a later retry.");
    expect(crowd.timings().pathFailures<=6,"Only the three deliberately unreachable actors fail route queries.");
}
void arrivedActorsYield()
{
    for(bool yUp:{false,true})
    {
        Scene s;s.floor(0,0,20,10,0);auto settings=config();
        if(yUp){settings.up=ecm::UpAxis::Y;settings.metersPerUnit=.01;for(auto &p:s.mesh.vertices)p={p.x*100,p.z*100,p.y*100};}
        auto map=std::make_shared<const ecm::Map>(ecm::build(s.mesh,settings));
        const auto world=[yUp](ecm::Vec3 p){return yUp?ecm::Vec3{p.x*100,p.z*100,p.y*100}:p;};
        const auto meters=[yUp](ecm::Vec3 p){return yUp?ecm::Vec3{p.x*.01,p.z*.01,p.y*.01}:p;};
        crowdsim::Crowd crowd;
        const auto resting=crowd.add(map,world({10,5,0}),world({10,5,0}));
        crowd.singleStep();expect(crowd.find(resting)->state.status==crowdsim::ActorStatus::Arrived,"Resting actor starts at its goal.");
        const auto passing=crowd.add(map,world({2,5,0}),world({18,5,0}));
        ecm::GroundQuery ground(*map);
        bool yielded=false,blue=false;
        for(int tick=0;tick<2400&&!arrived(crowd);++tick)
        {
            std::vector<ecm::GroundLocation> old;
            for(const auto &a:crowd.actors())old.push_back(a.state.ground);
            crowd.singleStep();
            const auto &parked=*crowd.find(resting);
            const auto p=meters(parked.state.ground.position);
            const double distance=std::hypot(p.x-10,p.y-5);
            yielded|=distance>.15;
            blue|=distance>crowdsim::Crowd::arrivalTolerance&&parked.state.status!=crowdsim::ActorStatus::Arrived;
            expect(meters(parked.destination).x==10&&meters(parked.destination).y==5,"Yielding keeps the original goal.");
            if(parked.state.status==crowdsim::ActorStatus::Arrived)
                expect(distance<=crowdsim::Crowd::arrivalTolerance+1e-6,"Displaced actors are green only within arrival tolerance.");
            for(std::size_t i=0;i<crowd.actors().size();++i)
            {ecm::GroundLocation checked;expect(ground.move(old[i],crowd.actors()[i].state.ground.position,checked,.3),"Arrived actors yield only along valid radius-checked floor movement.");}
            const auto q=meters(crowd.find(passing)->state.ground.position);
            expect(std::hypot(p.x-q.x,p.y-q.y)>=.6-1e-6,"Yielding actors do not overlap passing traffic.");
        }
        const auto p=meters(crowd.find(resting)->state.ground.position);
        std::printf("arrived yield Y=%d yielded=%d all_done=%d parked=(%.3f,%.3f)\n",yUp,yielded,arrived(crowd),p.x,p.y);
        expect(yielded&&blue&&arrived(crowd),"Arrived actors step aside for traffic, then return and become arrived again.");
        const auto before=crowd.find(resting)->state.ground.position;
        for(int i=0;i<120;++i)crowd.singleStep();
        const auto after=crowd.find(resting)->state.ground.position;
        expect(before.x==after.x&&before.y==after.y&&before.z==after.z,"An arrived actor stays quiet after traffic has passed.");
    }
    Scene s;s.floor(0,0,20,10,0);Scene area;area.floor(0,5.5,20,10,0);
    const auto prepared=ecm::prepare(s.mesh,config(),{{1,area.mesh}});
    auto allowed=std::make_shared<const ecm::Map>(ecm::build(prepared,{1}));
    auto restricted=std::make_shared<const ecm::Map>(ecm::build(prepared,{-1}));
    ecm::GroundQuery ground(*restricted);
    crowdsim::Crowd permission;
    const auto resting=permission.add(restricted,{10,5,0},{10,5,0});permission.singleStep();
    permission.add(allowed,{2,5,0},{18,5,0});
    for(int tick=0;tick<2400&&!arrived(permission);++tick)
    {
        permission.singleStep();const auto &a=*permission.find(resting);
        ecm::GroundLocation checked;
        expect(ground.move(a.state.ground,a.state.ground.position,checked,a.settings.radius),"Yielding respects the arrived actor's own forbidden areas.");
        separated(permission);
    }
    expect(arrived(permission),"An arrived actor can yield to the other side when its first side is forbidden.");

    crowdsim::Crowd quiet;
    quiet.add(allowed,{10,5,0},{10,5,0});quiet.add(allowed,{10.64,5,0},{10.64,5,0});
    for(int tick=0;tick<120;++tick)quiet.singleStep();
    expect(arrived(quiet)&&quiet.actors()[0].state.ground.position.x==10&&quiet.actors()[1].state.ground.position.x==10.64,
           "Two arrived actors do not keep pushing each other when no traffic needs to pass.");
}
void stairsAndUnits()
{
    for(bool yUp:{false,true})
    {
        Scene s;s.floor(0,0,18,10,0);s.floor(10,2,17,8,3);
        for(int i=0;i<12;++i)
        {
            const double x=4+i*.5,h=(i+1)*.25;
            s.floor(x,3,x+.5,7,h);s.quad({x,3,h-.25},{x,7,h-.25},{x,7,h},{x,3,h});
        }
        auto settings=config();
        if(yUp)
        {settings.up=ecm::UpAxis::Y;settings.metersPerUnit=.01;for(auto &p:s.mesh.vertices)p={p.x*100,p.z*100,p.y*100};}
        auto map=std::make_shared<const ecm::Map>(ecm::build(s.mesh,settings));
        const auto world=[yUp](ecm::Vec3 p){return yUp?ecm::Vec3{p.x*100,p.z*100,p.y*100}:p;};
        const auto meters=[yUp](ecm::Vec3 p){return yUp?ecm::Vec3{p.x*.01,p.z*.01,p.y*.01}:p;};
        crowdsim::Crowd crowd;
        crowdsim::ActorSettings small,large;small.radius=.2;large.radius=.35;
        crowd.add(map,world({2,4.8,0}),world({14,5.2,3}),small);
        crowd.add(map,world({14,5.2,3}),world({2,4.8,0}),large);
        bool met=false;
        for(int tick=0;tick<8000&&!arrived(crowd);++tick)
        {
            crowd.singleStep();
            const auto &a=crowd.actors()[0],&b=crowd.actors()[1];
            const auto p=meters(a.state.ground.position),q=meters(b.state.ground.position);
            met|=a.neighbors>0;
            expect(std::abs(p.z*4-std::round(p.z*4))<1e-5&&std::abs(q.z*4-std::round(q.z*4))<1e-5,"Crowd remains grounded on stair treads.");
            if(std::abs(p.z-q.z)<1.5)
                expect(std::hypot(p.x-q.x,p.y-q.y)>=a.settings.radius+b.settings.radius-1e-6,"Opposing actors on stairs remain separated.");
        }
        for(const auto &a:crowd.actors())std::printf("stairs Y=%d actor %llu status %d at %.3f %.3f %.3f\n",yUp,a.id,int(a.state.status),a.state.ground.position.x,a.state.ground.position.y,a.state.ground.position.z);
        expect(met,"Actors interact across stair chart seams.");
        expect(arrived(crowd),"Different-sized actors pass on stairs, including Y-up centimeter scenes.");
    }
}
void crossingAndWalls()
{
    Scene room;room.floor(0,0,20,20,0);
    auto map=std::make_shared<const ecm::Map>(ecm::build(room.mesh,config()));
    crowdsim::Crowd crowd;
    crowd.add(map,{2,10,0},{18,10,0});crowd.add(map,{18,10,0},{2,10,0});
    crowd.add(map,{10,2,0},{10,18,0});crowd.add(map,{10,18,0},{10,2,0});
    for(int tick=0;tick<8000&&!arrived(crowd);++tick){crowd.singleStep();separated(crowd);}
    expect(arrived(crowd),"Four crossing actors pass and arrive.");
    Scene wall;wall.floor(0,0,20,12,0);wall.quad({10,0,0},{10,9,0},{10,9,3},{10,0,3});
    auto obstacles=std::make_shared<const ecm::Map>(ecm::build(wall.mesh,config()));
    ecm::GroundQuery ground(*obstacles);
    crowdsim::Crowd corridor;
    crowdsim::ActorSettings fast;fast.speed=5;fast.acceleration=10;
    corridor.add(obstacles,{4,6,0},{16,6,0},fast);corridor.add(obstacles,{16,6,0},{4,6,0},fast);
    for(int tick=0;tick<8000&&!arrived(corridor);++tick)
    {
        corridor.singleStep();separated(corridor);
        for(const auto &a:corridor.actors())
        {ecm::GroundLocation checked;expect(ground.move(a.state.ground,a.state.ground.position,checked,a.settings.radius),"Avoidance preserves full wall clearance.");}
    }
    expect(arrived(corridor),"Fast actors pass around a wall without cutting through it.");
}
void randomBatches()
{
    Scene large;large.floor(0,0,100,100,0);
    auto settings=config();settings.cellSize=.5;
    auto map=std::make_shared<const ecm::Map>(ecm::build(large.mesh,settings));
    crowdsim::ActorSettings actor;
    crowdsim::Crowd thousand;
    expect(thousand.addRandom(map,1000,actor,42)==1000,"Large scenes support the full 1000-actor batch.");
    expect(thousand.actors().size()==1000,"Requested count is preserved.");
    ecm::GroundQuery ground(*map);
    for(const auto &a:thousand.actors())
    {
        ecm::GroundLocation goal,checked;
        expect(ground.move(a.state.ground,a.state.ground.position,checked,actor.radius),"Random starts have radius clearance.");
        expect(ground.locate(a.destination,goal)&&ground.move(goal,goal.position,checked,actor.radius),"Random goals have radius clearance.");
        expect(std::hypot(a.start.x-a.destination.x,a.start.y-a.destination.y)>=.6,"Random goals are distinct from starts.");
        expect(a.routePending,"Random placement defers pathfinding to the route queue.");
    }
    separated(thousand);
    for(std::size_t i=0;i<thousand.actors().size();++i)for(std::size_t j=i+1;j<thousand.actors().size();++j)
    {
        const auto a=thousand.actors()[i].destination,b=thousand.actors()[j].destination;
        expect(std::hypot(a.x-b.x,a.y-b.y)>=.6+2*crowdsim::Crowd::arrivalTolerance,
               "Random goals have enough separation for both actors to arrive without overlap.");
    }
    thousand.singleStep();expect(thousand.stats().pathsThisStep==2,"A 1000-actor batch retains the route budget.");
    bool rejected=false;
    try{thousand.addRandom(map,1001,actor,42);}catch(const std::invalid_argument &){rejected=true;}
    expect(rejected,"Counts above the GUI maximum are rejected by the spawner too.");

    Scene stacked;stacked.floor(0,0,12,12,0);stacked.floor(0,0,12,12,3);
    Scene area;area.floor(0,0,6,12,3);
    const auto prepared=ecm::prepare(stacked.mesh,config(),{{1,area.mesh}});
    auto restricted=std::make_shared<const ecm::Map>(ecm::build(prepared,{-1}));
    crowdsim::Crowd a,b;
    expect(a.addRandom(restricted,12,actor,123)==12&&b.addRandom(restricted,12,actor,123)==12,"Random batches can span permitted stacked floors.");
    bool lower=false,upper=false;
    for(std::size_t i=0;i<a.actors().size();++i)
    {
        const auto &x=a.actors()[i],&y=b.actors()[i];
        expect(x.start.x==y.start.x&&x.start.y==y.start.y&&x.start.z==y.start.z&&x.destination.x==y.destination.x,
               "Seeded spawning is reproducible.");
        lower|=x.start.z==0;upper|=x.start.z==3;
        expect(x.start.z<1||x.start.x>=6,"Forbidden upper-floor cells are excluded from spawning.");
    }
    expect(lower&&upper,"Random sampling includes both retained floors.");
    // Replacements now honor the retry cooldown instead of spinning every tick.
    for(int tick=0;tick<1800;++tick)
    {
        a.singleStep();bool assigned=true;
        for(const auto &x:a.actors())
            assigned&=!x.routePending&&x.state.status!=crowdsim::ActorStatus::Blocked&&x.state.ground.position.z==x.destination.z;
        if(assigned)break;
    }
    for(const auto &x:a.actors())
        expect(!x.routePending&&x.state.status!=crowdsim::ActorStatus::Blocked&&x.state.ground.position.z==x.destination.z,
               "Unreachable random goals are resampled through the bounded route queue.");

    Scene tiny;tiny.floor(0,0,4,4,0);
    auto small=std::make_shared<const ecm::Map>(ecm::build(tiny.mesh,config()));
    crowdsim::Crowd packed;
    const auto placed=packed.addRandom(small,100,actor,9);
    expect(placed>0&&placed<100,"Crowded scenes return a partial batch instead of overlapping or looping forever.");
    separated(packed);
}
void arrivalTolerance()
{
    for(bool yUp:{false,true})
    {
        Scene s;s.floor(0,0,12,12,0);s.floor(0,0,12,12,3);
        auto settings=config();
        if(yUp)
        {settings.up=ecm::UpAxis::Y;settings.metersPerUnit=.01;for(auto &p:s.mesh.vertices)p={p.x*100,p.z*100,p.y*100};}
        auto map=std::make_shared<const ecm::Map>(ecm::build(s.mesh,settings));
        const auto world=[yUp](ecm::Vec3 p){return yUp?ecm::Vec3{p.x*100,p.z*100,p.y*100}:p;};
        const auto start=world({2.05,3.05,0}),goal=world({2.14,3.05,0});
        ecm::GroundQuery ground(*map);ecm::GroundLocation a,b;
        expect(ground.locate(start,a)&&ground.locate(goal,b)&&a.surface!=b.surface,"Arrival test spans neighboring floor cells.");
        crowdsim::Crowd near;
        near.add(map,start,goal);near.singleStep();
        expect(near.actors()[0].state.status==crowdsim::ActorStatus::Arrived,"An actor within 10 cm arrives across floor-cell boundaries.");
        expect(near.actors()[0].state.speed==0&&near.actors()[0].state.distance==0,"An arrived actor stops without snapping to the goal.");

        crowdsim::Crowd far;
        far.add(map,world({4,3,0}),world({4.11,3,0}));far.singleStep();
        expect(far.actors()[0].state.status!=crowdsim::ActorStatus::Arrived,"An actor outside 10 cm must keep moving.");

        crowdsim::Crowd overhead;
        overhead.add(map,start,world({2.14,3.05,3}));overhead.singleStep();
        expect(overhead.actors()[0].state.status!=crowdsim::ActorStatus::Arrived,"A goal on the floor overhead cannot count as arrival.");
    }
}
void openRandomGoals()
{
    for(bool yUp:{false,true})
    {
        Scene s;s.floor(0,0,10,20,0);s.floor(10,9,20,11,0);s.floor(20,0,30,20,0);
        auto settings=config();
        if(yUp)
        {settings.up=ecm::UpAxis::Y;settings.metersPerUnit=.01;for(auto &p:s.mesh.vertices)p={p.x*100,p.z*100,p.y*100};}
        auto map=std::make_shared<const ecm::Map>(ecm::build(s.mesh,settings));
        ecm::GroundQuery ground(*map);
        crowdsim::Crowd random;
        crowdsim::ActorSettings actor;
        expect(random.addRandom(map,100,actor,42)==100,"Rooms supply open random goals around a narrow connecting corridor.");
        for(const auto &a:random.actors())
        {
            const double x=a.destination.x*settings.metersPerUnit;
            expect(x<10||x>20,"No random goal is inside the 2 m-wide passage.");
            ecm::GroundLocation goal,checked;
            expect(ground.locate(a.destination,goal)&&ground.move(goal,goal.position,checked,1.25),
                   "Default random goals have at least 1.25 m clearance, including centimeter scenes.");
        }
        crowdsim::Crowd bigger;actor.radius=.6;
        expect(bigger.addRandom(map,10,actor,7)==10,"Larger actors can still sample open rooms.");
        for(const auto &a:bigger.actors())
        {
            ecm::GroundLocation goal,checked;
            expect(ground.locate(a.destination,goal)&&ground.move(goal,goal.position,checked,2.0),
                   "Larger actors leave three radii plus a passing margin around their goals.");
        }
        const auto world=[yUp](ecm::Vec3 p){return yUp?ecm::Vec3{p.x*100,p.z*100,p.y*100}:p;};
        crowdsim::Crowd explicitSpawn;
        explicitSpawn.add(map,world({15,10,0}),world({5,10,0}));
        expect(explicitSpawn.actors().size()==1,"Spawning and walking in narrow passages remain allowed.");
    }
    Scene corridor;corridor.floor(0,0,20,2,0);
    auto map=std::make_shared<const ecm::Map>(ecm::build(corridor.mesh,config()));
    crowdsim::Crowd crowd;bool rejected=false;
    try{crowd.addRandom(map,10,{},42);}catch(const std::runtime_error &){rejected=true;}
    expect(rejected&&crowd.actors().empty(),"A passage-only scene reports no open goals instead of falling back to parking in the passage.");
}
}
int main(){try{priorityAndSweeps();positionalYielding();rightHandPassing();visibleGoalConnections();opposing();floorsAndPermissions();waitingAndBudget();avoidanceClearanceBudget();randomGoalRetryCooldown();arrivedActorsYield();stairsAndUnits();crossingAndWalls();randomBatches();arrivalTolerance();openRandomGoals();std::puts("Crowd tests passed.");return 0;}catch(const std::exception &e){std::fprintf(stderr,"Crowd tests failed: %s\n",e.what());return 1;}}
