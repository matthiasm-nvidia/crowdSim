#include <crowdsim/Crowd.h>
#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace
{
void expect(bool value,const char *message){if(!value)throw std::runtime_error(message);}
ecm::TriangleMesh floor(double x0,double y0,double x1,double y1)
{return {{{x0,y0,0},{x1,y0,0},{x1,y1,0},{x0,y1,0}},{0,1,2,0,2,3}};}
ecm::BuildSettings config(){ecm::BuildSettings s;s.up=ecm::UpAxis::Z;s.cellSize=.1;s.minIslandArea=0;return s;}
ecm::Obstacle wall(uint64_t id,double x,double y0,double y1)
{
    ecm::Obstacle result;result.id=id;
    // Open vertical meshes are sufficient for thin collision walls.
    result.mesh={{{x,y0,0},{x,y1,0},{x,y1,2},{x,y0,2}},{0,1,2,0,2,3}};
    return result;
}
void queuedReplanning()
{
    auto map=std::make_shared<const ecm::Map>(ecm::build(floor(0,0,20,12),config()));
    crowdsim::Crowd crowd;
    for(int i=0;i<5;++i)crowd.add(map,{2,2.0+2*i,0},{18,2.0+2*i,0});
    for(int tick=0;tick<3;++tick)crowd.singleStep();
    for(const auto &a:crowd.actors())expect(!a.routePending,"Initial planning completes.");
    crowd.setObstacles({wall(1,10,-1,13)});
    for(const auto &a:crowd.actors())expect(a.routePending&&a.state.speed==0,"Closed routes stop and enter the queue immediately.");
    crowd.singleStep();expect(crowd.stats().pathsThisStep==2,"Obstacle replans retain the two-path budget.");
    for(int tick=0;tick<5;++tick)crowd.singleStep();
    for(const auto &a:crowd.actors())expect(a.state.status==crowdsim::ActorStatus::Blocked&&a.state.ground.position.x<10,
        "A fully blocked corridor is unreachable and actors stay on the safe side.");
    crowd.setObstacles({});
    for(const auto &a:crowd.actors())expect(a.routePending,"Removing a closure wakes blocked actors immediately.");
    for(int tick=0;tick<1800;++tick)crowd.singleStep();
    for(const auto &a:crowd.actors())expect(a.state.status==crowdsim::ActorStatus::Arrived,"Actors arrive after reopening.");
}
void retainRoutesAndRejectUnsafeUpdates()
{
    auto map=std::make_shared<const ecm::Map>(ecm::build(floor(0,0,20,12),config()));
    crowdsim::Crowd crowd;const auto id=crowd.add(map,{2,2,0},{18,2,0});crowd.singleStep();
    const auto replans=crowd.find(id)->replans;
    crowd.setObstacles({wall(1,10,9,11)});
    expect(!crowd.find(id)->routePending&&crowd.find(id)->replans==replans,"A valid remaining route is retained.");
    auto position=crowd.find(id)->state.ground.position;
    bool rejected=false;
    try{crowd.setObstacles({wall(2,position.x,0,12)});}catch(const std::invalid_argument &){rejected=true;}
    expect(rejected&&!crowd.find(id)->routePending,"An update covering a live actor is rejected transactionally.");
    rejected=false;
    try{crowd.setObstacles({wall(2,position.x+.2,0,12)});}catch(const std::invalid_argument &){rejected=true;}
    expect(rejected,"Obstacle updates also preserve the radius clearance around live actors.");
    auto bad=wall(3,10,0,12);bad.mesh.indices[0]=999;
    rejected=false;try{crowd.setObstacles({bad});}catch(const std::invalid_argument &){rejected=true;}
    expect(rejected&&!crowd.find(id)->routePending,"Malformed updates preserve active navigation and routes.");
    for(int tick=0;tick<1800;++tick)crowd.singleStep();
    expect(crowd.find(id)->state.status==crowdsim::ActorStatus::Arrived&&crowd.find(id)->replans==replans,
        "An unaffected actor finishes without another A* query.");
}
void detourAndNewActors()
{
    // A ring with two aisles: blocking the lower one requires a global detour.
    auto mesh=floor(0,0,20,3);
    for(const auto &part:{floor(0,7,20,10),floor(0,3,3,7),floor(17,3,20,7)})
    {
        const auto offset=uint32_t(mesh.vertices.size());
        mesh.vertices.insert(mesh.vertices.end(),part.vertices.begin(),part.vertices.end());
        for(auto index:part.indices)mesh.indices.push_back(offset+index);
    }
    auto map=std::make_shared<const ecm::Map>(ecm::build(mesh,config()));
    crowdsim::Crowd crowd;const auto id=crowd.add(map,{2,1.5,0},{18,1.5,0});crowd.singleStep();
    crowd.setObstacles({wall(1,10,-1,3.5)});
    expect(crowd.find(id)->routePending,"A blocked aisle invalidates the old route.");
    bool usedOtherAisle=false;
    for(int tick=0;tick<3000;++tick)
    {
        crowd.singleStep();const auto &a=*crowd.find(id);
        usedOtherAisle|=a.state.ground.position.y>7;
        if(a.state.status==crowdsim::ActorStatus::Arrived)break;
    }
    expect(usedOtherAisle&&crowd.find(id)->state.status==crowdsim::ActorStatus::Arrived,"The actor reroutes through the other aisle.");
    bool rejected=false;
    try{crowd.add(map,{10,1.5,0},{2,1.5,0});}catch(const std::invalid_argument &){rejected=true;}
    expect(rejected,"Spawning with the original base map still applies current obstacles.");
    crowd.setObstacles({wall(2,2,0,3)});
    rejected=false;try{crowd.reset();}catch(const std::invalid_argument &){rejected=true;}
    expect(rejected&&crowd.find(id)->state.status==crowdsim::ActorStatus::Arrived,"Reset rejects covered checkpoints without changing actors.");
}
void multipleProfiles()
{
    const auto prepared=ecm::prepare(floor(0,0,20,12),config(),{{7,floor(15,9,19,11)}});
    auto allowed=std::make_shared<const ecm::Map>(ecm::build(prepared,{1}));
    auto restricted=std::make_shared<const ecm::Map>(ecm::build(prepared,{-1}));
    crowdsim::Crowd crowd;
    const auto a=crowd.add(allowed,{2,2,0},{18,2,0});
    const auto b=crowd.add(restricted,{2,8,0},{18,8,0});
    crowd.singleStep();crowd.setObstacles({wall(1,10,-1,13)});crowd.singleStep();
    expect(crowd.find(a)->state.status==crowdsim::ActorStatus::Blocked&&
           crowd.find(b)->state.status==crowdsim::ActorStatus::Blocked,"All permission profiles receive the obstacle closure.");
    bool rejected=false;
    try{crowd.setObstacles({wall(2,crowd.find(b)->state.ground.position.x,7,9)});}catch(const std::invalid_argument &){rejected=true;}
    expect(rejected&&!crowd.setDestination(a,{10,2,0}),"Failure on a later actor leaves every profile on the previous obstacle state.");
    crowd.setObstacles({});
    for(int tick=0;tick<1800;++tick)crowd.singleStep();
    expect(crowd.find(a)->state.status==crowdsim::ActorStatus::Arrived&&
           crowd.find(b)->state.status==crowdsim::ActorStatus::Arrived,"All profiles reopen together after removal.");
}
}
int main()
{
    try{queuedReplanning();retainRoutesAndRejectUnsafeUpdates();detourAndNewActors();multipleProfiles();std::puts("Obstacle crowd tests passed.");return 0;}
    catch(const std::exception &e){std::fprintf(stderr,"Obstacle crowd tests failed: %s\n",e.what());return 1;}
}
