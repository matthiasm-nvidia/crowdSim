#include <ecm/Obstacles.h>
#include <ecm/GroundQuery.h>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>

namespace
{
void expect(bool value, const char *message) { if (!value) throw std::runtime_error(message); }
struct Scene
{
    ecm::TriangleMesh mesh;
    void quad(ecm::Vec3 a, ecm::Vec3 b, ecm::Vec3 c, ecm::Vec3 d)
    {
        const auto n = uint32_t(mesh.vertices.size());
        mesh.vertices.insert(mesh.vertices.end(), {a,b,c,d});
        mesh.indices.insert(mesh.indices.end(), {n,n+1,n+2,n,n+2,n+3});
    }
    void floor(double x0, double y0, double x1, double y1, double z = 0)
    { quad({x0,y0,z},{x1,y0,z},{x1,y1,z},{x0,y1,z}); }
};
ecm::Obstacle box(uint64_t id, double x0, double y0, double z0, double x1, double y1, double z1)
{
    Scene s;
    s.floor(x0,y0,x1,y1,z0); s.floor(x0,y0,x1,y1,z1);
    s.quad({x0,y0,z0},{x1,y0,z0},{x1,y0,z1},{x0,y0,z1});
    s.quad({x0,y1,z0},{x1,y1,z0},{x1,y1,z1},{x0,y1,z1});
    s.quad({x0,y0,z0},{x0,y1,z0},{x0,y1,z1},{x0,y0,z1});
    s.quad({x1,y0,z0},{x1,y1,z0},{x1,y1,z1},{x1,y0,z1});
    ecm::Obstacle result; result.id=id; result.mesh=std::move(s.mesh); return result;
}
ecm::BuildSettings config()
{
    ecm::BuildSettings s; s.up=ecm::UpAxis::Z; s.cellSize=.1; s.minIslandArea=0; return s;
}
bool route(const ecm::Map &map, ecm::Vec3 a, ecm::Vec3 b, ecm::Path &path, double radius=.3)
{
    ecm::PathSettings s; s.actorRadius=radius; s.smooth=true; return ecm::findPath(map,a,b,path,s);
}
void insertionAndRemoval()
{
    Scene s; s.floor(0,0,20,10);
    const auto base=ecm::build(s.mesh,config());
    const auto crate=box(1,9,4,0,11,6,2);
    auto changed=ecm::updateObstacles(base,{crate});
    expect(changed.stats.rebuiltCharts==1&&changed.stats.obstacleCells>0,"An inserted obstacle rebuilds its chart.");
    ecm::Path path;
    expect(route(changed,{2,5,0},{18,5,0},path),"Blocking the old axis still permits a route around a crate.");
    bool detour=false;
    for(const auto p:path.points) if(p.x>9&&p.x<11) detour|=p.y<3.7||p.y>6.3;
    expect(detour,"The replacement axis goes around the obstacle with clearance.");
    ecm::GroundQuery original(base),ground(changed); ecm::GroundLocation start,goal;
    expect(original.sharesScene(ground),"Obstacle maps preserve physical surface identity.");
    expect(ground.locate({2,5,0},start)&&!ground.move(start,{18,5,0},goal,.3),"Grounding rejects a sweep through the crate.");
    expect(!ground.locate({10,5,0},goal),"Solid obstacle interiors are blocked.");
    auto same=ecm::updateObstacles(changed,{crate});
    expect(same.stats.rebuiltCharts==0&&same.stats.reusedCharts==1,"Unchanged occupancy reuses its chart.");
    auto moved=crate; moved.transform[12]=4;
    auto next=ecm::updateObstacles(same,{moved});
    ecm::GroundQuery movedGround(next);
    expect(movedGround.locate({10,5,0},goal)&&!movedGround.locate({14,5,0},goal),"Moving an obstacle clears its old footprint.");
    auto clear=ecm::updateObstacles(next,{});
    expect(ecm::GroundQuery(clear).move(start,{18,5,0},goal,.3),"Removal restores the physical floor.");
    expect(original.move(start,{18,5,0},goal,.3),"Old immutable maps remain unchanged.");
}
void closuresAndOverlaps()
{
    Scene s; s.floor(0,0,20,10); const auto base=ecm::build(s.mesh,config()); ecm::Path path;
    const auto a=box(1,9,-1,-.1,11,6,2), b=box(2,9,4,-.1,11,11,2);
    auto shut=ecm::updateObstacles(base,{a,b});
    expect(!route(shut,{2,5,0},{18,5,0},path),"Overlapping obstacles can close the entire corridor.");
    auto half=ecm::updateObstacles(shut,{b});
    expect(route(half,{2,2,0},{18,2,0},path),"Removing one overlapping obstacle reopens only its exclusive region.");
    ecm::GroundLocation at;
    expect(!ecm::GroundQuery(half).locate({10,5,0},at),"The overlapping survivor stays blocked.");
    auto full=ecm::updateObstacles(base,{box(3,-100,-100,-100,100,100,100)});
    expect(full.empty()&&!ecm::GroundQuery(full).locate({2,2,0},at),"A containing solid blocks even when all faces lie outside actor height.");
    auto thin=ecm::updateObstacles(base,{box(4,9.999,-1,0,10.001,11,2)});
    expect(!route(thin,{2,5,0},{18,5,0},path),"Subcell walls cannot disappear during rasterization or contour simplification.");
    Scene sheets;sheets.floor(0,0,20,10,-3);sheets.floor(0,0,20,10,3);
    ecm::Obstacle open;open.id=5;open.mesh=std::move(sheets.mesh);
    auto unfilled=ecm::updateObstacles(base,{open});
    expect(route(unfilled,{2,5,0},{18,5,0},path),"Open disconnected sheets do not falsely fill the free space between them.");
}
void floorsAndUnits()
{
    for(const bool yUp:{false,true})for(const double units:{1.0,.01})
    {
        Scene s; s.floor(0,0,20,10); s.floor(0,0,20,10,4);
        auto obstacle=box(7,9,-1,4.1,11,11,6);
        const auto convert=[&](ecm::Vec3 p) {
            return yUp?ecm::Vec3{p.x/units,p.z/units,p.y/units}:ecm::Vec3{p.x/units,p.y/units,p.z/units};
        };
        for(auto &p:s.mesh.vertices)p=convert(p);
        for(auto &p:obstacle.mesh.vertices)p=convert(p);
        auto settings=config(); settings.up=yUp?ecm::UpAxis::Y:ecm::UpAxis::Z; settings.metersPerUnit=units;
        auto base=ecm::build(s.mesh,settings); auto changed=ecm::updateObstacles(base,{obstacle});
        expect(changed.stats.rebuiltCharts==1&&changed.stats.reusedCharts>=1,"Only the affected stacked-floor chart is rebuilt.");
        ecm::Path path;
        expect(route(changed,convert({2,5,0}),convert({18,5,0}),path),"An upper-floor obstacle leaves the ground route open.");
        expect(!route(changed,convert({2,5,4}),convert({18,5,4}),path),"Upper-floor closure respects up axis and stage units.");
        ecm::GroundLocation at;
        expect(!ecm::GroundQuery(changed).locate(convert({10,5,4}),at),"A blocked upper-floor endpoint cannot fall through.");
    }
}
void permissionsAndValidation()
{
    Scene s; s.floor(0,0,20,10); Scene marker; marker.floor(9,0,11,10);
    const auto prepared=ecm::prepare(s.mesh,config(),{{42,marker.mesh}});
    const auto base=ecm::build(prepared,{-1});
    const auto obstacle=box(1,9,4,0,11,6,2);
    auto unchanged=ecm::updateObstacles(base,{obstacle});
    expect(unchanged.stats.rebuiltCharts==0,"An obstacle wholly inside a forbidden area requires no graph rebuild.");
    auto clear=ecm::updateObstacles(unchanged,{}); ecm::Path path;
    expect(clear.forbiddenAreas==base.forbiddenAreas&&!route(clear,{2,5,0},{18,5,0},path),"Removal cannot erase area permissions.");
    int rejected=0;
    auto bad=obstacle; bad.mesh.indices.push_back(0);
    try{ecm::updateObstacles(base,{bad});}catch(const std::invalid_argument &){++rejected;}
    bad=obstacle; bad.mesh.indices[0]=999999;
    try{ecm::updateObstacles(base,{bad});}catch(const std::invalid_argument &){++rejected;}
    bad=obstacle; bad.transform[12]=std::numeric_limits<double>::quiet_NaN();
    try{ecm::updateObstacles(base,{bad});}catch(const std::invalid_argument &){++rejected;}
    try{ecm::updateObstacles(base,{obstacle,obstacle});}catch(const std::invalid_argument &){++rejected;}
    try{ecm::updateObstacles({},{});}catch(const std::invalid_argument &){++rejected;}
    expect(rejected==5,"Invalid geometry, transforms, IDs and maps are rejected.");
}
void stairTransfers()
{
    Scene s; s.floor(0,0,18,10); s.floor(10,2,17,8,3);
    for(int i=0;i<12;++i)
    {
        const double x=4+i*.5,h=(i+1)*.25;
        s.floor(x,3,x+.5,7,h);
        s.quad({x,3,h-.25},{x,7,h-.25},{x,7,h},{x,3,h});
    }
    auto base=ecm::build(s.mesh,config()); ecm::Path path;
    for(const double radius:{.2,.4})
    {
        ecm::preparePathQueries(base,radius);
        expect(route(base,{2,5,0},{14,5,3},path,radius),"The original transfer graph reaches the platform.");
    }
    auto closed=ecm::updateObstacles(base,{box(9,7.1,2.9,1.5,7.4,7.1,3.7)});
    for(const double radius:{.2,.4})
        expect(!route(closed,{2,5,0},{14,5,3},path,radius),"A stair closure invalidates all cached radius transfer graphs.");
    auto opened=ecm::updateObstacles(closed,{});
    expect(route(opened,{2,5,0},{14,5,3},path),"Removing the stair obstacle restores chart transfers.");
}
}
int main()
{
    try{insertionAndRemoval();closuresAndOverlaps();floorsAndUnits();permissionsAndValidation();stairTransfers();
        std::puts("Obstacle tests passed.");return 0;}
    catch(const std::exception &e){std::fprintf(stderr,"Obstacle tests failed: %s\n",e.what());return 1;}
}
