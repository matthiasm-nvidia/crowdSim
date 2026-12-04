#include "ActorLayer.h"
#include "ObstacleLayer.h"
#include <ecm_ovstage/StageData.h>
#include <ecm_ovstage/StageMesh.h>
#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace stage=ecm_ovstage::stage;
namespace
{
void expect(bool value,const char *message){if(!value)throw std::runtime_error(message);}
struct Runtime
{
    Runtime()
    {
        const auto entry=ovstage_config_entry_binary_package_root_path(stage::str(ACTOR_TEST_OVSTAGE_BIN));
        const ovstage_config_t config{&entry,1};stage::check(ovstage_initialize(&config));
    }
    ~Runtime(){ovstage_shutdown();}
};
struct Stage
{
    ovstage_instance_t *handle=nullptr;
    Stage()
    {
        ovstage_instance_desc_t desc{};desc.name="actor-layer-test";
        stage::check(ovstage_create_instance(&desc,&handle));
    }
    ~Stage(){ovstage_destroy_instance(handle);}
};
void meshes(bool zUp)
{
    Stage scene;
    stage::ReferencedLayer actors;
    ovstage_population_desc_t population{};population.domains=OVSTAGE_POPULATION_DOMAIN_RENDERING;
    stage::populationWait(scene.handle,ovstage_population_open_usd_from_string_with_desc(
        scene.handle,stage::str("#usda 1.0\ndef Xform \"Viewer\" {}\n"),1,0,&population,1));
    stage::seal(scene.handle,1);
    actors.replace(scene.handle,2,viewer::actorsLayer("/Viewer",{{17,.3,1.8},{91,.4,2.0}},zUp));stage::seal(scene.handle,2);
    const auto snapshot=stage::read(scene.handle,2,{"points","faceVertexIndices","extent","usd-prim-type"});
    for(const auto id:{17,91})
    {
        const auto path="/Viewer/Actor_"+std::to_string(id);
        const auto found=snapshot.find(path);
        expect(found!=snapshot.end(),"Actor ID has its own mesh prim.");
        const auto &prim=found->second;
        expect(prim.at("usd-prim-type").token=="Mesh","Actor geometry is a mesh.");
        const auto &points=prim.at("points").numbers,&indices=prim.at("faceVertexIndices").numbers;
        expect(points.size()>100&&points.size()%3==0,"Capsule has complete vertex triples.");
        for(auto index:indices)expect(index>=0&&index<points.size()/3,"Capsule faces reference valid vertices.");
        const double radius=id==17?.3:.4,height=id==17?1.8:2.0;
        const auto &bounds=prim.at("extent").numbers;
        expect(bounds.size()==6,"Capsule has an explicit extent.");
        const int up=zUp?2:1;
        expect(std::abs(bounds[up])<1e-6&&std::abs(bounds[up+3]-height)<1e-5,"Capsule extent uses feet and total height.");
        for(std::size_t p=0;p<points.size();p+=3)
            for(int axis=0;axis<3;++axis)
                expect(points[p+axis]>=bounds[axis]-1e-5&&points[p+axis]<=bounds[axis+3]+1e-5,"All vertices fit declared capsule bounds.");
        expect(std::abs(bounds[0]+radius)<1e-5,"Capsule radius is preserved.");
    }
    actors.replace(scene.handle,3,viewer::actorsLayer("/Viewer",{{91,.4,2.0}},zUp));stage::seal(scene.handle,3);
    const auto remaining=stage::read(scene.handle,3,{"points"});
    expect(!remaining.count("/Viewer/Actor_17")&&remaining.count("/Viewer/Actor_91"),"Removing an actor replaces geometry by stable ID.");
}
void obstacles()
{
    Stage scene;stage::ReferencedLayer layer;
    ovstage_population_desc_t population{};population.domains=OVSTAGE_POPULATION_DOMAIN_RENDERING;
    stage::populationWait(scene.handle,ovstage_population_open_usd_from_string_with_desc(
        scene.handle,stage::str("#usda 1.0\ndef Xform \"Viewer\" {}\n"),1,0,&population,1));
    stage::seal(scene.handle,1);
    ecm::Obstacle obstacle;obstacle.id=7;
    obstacle.mesh={{{-1,0,-1},{1,0,-1},{1,2,1}},{0,1,2}};
    obstacle.transform[0]=2;obstacle.transform[5]=3;obstacle.transform[10]=4;
    obstacle.transform[12]=5;obstacle.transform[13]=7;obstacle.transform[14]=11;
    layer.replace(scene.handle,2,viewer::obstaclesLayer("/Viewer",{obstacle}));stage::seal(scene.handle,2);
    stage::hierarchy(scene.handle,2);
    const auto snapshot=stage::read(scene.handle,2,{"points","faceVertexIndices","extent","primvars:displayColor"});
    const auto &prim=snapshot.at("/Viewer/Obstacles/Obstacle_7");
    const auto &points=prim.at("points").numbers;
    const std::vector<double> expected{3,7,7,7,7,7,7,13,15};
    expect(points==expected,"Obstacle render vertices bake the exact collision mesh transform.");
    expect(prim.at("extent").numbers==std::vector<double>({3,7,7,7,13,15}),"Obstacle render bounds match transformed collision geometry.");
    expect(prim.at("faceVertexIndices").numbers==std::vector<double>({0,1,2}),"Obstacle triangle winding is preserved.");
    expect(ecm_ovstage::extractStageTriangles(scene.handle,2,"/Viewer").mesh.indices.empty(),
        "Runtime obstacles are excluded from static floor preparation.");
    layer.replace(scene.handle,3,viewer::obstaclesLayer("/Viewer",{}));stage::seal(scene.handle,3);
    expect(!stage::read(scene.handle,3,{"points"}).count("/Viewer/Obstacles/Obstacle_7"),"Clearing removes obstacle render geometry.");
}
}
int main(){try{Runtime runtime;meshes(false);meshes(true);obstacles();std::puts("Actor/obstacle layer tests passed.");return 0;}catch(const std::exception &e){std::fprintf(stderr,"Actor layer tests failed: %s\n",e.what());return 1;}}
