// CPU-only, repeatable crowd traffic experiments through the real USD adapter.
#include <crowdsim/Crowd.h>
#include <ecm_ovstage/StageData.h>
#include <ecm_ovstage/StageMesh.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <deque>
#include <filesystem>
#include <limits>
#include <stdexcept>

namespace
{
namespace stage=ecm_ovstage::stage;
struct Runtime
{
    Runtime()
    {
        const auto root=std::filesystem::canonical(CROWD_PROFILE_OVSTAGE_BIN).u8string();
        const auto entry=ovstage_config_entry_binary_package_root_path(stage::str(root.c_str()));
        const ovstage_config_t config{&entry,1};stage::check(ovstage_initialize(&config));
    }
    ~Runtime(){ovstage_shutdown();}
};
struct Stage
{
    ovstage_instance_t *handle=nullptr;
    Stage()
    {
        ovstage_instance_desc_t desc{};desc.name="crowd-profile";
        stage::check(ovstage_create_instance(&desc,&handle));
    }
    ~Stage(){ovstage_destroy_instance(handle);}
};
std::shared_ptr<const ecm::Map> load(const char *file)
{
    Stage scene;
    const auto path=std::filesystem::canonical(file).u8string();
    const ovx_string_t properties[]={stage::str("areaNr"),stage::str("userProperties:areaNr")};
    const ovx_string_t metadata[]={stage::str("upAxis"),stage::str("metersPerUnit")};
    ovstage_population_selector_t selector{};
    selector.prim_predicate.kind=OVSTAGE_POPULATION_PRIM_PREDICATE_ALL;
    selector.property_predicate=ovstage_population_property_predicate_has_name(properties,2);
    ovstage_population_desc_t population{};
    population.domains=OVSTAGE_POPULATION_DOMAIN_RENDERING;
    population.selectors=&selector;population.selector_count=1;
    population.stage_metadata_paths=metadata;population.stage_metadata_path_count=2;
    stage::populationWait(scene.handle,ovstage_population_open_usd_from_file_with_desc(
        scene.handle,stage::str(path.c_str()),1,0,&population,1));
    stage::seal(scene.handle,1);
    stage::wait(scene.handle,ovstage_compute_hierarchy(scene.handle,OVSTAGE_HIERARCHY_COMPUTATION_MODEL_DEFAULT_CPU,1,2));
    stage::seal(scene.handle,2);
    const auto triangles=ecm_ovstage::extractStageTriangles(scene.handle,2,"/__Viewer");
    ecm::BuildSettings settings;settings.up=triangles.zUp?ecm::UpAxis::Z:ecm::UpAxis::Y;
    settings.metersPerUnit=triangles.metersPerUnit;
    const auto prepared=ecm::prepare(triangles.mesh,settings,triangles.areas);
    return std::make_shared<const ecm::Map>(ecm::build(prepared,std::vector<double>(prepared.areaNumbers().size(),1)));
}
ecm::Vec3 meters(ecm::Vec3 p,const ecm::BuildSettings &settings)
{
    const double s=settings.metersPerUnit;
    return settings.up==ecm::UpAxis::Z?ecm::Vec3{p.x*s,p.y*s,p.z*s}:ecm::Vec3{p.x*s,p.z*s,p.y*s};
}
double distance(ecm::Vec3 a,ecm::Vec3 b)
{return std::hypot(std::hypot(a.x-b.x,a.y-b.y),a.z-b.z);}
bool stairs(ecm::Vec3 p)
{
    // Specific to twoFloorWarehouse; other metrics apply to any scene.
    return ((p.x>=1.5&&p.x<=4.5)||(p.x>=35.5&&p.x<=38.5))&&p.y>=3.5&&p.y<=13&&p.z>.1;
}
}
int main(int argc,char **argv)
{
    try
    {
        std::setvbuf(stdout,nullptr,_IONBF,0);
        if(argc<2)throw std::invalid_argument("Usage: crowd_profile scene.usd [seed=42] [seconds=180] [--details] [--actors N]");
        bool details=false;std::size_t actorCount=100;
        for(int i=4;i<argc;++i)
        {
            const std::string option=argv[i];
            if(option=="--details")details=true;
            else if(option=="--actors"&&i+1<argc)
            {
                const int count=std::stoi(argv[++i]);
                if(count<1||count>1000)throw std::invalid_argument("Actor count must be 1..1000.");
                actorCount=std::size_t(count);
            }
            else throw std::invalid_argument("Expected --details or --actors N.");
        }
        const uint64_t seed=argc>2?std::stoull(argv[2]):42;
        const int seconds=argc>3?std::stoi(argv[3]):180;
        if(seconds<1||seconds>3600)throw std::invalid_argument("Duration must be 1..3600 seconds.");
        Runtime runtime;
        const auto map=load(argv[1]);ecm::GroundQuery ground(*map);
        crowdsim::Crowd crowd;
        if(crowd.addRandom(map,actorCount,{},seed)!=actorCount)throw std::runtime_error("Could not place the requested actors.");
        uint64_t scenario=14695981039346656037ULL;
        for(const auto &a:crowd.actors())
            for(double value:{a.start.x,a.start.y,a.start.z,a.destination.x,a.destination.y,a.destination.z,
                              a.settings.radius,a.settings.height,a.settings.speed,a.settings.acceleration})
            {uint64_t bits=0;std::memcpy(&bits,&value,sizeof(bits));scenario=(scenario^bits)*1099511628211ULL;}
        int goalConflicts=0;
        for(std::size_t i=0;i<crowd.actors().size();++i)for(std::size_t j=i+1;j<crowd.actors().size();++j)
        {
            const auto &a=crowd.actors()[i],&b=crowd.actors()[j];
            const auto p=meters(a.destination,map->settings),q=meters(b.destination,map->settings);
            if(std::abs(p.z-q.z)<.1&&std::hypot(p.x-q.x,p.y-q.y)<a.settings.radius+b.settings.radius-2*crowdsim::Crowd::arrivalTolerance)
                ++goalConflicts;
        }
        std::vector<ecm::GroundLocation> previous;
        const auto snapshot=[&]{std::vector<ecm::Vec3> positions;for(const auto &a:crowd.actors())positions.push_back(meters(a.state.ground.position,map->settings));return positions;};
        std::deque<std::vector<ecm::Vec3>> history{snapshot()};
        std::size_t queries=0;double minimumGap=INFINITY;
        const auto began=std::chrono::steady_clock::now();
        std::puts("seed,seconds,arrived,stalled_30s,stairs_remaining,path_queries,cpu_ms,min_gap_m,goal_conflicts,scenario");
        for(int tick=1;tick<=seconds*60;++tick)
        {
            previous.clear();for(const auto &a:crowd.actors())previous.push_back(a.state.ground);
            crowd.singleStep();queries+=crowd.stats().pathsThisStep;
            const auto &actors=crowd.actors();
            for(std::size_t i=0;i<actors.size();++i)
            {
                ecm::GroundLocation checked;
                if(!ground.move(previous[i],actors[i].state.ground.position,checked,actors[i].settings.radius)||checked.surface!=actors[i].state.ground.surface)
                    throw std::runtime_error("Actor lost static clearance or physical floor connectivity.");
                const auto p=meters(actors[i].state.ground.position,map->settings),oldP=meters(previous[i].position,map->settings);
                for(std::size_t j=i+1;j<actors.size();++j)
                {
                    const auto q=meters(actors[j].state.ground.position,map->settings),oldQ=meters(previous[j].position,map->settings);
                    if(std::max(oldP.z,p.z)+actors[i].settings.height<=std::min(oldQ.z,q.z)||
                       std::max(oldQ.z,q.z)+actors[j].settings.height<=std::min(oldP.z,p.z))continue;
                    const double x=oldQ.x-oldP.x,y=oldQ.y-oldP.y;
                    const double dx=(q.x-oldQ.x)-(p.x-oldP.x),dy=(q.y-oldQ.y)-(p.y-oldP.y);
                    const double vv=dx*dx+dy*dy,t=vv>1e-20?std::clamp(-(x*dx+y*dy)/vv,0.0,1.0):0;
                    const double gap=std::hypot(x+t*dx,y+t*dy)-actors[i].settings.radius-actors[j].settings.radius;
                    minimumGap=std::min(minimumGap,gap);
                    if(gap<-1e-6)throw std::runtime_error("Actors overlap during a tick.");
                }
            }
            if(tick%600==0){history.push_back(snapshot());if(history.size()>4)history.pop_front();}
            if(tick%1800==0||tick==seconds*60)
            {
                int arrived=0,stalled=0,onStairs=0;
                for(std::size_t i=0;i<actors.size();++i)
                {
                    const auto &a=actors[i];const auto p=meters(a.state.ground.position,map->settings);
                    const bool done=a.state.status==crowdsim::ActorStatus::Arrived;
                    arrived+=done;
                    stalled+=!done&&history.size()==4&&distance(p,history.front()[i])<0.1;
                    onStairs+=!done&&stairs(p);
                }
                const double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-began).count();
                std::printf("%llu,%d,%d,%d,%d,%zu,%.1f,%.6f,%d,%016llx\n",seed,tick/60,arrived,stalled,onStairs,queries,ms,minimumGap,goalConflicts,static_cast<unsigned long long>(scenario));
                if(std::size_t(arrived)==actorCount)break;
            }
        }
        if(details)
            for(const auto &a:crowd.actors())if(a.state.status!=crowdsim::ActorStatus::Arrived)
            {
                const auto p=a.state.ground.position,g=a.destination;
                ecm::GroundLocation projected,goal;
                const bool direct=ground.locate(g,goal)&&ground.move(a.state.ground,g,projected,a.settings.radius)&&projected.surface==goal.surface;
                double closest=INFINITY;
                for(const auto &b:crowd.actors())if(a.id!=b.id&&ground.sameFloor(a.state.ground,b.state.ground))
                    closest=std::min(closest,distance(meters(p,map->settings),meters(b.state.ground.position,map->settings)));
                std::fprintf(stderr,"actor=%llu state=%d at=(%.6f,%.6f,%.6f) goal=(%.6f,%.6f,%.6f) goal_m=%.3f direct=%d nearest_m=%.3f replans=%zu\n",
                    a.id,int(a.state.status),p.x,p.y,p.z,g.x,g.y,g.z,distance(meters(p,map->settings),meters(g,map->settings)),direct,closest,a.replans);
            }
        return 0;
    }
    catch(const std::exception &e){std::fprintf(stderr,"Crowd profiling failed: %s\n",e.what());return 1;}
}
