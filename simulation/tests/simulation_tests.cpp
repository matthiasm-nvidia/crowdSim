#include <crowdsim/Simulation.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>

namespace
{
void expect(bool value, const char *message)
{
    if (!value) throw std::runtime_error(message);
}
struct Scene
{
    ecm::TriangleMesh mesh;
    void quad(ecm::Vec3 a, ecm::Vec3 b, ecm::Vec3 c, ecm::Vec3 d)
    {
        const auto i = uint32_t(mesh.vertices.size());
        mesh.vertices.insert(mesh.vertices.end(), {a, b, c, d});
        mesh.indices.insert(mesh.indices.end(), {i, i + 1, i + 2, i, i + 2, i + 3});
    }
    void floor(double x0, double y0, double x1, double y1, double h)
    { quad({x0,y0,h}, {x1,y0,h}, {x1,y1,h}, {x0,y1,h}); }
};
ecm::BuildSettings config()
{
    ecm::BuildSettings s;
    s.up = ecm::UpAxis::Z;
    s.cellSize = 0.1;
    s.minIslandArea = 0;
    s.maxStepHeight = 0.3;
    return s;
}
Scene stairs()
{
    Scene s;
    s.floor(0, 0, 16, 10, 0);
    for (int i = 0; i < 12; ++i)
    {
        const double x = 4 + i * 0.5, h = (i + 1) * 0.25;
        s.floor(x, 3, x + 0.5, 7, h);
        s.quad({x,3,h-.25}, {x,7,h-.25}, {x,7,h}, {x,3,h});
    }
    s.floor(10, 0, 16, 10, 3);
    return s;
}
ecm::Path route(const ecm::Map &map, ecm::Vec3 start, ecm::Vec3 end, bool smooth = false)
{
    ecm::Path p;
    ecm::PathSettings s;
    s.actorRadius = 0.3;
    s.smooth = smooth;
    s.sampleSpacing = 0.17;
    expect(ecm::findPath(map, start, end, p, s), "Test route exists.");
    return p;
}
void multilevelMovement()
{
    for (bool yUp : {false, true})
    {
        auto scene = stairs();
        auto s = config();
        if (yUp)
        {
            s.up = ecm::UpAxis::Y;
            s.metersPerUnit = 0.01;
            for (auto &p : scene.mesh.vertices) p = {p.x * 100, p.z * 100, p.y * 100};
        }
        auto map = std::make_shared<const ecm::Map>(ecm::build(scene.mesh, s));
        const auto world = [yUp](ecm::Vec3 p) { return yUp ? ecm::Vec3{p.x*100, p.z*100, p.y*100} : p; };
        const auto plane = [yUp](ecm::Vec3 p) { return yUp ? ecm::Vec3{p.x*.01, p.z*.01, p.y*.01} : p; };
        for (bool smooth : {false, true})
            for (bool reverse : {false, true})
            {
                const auto a = world({2,5,0}), b = world({14,5,3});
                crowdsim::Simulation sim(map, route(*map, reverse ? b : a, reverse ? a : b, smooth));
                expect(sim.paused(), "Spawn is paused.");
                sim.setPaused(false);
                bool sawTread = false;
                for (int tick = 0; tick < 6000 && sim.actor().status == crowdsim::ActorStatus::Walking; ++tick)
                {
                    sim.advance(crowdsim::Simulation::fixedStep);
                    const auto p = plane(sim.actor().ground.position);
                    // Grounding retains discrete tread heights even when route elevations interpolate.
                    expect(std::abs(p.z * 4 - std::round(p.z * 4)) < 1e-5, "Feet stay on tread heights.");
                    if (p.z > 0.1 && p.z < 2.9)
                    {
                        sawTread = true;
                        expect(p.x >= 3.8 && p.x <= 10.2 && p.y >= 2.8 && p.y <= 7.2,
                               "Elevation changes occur inside stair footprint.");
                    }
                }
                expect(sim.actor().status == crowdsim::ActorStatus::Arrived, "Actor arrives across chart seams in both directions.");
                expect(sawTread, "Actor visits intermediate treads.");
                expect(std::abs(plane(sim.actor().ground.position).z - (reverse ? 0 : 3)) < 1e-5, "Actor arrives on correct floor.");
            }
    }
}
void topologyAndPermissions()
{
    Scene scene;
    scene.floor(0,0,10,10,0);
    scene.floor(0,0,10,10,3);
    Scene marker;
    marker.floor(4,0,6,10,3);
    const auto prepared = ecm::prepare(scene.mesh, config(), {{7, marker.mesh}});
    const auto map = ecm::build(prepared, {-1});
    ecm::GroundQuery query(map);
    ecm::GroundLocation lower, upper, output;
    expect(query.locate({2,5,0}, lower) && query.locate({2,5,3}, upper), "Both stacked floors can be located.");
    expect(lower.surface != upper.surface, "Stacked floors retain distinct physical surfaces.");
    expect(query.move(lower, {8,5,3}, output) && std::abs(output.position.z) < 1e-6,
           "Target height cannot teleport an actor upstairs.");
    expect(!query.locate({5,5,3}, output), "Forbidden upper endpoint cannot fall through.");
    ecm::GroundLocation farUpper;
    expect(query.locate({8,5,3},farUpper)&&query.sameFloor(upper,farUpper),
           "Cached physical transitions ignore permission boundaries for actor interactions.");
    expect(query.locate({5,5,0}, output), "Lower floor remains allowed beneath marker.");
    const auto before = output;
    expect(!query.move(upper, {8,5,3}, output), "Long movement cannot skip forbidden intermediate cells.");
    expect(output.surface == before.surface && output.position.x == before.position.x, "Failed move is transactional.");
    expect(!query.locate({std::numeric_limits<double>::quiet_NaN(),0,0}, output), "Nonfinite points fail.");

    Scene hole;
    hole.floor(0,0,4,10,0); hole.floor(6,0,10,10,0);
    ecm::GroundQuery disconnected(ecm::build(hole.mesh, config())); // query outlives temporary map
    expect(disconnected.locate({2,5,0}, lower), "Locate disconnected island.");
    expect(!disconnected.move(lower, {8,5,0}, output), "Movement cannot skip a hole.");

    Scene room; room.floor(0,0,10,10,0);
    marker = {}; marker.floor(4,0,6,10,0);
    const auto single = ecm::build(ecm::prepare(room.mesh, config(), {{7,marker.mesh}}), {-1});
    expect(single.layers.empty(), "Exercise single-layer membership representation.");
    ecm::GroundQuery singleQuery(single);
    expect(singleQuery.locate({2,5,0}, lower) && !singleQuery.move(lower,{8,5,0},output),
           "Single-layer permissions also block intermediate cells.");
}
void timingAndLifecycle()
{
    Scene scene; scene.floor(0,0,20,10,0);
    auto map = std::make_shared<const ecm::Map>(ecm::build(scene.mesh, config()));
    const auto path = route(*map,{2,5,0},{18,5,0});
    crowdsim::Simulation a(map,path), b(map,path);
    a.advance(0.2);
    expect(a.actor().distance == 0, "Paused actor stays still.");
    a.singleStep();
    expect(a.actor().distance > 0 && a.paused(), "Single step advances while retaining pause.");
    a.reset(); a.setPaused(false); b.setPaused(false);
    for (int i=0;i<60;++i) a.advance(1.0/30);
    for (int i=0;i<288;++i) b.advance(1.0/144);
    expect(std::abs(a.actor().distance-b.actor().distance)<1e-10, "Fixed ticks are independent of frame cadence.");
    expect(a.actor().speed<=a.settings().speed, "Actor respects preferred speed.");
    {
        crowdsim::Simulation c(map,path);
        c.setPaused(false);
        c.advance(1.5 * crowdsim::Simulation::fixedStep); // one tick plus half a tick of remainder
        const auto shown = c.renderPosition(), now = c.actor().ground.position;
        expect(shown.x > 2 && shown.x < now.x, "Render position lags the tick by the unconsumed fraction.");
        c.setPaused(true);
        expect(c.renderPosition().x == now.x, "Paused display shows the current position.");
        c.setPaused(false);
        const auto resumed = c.renderPosition();
        expect(resumed.x == now.x && resumed.y == now.y && resumed.z == now.z,
               "Resuming keeps the paused display position instead of jumping backward.");
        c.advance(0.5 * crowdsim::Simulation::fixedStep);
        expect(c.renderPosition().x == now.x, "Sub-tick time after resume does not rewind the display.");
        c.advance(crowdsim::Simulation::fixedStep);
        const auto moving = c.renderPosition();
        expect(moving.x > now.x && moving.x < c.actor().ground.position.x,
               "Interpolation resumes normally after the next tick.");
        c.setPaused(false);
        expect(c.renderPosition().x == moving.x, "Setting the same pause state preserves interpolation.");
        c.setPaused(true);
        c.singleStep();
        const auto stepped = c.renderPosition();
        c.setPaused(false);
        expect(c.renderPosition().x == stepped.x, "Resuming after a paused single step does not rewind.");
    }
    a.reset();
    expect(a.paused() && a.actor().distance==0 && a.actor().speed==0, "Reset restores paused start.");
    a.setPaused(false); a.advance(100);
    expect(a.actor().distance<0.1, "Stall catch-up is bounded.");
    crowdsim::ActorSettings fast; fast.speed=20; fast.acceleration=1000;
    auto coarse = path;
    coarse.points = {path.points.front(),path.points.back()};
    crowdsim::Simulation quick(map,coarse,fast);
    for(int i=0;i<100;++i) quick.singleStep();
    expect(quick.actor().status==crowdsim::ActorStatus::Arrived, "Fast actor consumes route segments and stops at goal.");
    expect(std::abs(quick.actor().ground.position.x-18)<1e-7, "Arrival does not overshoot.");
    ecm::Path coincident; coincident.points={{2,5,0}};
    crowdsim::Simulation done(map,coincident);
    expect(done.actor().status==crowdsim::ActorStatus::Arrived, "Single-point route is already arrived.");
    bool rejected=false;
    try { fast.height=0.2; crowdsim::Simulation invalid(map,path,fast); }
    catch(const std::invalid_argument &) { rejected=true; }
    expect(rejected,"Invalid capsule dimensions are rejected.");
}
}
int main()
{
    try
    {
        topologyAndPermissions(); timingAndLifecycle(); multilevelMovement();
        std::puts("Simulation tests passed.");
        return 0;
    }
    catch(const std::exception &e)
    {
        std::fprintf(stderr,"Simulation tests failed: %s\n",e.what());
        return 1;
    }
}
