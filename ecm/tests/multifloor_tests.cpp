// Regression coverage for overlapping walkable surfaces and inter-floor routes.
#include <ecm/Ecm.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <future>
#include <stdexcept>
#include <string>

namespace
{
void expect(bool condition, const char *message)
{
    if (!condition)
        throw std::runtime_error(message);
}

struct Scene
{
    ecm::TriangleMesh mesh;
    void quad(ecm::Vec3 a, ecm::Vec3 b, ecm::Vec3 c, ecm::Vec3 d)
    {
        const auto base = uint32_t(mesh.vertices.size());
        mesh.vertices.insert(mesh.vertices.end(), {a, b, c, d});
        mesh.indices.insert(mesh.indices.end(), {base, base + 1, base + 2, base, base + 2, base + 3});
    }
    void floor(double x0, double y0, double x1, double y1, double height)
    {
        quad({x0, y0, height}, {x1, y0, height}, {x1, y1, height}, {x0, y1, height});
    }
};

ecm::BuildSettings config()
{
    ecm::BuildSettings settings;
    settings.up = ecm::UpAxis::Z;
    settings.cellSize = 0.1;
    settings.maxStepHeight = 0.3;
    return settings;
}

double distance(ecm::Vec3 a, ecm::Vec3 b)
{
    return std::hypot(std::hypot(a.x - b.x, a.y - b.y), a.z - b.z);
}

void checkPath(const ecm::Path &path, ecm::Vec3 start, ecm::Vec3 goal,
               const ecm::PathSettings &settings, double metersPerUnit = 1)
{
    expect(!path.points.empty(), "Successful routes contain points.");
    expect(distance(path.points.front(), start) * metersPerUnit < 0.12,
           "The route starts on the requested surface.");
    expect(distance(path.points.back(), goal) * metersPerUnit < 0.12,
           "The route ends on the requested surface.");
    double length = 0;
    for (std::size_t i = 1; i < path.points.size(); ++i)
    {
        const double segment = distance(path.points[i - 1], path.points[i]) * metersPerUnit;
        expect(segment <= settings.sampleSpacing + 1e-7, "Inter-floor output respects the spacing budget.");
        length += segment;
    }
    expect(std::abs(length - path.length) < 1e-6, "Inter-floor length matches the complete 3D polyline.");
}

Scene stacked()
{
    Scene scene;
    scene.floor(0, 0, 10, 10, 0);
    scene.floor(0, 0, 10, 10, 3);
    return scene;
}

void disconnectedFloors()
{
    const auto prepared = ecm::prepare(stacked().mesh, config());
    const auto map = ecm::build(prepared, {});
    expect(map.stats.layerCount >= 2, "Both disconnected stacked floors are retained.");
    ecm::Path path;
    ecm::PathSettings settings;
    settings.actorRadius = 0.2;
    for (const double height : {0.0, 3.0})
    {
        const ecm::Vec3 start{2, 2, height}, goal{8, 8, height};
        ecm::Retraction retraction;
        expect(ecm::retractPoint(map, start, retraction, settings.actorRadius),
               "An endpoint retracts onto its selected navigation layer.");
        expect(retraction.edge < map.edges.size(), "Layer retractions reference aggregate graph edges.");
        expect(std::abs(retraction.position.z - height) < 1e-6 &&
                   std::abs(map.edges[retraction.edge].samples.front().position.z - height) < 1e-6,
               "Retraction edge offsets retain the endpoint's floor identity.");
        expect(ecm::findPath(map, start, goal, path, settings), "Each retained floor supports its own paths.");
        checkPath(path, start, goal, settings);
        for (const auto &p : path.points)
            expect(std::abs(p.z - height) < 1e-6, "Same-floor paths stay at the selected elevation.");
    }
    expect(!ecm::findPath(map, {5, 5, 0}, {5, 5, 3}, path, settings),
           "Identical horizontal coordinates cannot connect disconnected floors.");
    expect(path.points.empty(), "Failed inter-floor queries clear their result.");

    ecm::Vec3 hit;
    expect(ecm::raycastFloor(prepared, {5, 5, 8}, {0, 0, -1}, hit) && std::abs(hit.z - 3) < 1e-6,
           "Picking from above selects the upper floor.");
    expect(ecm::raycastFloor(prepared, {5, 5, 2}, {0, 0, -1}, hit) && std::abs(hit.z) < 1e-6,
           "Picking inside the gap selects the ground underneath.");
    expect(ecm::raycastFloor(prepared, {5, 5, 1}, {0, 0, 1}, hit) && std::abs(hit.z - 3) < 1e-6,
           "Upward picking selects the closest positive floor hit.");
}

Scene stairs()
{
    Scene scene;
    scene.floor(0, 0, 18, 10, 0);
    scene.floor(10, 2, 17, 8, 3);
    for (int i = 0; i < 12; ++i)
    {
        const double x = 4 + i * 0.5, height = (i + 1) * 0.25;
        scene.floor(x, 3, x + 0.5, 7, height);
        scene.quad({x, 3, height - 0.25}, {x, 7, height - 0.25}, {x, 7, height}, {x, 3, height});
    }
    return scene;
}

void connectedStairs()
{
    const auto prepared = ecm::prepare(stairs().mesh, config());
    const auto map = ecm::build(prepared, {});
    expect(map.stats.layerCount >= 2, "A platform above walkable ground has multiple navigation layers.");
    const ecm::Vec3 lower{2, 5, 0}, upper{14, 5, 3};
    for (const auto method : {ecm::SmoothingMethod::Corridor, ecm::SmoothingMethod::NeighborAverage})
        for (const bool smooth : {false, true})
        {
            ecm::PathSettings settings;
            settings.actorRadius = 0.2;
            settings.sampleSpacing = 0.13;
            settings.smooth = smooth;
            settings.smoothingMethod = method;
            ecm::Path path;
            expect(ecm::findPath(map, lower, upper, path, settings), "A route climbs the stairs to the platform.");
            checkPath(path, lower, upper, settings);
            bool usedStairs = false;
            for (const auto &p : path.points)
            {
                if (p.z > 0.4 && p.z < 2.7)
                {
                    usedStairs = true;
                    expect(p.x >= 3.8 && p.x <= 10.2 && p.y >= 2.8 && p.y <= 7.2,
                           "Elevation changes follow the stair footprint.");
                }
                if (p.z > 2.8)
                    expect(p.x >= 9.2 && p.x <= 17.2 && p.y >= 1.8 && p.y <= 8.2,
                           "The upper route stays on the stairs or platform.");
            }
            expect(usedStairs, "The route does not teleport from ground to platform.");
            expect(path.startRetraction.edge < map.edges.size() && path.goalRetraction.edge < map.edges.size(),
                   "Layer-changing routes keep valid endpoint retractions.");
            // Every leg is a chart ECM path, not a walk through voxel cell centers.
            std::size_t sharpTurns = 0;
            for (std::size_t i = 2; i < path.points.size(); ++i)
            {
                const auto &a = path.points[i - 2], &b = path.points[i - 1], &c = path.points[i];
                const double ux = b.x - a.x, uy = b.y - a.y, vx = c.x - b.x, vy = c.y - b.y;
                const double lu = std::hypot(ux, uy), lv = std::hypot(vx, vy);
                if (lu > 1e-6 && lv > 1e-6 && (ux * vx + uy * vy) / (lu * lv) < std::cos(0.5))
                    ++sharpTurns;
            }
            // Only the endpoint connectors may bend sharply onto the axis.
            expect(sharpTurns <= 4, "Layer-changing routes have no grid zigzag.");
            expect(ecm::findPath(map, upper, lower, path, settings), "The same stair connection works downward.");
            checkPath(path, upper, lower, settings);
            const ecm::Vec3 below{14, 5, 0};
            expect(ecm::findPath(map, below, upper, path, settings),
                   "Coincident horizontal endpoints on connected floors take the stairs.");
            checkPath(path, below, upper, settings);
            expect(path.length > 12, "Stacked endpoints cannot become a vertical shortcut.");
        }

    auto blocked = config();
    blocked.maxStepHeight = 0.1;
    const auto unconnected = ecm::build(stairs().mesh, blocked);
    ecm::Path path;
    expect(!ecm::findPath(unconnected, lower, upper, path), "An excessive riser prevents inter-floor travel.");
    ecm::PathSettings clearance;
    clearance.actorRadius = 0.6;
    clearance.smooth = true;
    expect(ecm::findPath(map, lower, upper, path, clearance),
           "A finite-radius disk crosses an open layer seam without treating it as a wall.");
    clearance.actorRadius = 2.1;
    expect(!ecm::findPath(map, {2.5, 5, 0}, upper, path, clearance),
           "A disk wider than the staircase cannot cross the same connection.");
    ecm::PathSettings budget;
    budget.maxPoints = 3;
    bool rejected = false;
    try
    {
        ecm::findPath(map, lower, upper, path, budget);
    }
    catch (const std::length_error &)
    {
        rejected = true;
    }
    expect(rejected, "The layered route honors maxPoints.");
}

void tightLandingStairs()
{
    auto scene = stairs();
    for (auto &p : scene.mesh.vertices)
        p.y = 5 + (p.y - 5) * 0.175; // 0.7 m stairs and a 1.05 m landing
    const ecm::Vec3 start{2, 5, 0}, goal{14, 5, 3};
    for (const double cellSize : {0.1, 0.05})
    {
        auto settings = config();
        settings.cellSize = cellSize;
        const auto map = ecm::build(scene.mesh, settings);
        for (int mode = 0; mode < 3; ++mode)
        {
            ecm::PathSettings query;
            query.actorRadius = 0.3;
            query.smooth = mode != 0;
            query.smoothingMethod = mode == 2 ? ecm::SmoothingMethod::NeighborAverage :
                                               ecm::SmoothingMethod::Corridor;
            ecm::Path path;
            expect(ecm::findPath(map, goal, goal, path, query),
                   "Chart cuts must not remove valid clearance on the narrow upper landing.");
            const ecm::Vec3 seam{7.25, 5, 1.75};
            expect(ecm::findPath(map, seam, seam, path, query),
                   "An endpoint at a chart seam can use a wider overlapping chart.");
            expect(ecm::findPath(map, start, seam, path, query) &&
                       ecm::findPath(map, seam, goal, path, query),
                   "The stair seam supports routes from both floors.");
            ecm::Retraction retraction;
            expect(ecm::retractPoint(map, seam, retraction, query.actorRadius) &&
                       std::abs(retraction.position.z - seam.z) < 0.3,
                   "A seam endpoint retracts on the correct physical stair surface.");
            for (const bool reverse : {false, true})
            {
                const auto a = reverse ? goal : start, b = reverse ? start : goal;
                expect(ecm::findPath(map, a, b, path, query), "A 0.6 m actor fits the 0.7 m stairs.");
                checkPath(path, a, b, query);
            }
            query.actorRadius = 0.45;
            expect(ecm::findPath(map, goal, goal, path, query), "The larger actor fits on the landing.");
            expect(!ecm::findPath(map, start, goal, path, query), "A 0.9 m actor cannot fit the 0.7 m stairs.");
        }
    }
}

void stackedAreaPermissions()
{
    Scene marker;
    marker.floor(0, 0, 10, 10, 3);
    const auto prepared = ecm::prepare(stacked().mesh, config(), {{7, marker.mesh}});
    const auto map = ecm::build(prepared, {-1});
    ecm::Path path;
    ecm::PathSettings settings;
    settings.actorRadius = 0.2;
    expect(ecm::findPath(map, {2, 2, 0}, {8, 8, 0}, path, settings),
           "A forbidden marker on the upper floor leaves the ground below usable.");
    expect(!ecm::findPath(map, {2, 2, 3}, {8, 8, 3}, path, settings),
           "Forbidden upper-floor endpoints cannot fall through to an allowed lower floor.");
    ecm::MapCache cache(prepared);
    const auto open = cache.request({1}).get();
    const auto forbidden = cache.request({-1}).get();
    expect(open->stats.layerCount == forbidden->stats.layerCount,
           "Permission variants preserve physical navigation layer identities.");
    expect(ecm::findPath(*open, {2, 2, 3}, {8, 8, 3}, path, settings),
           "An allowed cached variant retains the upper floor.");
    expect(!ecm::findPath(*forbidden, {2, 2, 3}, {8, 8, 3}, path, settings),
           "A forbidden cached variant blocks only its associated floor.");
    expect(cache.request({5}).get() == open, "Positive weights reuse the same multi-floor permission map.");
}

void incompatibleNeighbors()
{
    Scene scene;
    scene.floor(0, 0, 4, 6, 0);
    scene.floor(4, 0, 8, 6, 0.8);
    const auto map = ecm::build(scene.mesh, config());
    ecm::Path path;
    expect(!ecm::findPath(map, {2, 3, 0}, {6, 3, 0.8}, path),
           "Adjacent footprints cannot bridge an excessive height discontinuity.");

    auto lowCeiling = config();
    Scene gap;
    gap.floor(0, 0, 8, 8, 0);
    gap.floor(0, 0, 8, 8, 1.4);
    const auto prepared = ecm::prepare(gap.mesh, lowCeiling);
    ecm::Vec3 hit;
    expect(!ecm::raycastFloor(prepared, {4, 4, 1}, {0, 0, -1}, hit),
           "A lower surface without actor headroom is not retained as a walkable floor.");
}

void layeredBoundaryClearance()
{
    Scene marker;
    marker.floor(4.8, 0, 5.2, 10, 3);
    const auto prepared = ecm::prepare(stacked().mesh, config(), {{12, marker.mesh}});
    const auto map = ecm::build(prepared, {-1});
    ecm::Path path;
    ecm::PathSettings query;
    query.smooth = true;
    query.actorRadius = 0.25;
    expect(ecm::findPath(map, {2, 5, 0}, {8, 5, 0}, path, query),
           "A projected forbidden boundary on another floor cannot block the lower route.");
    expect(!ecm::findPath(map, {2, 5, 3}, {8, 5, 3}, path, query),
           "The upper forbidden strip still disconnects its own floor.");
    expect(!ecm::findPath(map, {0.15, 5, 0}, {8, 5, 0}, path, query),
           "Clearance checks remain exact near the physical floor edge.");

    Scene entry;
    entry.floor(3.6, 2.6, 4.65, 7.4, 0.25);
    const auto stairScene = ecm::prepare(stairs().mesh, config(), {{13, entry.mesh}});
    const auto open = ecm::build(stairScene, {1});
    const auto blocked = ecm::build(stairScene, {-1});
    expect(ecm::findPath(open, {2, 5, 0}, {14, 5, 3}, path, query),
           "The unrestricted stair entrance supports an inter-floor route.");
    expect(!ecm::findPath(blocked, {2, 5, 0}, {14, 5, 3}, path, query),
           "Forbidding the stair entrance prevents inter-floor travel.");
}

void sharedRoutingPreparation()
{
    auto buildSettings = config();
    buildSettings.cellSize = 0.2;
    const auto map = ecm::build(stairs().mesh, buildSettings);
    ecm::preparePathQueries(map, 0.2);
    const auto query = [&](double radius) {
        ecm::PathSettings settings;
        settings.actorRadius = radius;
        settings.smooth = true;
        ecm::Path path;
        return ecm::findPath(map, {2, 5, 0}, {14, 5, 3}, path, settings);
    };
    auto first = std::async(std::launch::async, [&] { return query(0.2); });
    auto second = std::async(std::launch::async, [&] { return query(0.2); });
    expect(first.get() && second.get(), "Concurrent actors share prepared routing without mutable query state.");
    auto warm = std::async(std::launch::async, [&] { ecm::preparePathQueries(map, 0.25); });
    auto cold = std::async(std::launch::async, [&] { return query(0.25); });
    warm.get();
    expect(cold.get(), "Concurrent preparation and a first query share the same radius cache safely.");
    const auto copy = map;
    ecm::preparePathQueries(copy, 0.6);
    expect(query(0.6) && query(0.2), "Map copies share additional radius preparations without changing existing routes.");
    bool rejected = false;
    try { ecm::preparePathQueries(map, -0.1); }
    catch (const std::invalid_argument &) { rejected = true; }
    expect(rejected, "Routing preparation validates actor radii.");
}

void slopedSubcellArea()
{
    // This tiny marker touches the corner of the cell centered at (2.05,2.05).
    // Extrapolating its steep plane to that center gives z=-1.9, which would
    // incorrectly forbid the ground. Every point on the marker is near z=3.
    ecm::TriangleMesh marker{{{2.099, 2.099, 3}, {2.100, 2.099, 3.1}, {2.099, 2.100, 3}}, {0, 1, 2}};
    const auto prepared = ecm::prepare(stacked().mesh, config(), {{9, marker}});
    const auto map = ecm::build(prepared, {-1});
    ecm::Path path;
    expect(ecm::findPath(map, {2.05, 2.05, 0}, {1.5, 2.05, 0}, path),
           "A sloped subcell upper-floor marker cannot project its plane onto the ground.");
    expect(!ecm::findPath(map, {2.05, 2.05, 3}, {1.5, 2.05, 3}, path),
           "The touched upper-floor cell remains conservatively forbidden.");
}

void yUpCentimeters()
{
    auto scene = stairs();
    for (auto &p : scene.mesh.vertices)
        p = {p.x * 100, p.z * 100, -p.y * 100};
    auto settings = config();
    settings.up = ecm::UpAxis::Y;
    settings.metersPerUnit = 0.01;
    const auto map = ecm::build(scene.mesh, settings);
    const ecm::Vec3 start{200, 0, -500}, goal{1400, 300, -500};
    ecm::PathSettings query;
    query.actorRadius = 0.2;
    query.smooth = true;
    ecm::Path path;
    expect(ecm::findPath(map, start, goal, path, query), "Y-up centimeter stairs connect the same floors.");
    checkPath(path, start, goal, query, 0.01);
}
} // namespace

int main()
{
    try
    {
        disconnectedFloors();
        connectedStairs();
        tightLandingStairs();
        stackedAreaPermissions();
        slopedSubcellArea();
        incompatibleNeighbors();
        layeredBoundaryClearance();
        sharedRoutingPreparation();
        yUpCentimeters();
        std::puts("Multi-floor ECM tests passed.");
        return 0;
    }
    catch (const std::exception &error)
    {
        std::fprintf(stderr, "Multi-floor ECM tests failed: %s\n", error.what());
        return 1;
    }
}
