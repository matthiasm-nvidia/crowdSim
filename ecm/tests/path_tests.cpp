#include <algorithm>
#include <cmath>
#include <cstdio>
#include <ecm/Ecm.h>
#include <limits>
#include <stdexcept>
#include "../src/MotionClearance.h"

namespace
{
void expect(bool condition, const char *message)
{
    if (!condition)
        throw std::runtime_error(message);
}
template <typename F> void rejects(F action)
{
    bool rejected = false;
    try
    {
        action();
    }
    catch (const std::invalid_argument &)
    {
        rejected = true;
    }
    expect(rejected, "Invalid path settings must be rejected.");
}
ecm::TriangleMesh rectangle(double x0, double y0, double x1, double y1)
{
    return {{{x0, y0, 0}, {x1, y0, 0}, {x1, y1, 0}, {x0, y1, 0}}, {0, 1, 2, 0, 2, 3}};
}
ecm::BuildSettings config()
{
    ecm::BuildSettings s;
    s.up = ecm::UpAxis::Z;
    s.cellSize = 0.05;
    return s;
}
double distance(ecm::Vec3 a, ecm::Vec3 b)
{
    return std::hypot(std::hypot(a.x - b.x, a.y - b.y), a.z - b.z);
}
void consistent(const ecm::Map &map, const ecm::Path &path, double spacing)
{
    expect(!path.points.empty(), "A successful path has points.");
    const bool smoothed = path.startOnAxisIndex == std::size_t(-1);
    if (smoothed)
        expect(path.goalOnAxisIndex == std::size_t(-1), "Smoothed routes do not publish axis indices.");
    else
        expect(path.startOnAxisIndex <= path.goalOnAxisIndex && path.goalOnAxisIndex < path.points.size(),
               "A' and B' occur in route order.");
    double length = 0;
    for (std::size_t i = 1; i < path.points.size(); ++i)
    {
        const double segment = distance(path.points[i - 1], path.points[i]) * map.settings.metersPerUnit;
        expect(segment <= spacing + 1e-8, "Output spacing is bounded, including connectors and bends.");
        length += segment;
    }
    expect(std::abs(length - path.length) < 1e-7, "Reported length matches the returned polyline.");
    if (!smoothed && path.startRetraction.edge != uint32_t(-1))
    {
        expect(distance(path.points[path.startOnAxisIndex], path.startRetraction.position) < 1e-7,
               "Output preserves the start retraction.");
        expect(distance(path.points[path.goalOnAxisIndex], path.goalRetraction.position) < 1e-7,
               "Output preserves the goal retraction.");
    }
}
void openRoom()
{
    const auto map = ecm::build(rectangle(0, 0, 10, 10), config());
    // Nearest wall is y=0: the retraction ray is vertical. A nearest-axis snap
    // would instead project (2,1) orthogonally onto the x=y diagonal at (1.5,1.5).
    ecm::Retraction r;
    expect(ecm::retractPoint(map, {2, 1, 0}, r), "Interior point retracts.");
    expect(std::abs(r.nearestObstacle.x - 2) < 1e-7 && std::abs(r.nearestObstacle.y) < 0.06,
           "Retraction starts from the nearest wall point.");
    expect(std::abs(r.position.x - 2) < 1e-7 && std::abs(r.position.y - 2) < 0.08,
           "Retraction follows the obstacle ray, not nearest-axis snapping.");
    ecm::Path path;
    ecm::PathSettings settings;
    settings.sampleSpacing = 0.13;
    settings.actorRadius = 0.3;
    expect(ecm::findPath(map, {2, 1, 0}, {8, 9, 0}, path, settings), "Open room route exists.");
    consistent(map, path, settings.sampleSpacing);
    expect(distance(path.points.front(), {2, 1, 0}) < 1e-7 && distance(path.points.back(), {8, 9, 0}) < 1e-7,
           "Route starts at A and ends at B.");
    expect(path.length > distance(path.points.front(), path.points.back()) + 0.25,
           "First implementation follows the medial axis instead of shortcutting A to B.");
    // Both attachments lie inside one dead-end edge. Its zero-clearance wall endpoint
    // must not prevent a route between the usable interior attachment points.
    expect(ecm::findPath(map, {2, 1, 0}, {3, 1, 0}, path, settings), "Same-edge partial route exists.");
    expect(path.startRetraction.edge == path.goalRetraction.edge, "Attachments share an edge.");
    expect(path.length < 5, "Same-edge route uses the interval between attachments.");
    consistent(map, path, settings.sampleSpacing);
    expect(ecm::findPath(map, {3, 1, 0}, {2, 1, 0}, path, settings), "Reversed same-edge query works.");
    consistent(map, path, settings.sampleSpacing);
    expect(ecm::findPath(map, {5, 5, 0}, {8, 9, 0}, path, settings), "A graph-junction endpoint works.");
    consistent(map, path, settings.sampleSpacing);
    expect(ecm::findPath(map, {2, 1, 0}, {1, 2, 0}, path, settings), "Coincident retractions work.");
    expect(distance(path.startRetraction.position, path.goalRetraction.position) < 0.1,
           "The symmetric queries retract to the same diagonal point.");
    expect(ecm::findPath(map, {2, 1, 0}, {2, 1, 8}, path, settings), "Coincident projected endpoints work.");
    expect(path.points.size() == 1 && path.length == 0, "Identical floor locations return a zero-length path.");
}
void areasAndClearance()
{
    const auto floor = rectangle(0, 0, 12, 10);
    const auto prepared = ecm::prepare(floor, config(), {{1, rectangle(5, 3, 7, 7)}});
    const auto map = ecm::build(prepared, {-1});
    ecm::Path path;
    ecm::PathSettings settings;
    settings.sampleSpacing = 0.1;
    settings.actorRadius = 0.35;
    expect(ecm::findPath(map, {2, 5, 0}, {10, 5, 0}, path, settings), "A route bypasses a forbidden island.");
    consistent(map, path, settings.sampleSpacing);
    for (auto p : path.points)
    {
        const double dx = std::max({5 - p.x, 0.0, p.x - 7}), dy = std::max({3 - p.y, 0.0, p.y - 7});
        expect(std::hypot(dx, dy) >= settings.actorRadius - 1e-7, "Every sample respects forbidden-area clearance.");
    }
    expect(!ecm::findPath(map, {6, 5, 0}, {10, 5, 0}, path, settings), "Forbidden start is rejected.");
    expect(path.points.empty(), "Failed queries clear an earlier successful path.");
    expect(!ecm::findPath(map, {2, 5, 0}, {6, 5, 0}, path, settings), "Forbidden goal is rejected.");
    const auto divided = ecm::build(ecm::prepare(floor, config(), {{1, rectangle(5, -1, 7, 11)}}), {-1});
    expect(!ecm::findPath(divided, {2, 5, 0}, {10, 5, 0}, path, settings), "Disconnected components return no path.");
    expect(ecm::findPath(divided, {1, 2, 0}, {3, 8, 0}, path, settings), "Queries within a retained component work.");
    settings.actorRadius = 2;
    expect(!ecm::findPath(map, {2, 5, 0}, {10, 5, 0}, path, settings), "A radius too large for the route is rejected.");
    settings.actorRadius = 0;
    expect(!ecm::findPath(map, {-1, 5, 0}, {10, 5, 0}, path, settings), "Outside start is rejected.");
    expect(!ecm::findPath(map, {0, 5, 0}, {10, 5, 0}, path, settings), "Boundary start is rejected.");
    expect(!ecm::findPath(map, {NAN, 5, 0}, {10, 5, 0}, path, settings), "Nonfinite endpoint is rejected.");
    expect(!ecm::findPath(ecm::Map{}, {1, 1, 0}, {2, 2, 0}, path), "An empty map returns no path.");
}
void unitsAndSampling()
{
    auto floor = rectangle(0, 0, 1000, 1000);
    for (auto &p : floor.vertices)
        p = {p.x, 0, p.y};
    auto s = config();
    s.up = ecm::UpAxis::Y;
    s.metersPerUnit = 0.01;
    const auto map = ecm::build(floor, s);
    ecm::Path path;
    ecm::PathSettings settings;
    settings.sampleSpacing = 0.07;
    settings.actorRadius = 0.2;
    expect(ecm::findPath(map, {200, 50, 100}, {800, 50, 900}, path, settings), "Y-up centimeter queries work.");
    consistent(map, path, settings.sampleSpacing);
    expect(path.points.front().y == 0 && path.points.back().y == 0, "Endpoints project onto the prepared floor.");
    settings.smooth = true;
    settings.smoothingMethod = ecm::SmoothingMethod::NeighborAverage;
    expect(ecm::findPath(map, {200, 50, 100}, {800, 50, 900}, path, settings), "Y-up centimeter averaging works.");
    consistent(map, path, settings.sampleSpacing);
    expect(path.points.front().y == 0 && path.points.back().y == 0, "Averaging projects onto the floor.");
    settings.smooth = false;
    for (double bad : {0.0, -1.0, std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()})
    {
        settings.sampleSpacing = bad;
        rejects([&] { ecm::findPath(map, {200, 0, 100}, {800, 0, 900}, path, settings); });
    }
    settings.sampleSpacing = 0.1;
    settings.actorRadius = -1;
    rejects([&] { ecm::findPath(map, {200, 0, 100}, {800, 0, 900}, path, settings); });
    settings.actorRadius = 0;
    settings.maxPoints = 3;
    bool limited = false;
    try
    {
        ecm::findPath(map, {200, 0, 100}, {800, 0, 900}, path, settings);
    }
    catch (const std::length_error &)
    {
        limited = true;
    }
    expect(limited && path.points.empty(), "An excessive sampling request fails without publishing a partial path.");
}
void smoothRoutes()
{
    const auto room = ecm::build(rectangle(0, 0, 10, 10), config());
    ecm::PathSettings settings;
    settings.actorRadius = 0.3;
    settings.smooth = true;
    settings.sampleSpacing = 0.17;
    ecm::Path path;
    expect(ecm::findPath(room, {2, 1, 0}, {8, 9, 0}, path, settings), "A smooth open-room route exists.");
    consistent(room, path, settings.sampleSpacing);
    expect(path.length < 10.15, "Corridor shortening removes the open-room axis detour.");
    expect(distance(path.points.front(), {2, 1, 0}) < 1e-7 && distance(path.points.back(), {8, 9, 0}) < 1e-7,
           "Smoothing keeps the requested endpoints.");

    const auto map = ecm::build(ecm::prepare(rectangle(0, 0, 12, 10), config(),
        {{1, rectangle(5, 3, 7, 7)}}), {-1});
    ecm::Path axis;
    settings.smooth = false;
    expect(ecm::findPath(map, {2, 5, 0}, {10, 5, 0}, axis, settings), "Reference axis path exists.");
    settings.smooth = true;
    settings.wallClearance = 0.5;
    for (double spacing : {0.07, 20.0})
    {
        settings.sampleSpacing = spacing;
        expect(ecm::findPath(map, {2, 5, 0}, {10, 5, 0}, path, settings), "Smooth forbidden-area bypass exists.");
        consistent(map, path, settings.sampleSpacing);
        std::printf("Smooth bypass: %.3f m versus %.3f m axis, %zu samples\n", path.length, axis.length, path.points.size());
        expect(path.length < axis.length - 0.25, "The smooth bypass shortens the axis route.");
        double maxTurn = 0;
        for (std::size_t i = 1; i < path.points.size(); ++i)
        {
            // Independently sample every returned segment, including coarse queries.
            for (int j = 0; j <= 20; ++j)
            {
                const double t = double(j) / 20;
                const auto a = path.points[i - 1], b = path.points[i];
                const double x = a.x + (b.x - a.x) * t, y = a.y + (b.y - a.y) * t;
                const double dx = std::max({5 - x, 0.0, x - 7}), dy = std::max({3 - y, 0.0, y - 7});
                expect(std::hypot(dx, dy) >= settings.actorRadius + settings.wallClearance - 0.02,
                       "The full bypass keeps its preferred island clearance.");
                expect(x >= settings.actorRadius && x <= 12 - settings.actorRadius &&
                       y >= settings.actorRadius && y <= 10 - settings.actorRadius,
                       "Smoothing stays inside the physical room with actor clearance.");
            }
            if (i + 1 < path.points.size())
            {
                const auto a = path.points[i - 1], b = path.points[i], c = path.points[i + 1];
                const double ab = distance(a, b), bc = distance(b, c);
                if (ab > 1e-7 && bc > 1e-7)
                    maxTurn = std::max(maxTurn, std::acos(std::clamp(
                        ((b.x - a.x) * (c.x - b.x) + (b.y - a.y) * (c.y - b.y)) / (ab * bc), -1.0, 1.0)));
            }
        }
        std::printf("Maximum smooth bypass turn: %.3f radians\n", maxTurn);
        expect(maxTurn < 0.45, "Rounded bends avoid sharp axis corners, even with coarse requested output.");
    }
    settings.sampleSpacing = 0.1;
    settings.wallClearance = 10;
    const auto narrow = ecm::build(rectangle(0, 0, 10, 2), config());
    expect(ecm::findPath(narrow, {1, 1, 0}, {9, 1, 0}, path, settings),
           "A preferred margin larger than a passage does not reject a physically fitting actor.");
    consistent(narrow, path, settings.sampleSpacing);
    settings.actorRadius = 1.1;
    expect(!ecm::findPath(narrow, {1, 1, 0}, {9, 1, 0}, path, settings) && path.points.empty(),
           "The mandatory actor radius is never relaxed.");
    settings.actorRadius = 0.3;
    settings.wallClearance = 0;
    settings.turnRadius = 0;
    expect(ecm::findPath(map, {2, 5, 0}, {10, 5, 0}, path, settings), "Zero extra margin/rounding is supported.");
    consistent(map, path, settings.sampleSpacing);
    for (double bad : {-1.0, double(INFINITY), double(NAN)})
    {
        settings.wallClearance = bad;
        rejects([&] { ecm::findPath(room, {2, 1, 0}, {8, 9, 0}, path, settings); });
        settings.wallClearance = 0.3;
        settings.turnRadius = bad;
        rejects([&] { ecm::findPath(room, {2, 1, 0}, {8, 9, 0}, path, settings); });
        settings.turnRadius = 0.75;
    }
    settings.maxPoints = 5;
    bool limited = false;
    try { ecm::findPath(map, {2, 5, 0}, {10, 5, 0}, path, settings); }
    catch (const std::length_error &) { limited = true; }
    expect(limited && path.points.empty(), "Smooth paths respect the budget without publishing partial output.");

    auto floor = rectangle(0, 0, 1000, 1000);
    for (auto &p : floor.vertices)
        p = {p.x, 0, p.y};
    auto build = config();
    build.up = ecm::UpAxis::Y;
    build.metersPerUnit = 0.01;
    const auto centimeters = ecm::build(floor, build);
    settings.maxPoints = 1000000;
    expect(ecm::findPath(centimeters, {200, 50, 100}, {800, 50, 900}, path, settings),
           "Smooth paths support Y-up centimeter stages.");
    consistent(centimeters, path, settings.sampleSpacing);
    expect(path.length < 10.15 && path.points.front().y == 0 && path.points.back().y == 0,
           "Smoothing uses meters and projects onto the floor.");

    // An L-shaped floor: the missing upper-right quadrant is an obstacle.
    auto lFloor = rectangle(0, 0, 8, 2);
    const auto leg = rectangle(0, 2, 2, 8);
    const auto offset = uint32_t(lFloor.vertices.size());
    lFloor.vertices.insert(lFloor.vertices.end(), leg.vertices.begin(), leg.vertices.end());
    for (auto index : leg.indices)
        lFloor.indices.push_back(offset + index);
    const auto elbow = ecm::build(lFloor, config());
    settings.wallClearance = 0;
    settings.sampleSpacing = 20;
    expect(ecm::findPath(elbow, {1, 7, 0}, {7, 1, 0}, path, settings), "A smooth L-shaped corridor route exists.");
    consistent(elbow, path, settings.sampleSpacing);
    for (std::size_t i = 1; i < path.points.size(); ++i)
        for (int j = 0; j <= 20; ++j)
        {
            const double t = double(j) / 20;
            const auto a = path.points[i - 1], b = path.points[i];
            const double x = a.x + (b.x - a.x) * t, y = a.y + (b.y - a.y) * t;
            expect(std::hypot(std::max(2 - x, 0.0), std::max(2 - y, 0.0)) >= settings.actorRadius - 0.01,
                   "Even without an extra margin, coarse output cannot cut through the inside corner.");
        }

    auto slope = rectangle(0, 0, 10, 10);
    for (auto &p : slope.vertices)
        p.z = p.x * 0.1;
    const auto sloped = ecm::build(slope, config());
    settings.sampleSpacing = 0.1;
    expect(ecm::findPath(sloped, {2, 1, 50}, {8, 9, 50}, path, settings), "Smooth sloped-floor route exists.");
    consistent(sloped, path, settings.sampleSpacing);
    for (auto p : path.points)
        expect(std::abs(p.z - p.x * 0.1) < 0.03, "Smoothed samples follow floor heights, not a flat shortcut.");
}
void indexedContainment()
{
    ecm::Map map;map.settings=config();
    const auto box=[&](double x0,double y0,double x1,double y1) {
        map.boundary.push_back({{x0,y0,0},{x1,y0,0},{x1,y1,0},{x0,y1,0}});
    };
    box(0,0,40,40);
    for(int y=0;y<8;++y)for(int x=0;x<8;++x)box(1+x*5,1+y*5,3+x*5,3+y*5);
    box(1.5,1.5,2.5,2.5); // A walkable island nested inside a hole.
    map.boundary.push_back({{42,0,0},{46,4,0},{42,8,0}}); // A disjoint slanted region.
    const auto reference=[&](ecm::Vec3 p) {
        bool inside=false;
        for(const auto &loop:map.boundary)for(std::size_t i=0,j=loop.size()-1;i<loop.size();j=i++)
        {
            const auto a=loop[j],b=loop[i];
            if((a.y>p.y)!=(b.y>p.y)&&p.x<a.x+(p.y-a.y)*(b.x-a.x)/(b.y-a.y))inside=!inside;
            const double dx=b.x-a.x,dy=b.y-a.y;
            const double t=std::clamp(((p.x-a.x)*dx+(p.y-a.y)*dy)/(dx*dx+dy*dy),0.0,1.0);
            if(std::hypot(p.x-a.x-t*dx,p.y-a.y-t*dy)<.05)return false;
        }
        return inside;
    };
    for(bool yUp:{false,true})
    {
        auto queryMap=map;
        if(yUp)
        {
            queryMap.settings.up=ecm::UpAxis::Y;queryMap.settings.metersPerUnit=.01;
            for(auto &loop:queryMap.boundary)for(auto &p:loop)p={p.x*100,0,p.y*100};
        }
        const auto index=ecm::detail::motionIndex(queryMap);
        for(int y=-2;y<=82;++y)for(int x=-2;x<=94;++x)
        {
            const ecm::Vec3 p{x*.5,y*.5,0};
            const auto point=yUp?ecm::Vec3{p.x*100,0,p.y*100}:p;
            expect(ecm::detail::motionClear(index,queryMap.settings,point,point,.05)==reference(p),
                   "Indexed containment preserves holes, nested islands, disjoint regions and vertex-height ray crossings.");
        }
    }
}
void closedAxisCycle()
{
    // A junction-free cycle is a self-loop edge. The shortest route here crosses
    // the stored edge's beginning/end seam, rather than traversing its long side.
    ecm::Map map;
    map.settings = config();
    map.boundary = {{{0, 0, 0}, {10, 0, 0}, {10, 10, 0}, {0, 10, 0}}, {{4, 4, 0}, {4, 6, 0}, {6, 6, 0}, {6, 4, 0}}};
    map.vertices.push_back({{2, 2, 0}, 2, {0}});
    ecm::Edge edge;
    for (const auto p : std::vector<ecm::Vec3>{{2, 2, 0}, {8, 2, 0}, {8, 8, 0}, {2, 8, 0}, {2, 2, 0}})
    {
        ecm::Sample sample;
        sample.position = p;
        edge.samples.push_back(sample);
    }
    map.edges.push_back(edge);
    ecm::Path path;
    ecm::PathSettings settings;
    settings.actorRadius = 0.2;
    settings.sampleSpacing = 20; // coarse output must still preserve the corner
    expect(ecm::findPath(map, {1, 3, 0}, {3, 1, 0}, path, settings), "Closed-cycle route exists.");
    expect(std::abs(path.length - 4) < 1e-7, "A* takes the short wraparound interval on a cycle.");
    expect(
        std::any_of(path.points.begin(), path.points.end(), [](ecm::Vec3 p) { return distance(p, {2, 2, 0}) < 1e-7; }),
        "Even coarse output retains the medial-axis bend.");
    consistent(map, path, settings.sampleSpacing);
}
void noSmoothingBacktracking()
{
    // Connector directions can turn sharply relative to the axis near the goal.
    // Overlapping disks do not form an ordered funnel: their chords can reverse.
    const auto map = ecm::build(rectangle(0, 0, 20, 16), config());
    ecm::PathSettings settings;
    settings.actorRadius = 0.3;
    for (auto start : std::vector<ecm::Vec3>{{5, 1, 0}, {2, 3, 0}, {18, 2, 0}})
        for (auto goal : std::vector<ecm::Vec3>{{12, 10, 0}, {14, 8, 0}, {8, 11, 0}, {12, 5, 0}})
        {
            ecm::Path axis, smooth;
            settings.smooth = false;
            expect(ecm::findPath(map, start, goal, axis, settings), "Reference route exists.");
            settings.smooth = true;
            expect(ecm::findPath(map, start, goal, smooth, settings), "Smooth connector-turn route exists.");
            std::printf("Connector turn (%.0f,%.0f) -> (%.0f,%.0f): %.3f axis, %.3f smooth\n",
                start.x, start.y, goal.x, goal.y, axis.length, smooth.length);
            expect(smooth.length <= axis.length + 1e-7, "Smoothing must not add backtracking or length to the axis route.");
            expect(smooth.length <= distance(start, goal) + 0.03,
                   "These unobstructed connector-turn cases should yield almost straight routes.");
            for (std::size_t i = 1; i < smooth.points.size(); ++i)
            {
                const auto a = smooth.points[i - 1], b = smooth.points[i];
                expect((b.x - a.x) * (goal.x - start.x) + (b.y - a.y) * (goal.y - start.y) >= -1e-7,
                       "An unobstructed smooth route must not reverse toward its start.");
            }
        }
}
void neighborAveraging()
{
    const auto room = ecm::build(rectangle(0, 0, 10, 10), config());
    ecm::PathSettings settings;
    settings.actorRadius = 0.3;
    settings.smooth = true;
    settings.smoothingMethod = ecm::SmoothingMethod::NeighborAverage;
    settings.averagingIterations = 0;
    ecm::Path initial, path;
    expect(ecm::findPath(room, {2, 1, 0}, {8, 9, 0}, initial, settings), "Zero averaging iterations is supported.");
    settings.averagingIterations = 200;
    for (double relaxation : {0.5, 1.0, 1.5, 2.0})
    {
        settings.averagingRelaxation = relaxation;
        expect(ecm::findPath(room, {2, 1, 0}, {8, 9, 0}, path, settings), "Relaxed averaging route exists.");
        consistent(room, path, settings.sampleSpacing);
        expect(distance(path.points.front(), {2, 1, 0}) < 1e-7 && distance(path.points.back(), {8, 9, 0}) < 1e-7,
               "Averaging keeps both endpoints fixed.");
        expect(path.length < initial.length - 0.2, "Repeated neighbor averaging shrinks the path.");
        std::printf("Averaging omega %.1f: %.3f m (initial %.3f m)\n", relaxation, path.length, initial.length);
    }
    const auto map = ecm::build(ecm::prepare(rectangle(0, 0, 12, 10), config(),
        {{1, rectangle(5, 3, 7, 7)}}), {-1});
    settings.wallClearance = 0.5;
    settings.sampleSpacing = 20;
    expect(ecm::findPath(map, {2, 5, 0}, {10, 5, 0}, path, settings), "Averaging bypasses a forbidden island.");
    consistent(map, path, settings.sampleSpacing);
    for (std::size_t i = 1; i < path.points.size(); ++i)
        for (int j = 0; j <= 20; ++j)
        {
            const double t = double(j) / 20;
            const auto a = path.points[i - 1], b = path.points[i];
            const double x = a.x + (b.x - a.x) * t, y = a.y + (b.y - a.y) * t;
            const double dx = std::max({5 - x, 0.0, x - 7}), dy = std::max({3 - y, 0.0, y - 7});
            expect(std::hypot(dx, dy) >= settings.actorRadius + settings.wallClearance - 0.01,
                   "Both replacement segments preserve preferred obstacle clearance.");
        }
    const auto narrow = ecm::build(rectangle(0, 0, 10, 2), config());
    settings.wallClearance = 10;
    expect(ecm::findPath(narrow, {1, 1, 0}, {9, 1, 0}, path, settings), "Averaging supports narrow passages.");
    settings.actorRadius = 1.1;
    expect(!ecm::findPath(narrow, {1, 1, 0}, {9, 1, 0}, path, settings), "Averaging never reduces actor radius.");
    settings.actorRadius = 0.3;
    for (double bad : {-1.0, 0.0, 2.1, double(INFINITY), double(NAN)})
    {
        settings.averagingRelaxation = bad;
        rejects([&] { ecm::findPath(room, {2, 1, 0}, {8, 9, 0}, path, settings); });
    }
    settings.averagingRelaxation = 1;
    settings.averagingIterations = 10001;
    rejects([&] { ecm::findPath(room, {2, 1, 0}, {8, 9, 0}, path, settings); });
    settings.averagingIterations = 100;
    for (double bad : {-1.0, 0.0, double(INFINITY), double(NAN)})
    {
        settings.averagingSpacing = bad;
        rejects([&] { ecm::findPath(room, {2, 1, 0}, {8, 9, 0}, path, settings); });
    }
    settings.averagingSpacing = 1e-200;
    bool limited = false;
    try { ecm::findPath(room, {2, 1, 0}, {8, 9, 0}, path, settings); }
    catch (const std::length_error &) { limited = true; }
    expect(limited && path.points.empty(), "Averaging enforces its resampling budget before allocating.");
}
} // namespace
int main()
{
    try
    {
        openRoom();
        areasAndClearance();
        unitsAndSampling();
        indexedContainment();
        closedAxisCycle();
        smoothRoutes();
        noSmoothingBacktracking();
        neighborAveraging();
        std::puts("ECM path tests passed.");
        return 0;
    }
    catch (const std::exception &e)
    {
        std::printf("FAILED: %s\n", e.what());
        return 1;
    }
}
