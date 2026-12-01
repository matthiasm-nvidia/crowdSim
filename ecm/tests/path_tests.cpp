#include <algorithm>
#include <cmath>
#include <cstdio>
#include <ecm/Ecm.h>
#include <limits>
#include <stdexcept>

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
    if (path.startRetraction.edge != uint32_t(-1))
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
} // namespace
int main()
{
    try
    {
        openRoom();
        areasAndClearance();
        unitsAndSampling();
        closedAxisCycle();
        std::puts("ECM path tests passed.");
        return 0;
    }
    catch (const std::exception &e)
    {
        std::printf("FAILED: %s\n", e.what());
        return 1;
    }
}
