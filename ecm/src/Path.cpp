#include "PreparedData.h"
#include "ecm/Ecm.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <queue>
#include <stdexcept>

namespace ecm
{
namespace
{
constexpr double epsilon = 1e-8; // meters
struct Point
{
    double x, y;
};
Point operator+(Point a, Point b)
{
    return {a.x + b.x, a.y + b.y};
}
Point operator-(Point a, Point b)
{
    return {a.x - b.x, a.y - b.y};
}
Point operator*(Point a, double t)
{
    return {a.x * t, a.y * t};
}
double dot(Point a, Point b)
{
    return a.x * b.x + a.y * b.y;
}
double cross(Point a, Point b)
{
    return a.x * b.y - a.y * b.x;
}
Vec3 blend(Vec3 a, Vec3 b, double t)
{
    return {a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t};
}
bool finite(Vec3 p)
{
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}
Point closest(Point p, Point a, Point b)
{
    const auto d = b - a;
    const double d2 = dot(d, d);
    return a + d * (d2 > 0 ? std::clamp(dot(p - a, d) / d2, 0.0, 1.0) : 0.0);
}
double distance2(Point a, Point b)
{
    const auto d = a - b;
    return dot(d, d);
}
struct Box
{
    Point lo{INFINITY, INFINITY}, hi{-INFINITY, -INFINITY};
    void include(Point p)
    {
        lo = {std::min(lo.x, p.x), std::min(lo.y, p.y)};
        hi = {std::max(hi.x, p.x), std::max(hi.y, p.y)};
    }
    bool overlaps(const Box &b) const
    {
        return lo.x <= b.hi.x && b.lo.x <= hi.x && lo.y <= b.hi.y && b.lo.y <= hi.y;
    }
};
double segmentDistance2(Point a, Point b, Point c, Point d)
{
    Box first, second;
    first.include(a);
    first.include(b);
    second.include(c);
    second.include(d);
    const double abC = cross(b - a, c - a), abD = cross(b - a, d - a);
    const double cdA = cross(d - c, a - c), cdB = cross(d - c, b - c);
    const auto opposite = [](double x, double y) { return (x <= 0 && y >= 0) || (x >= 0 && y <= 0); };
    if (first.overlaps(second) && opposite(abC, abD) && opposite(cdA, cdB))
        return 0;
    return std::min({distance2(a, closest(a, c, d)), distance2(b, closest(b, c, d)), distance2(c, closest(c, a, b)),
                     distance2(d, closest(d, a, b))});
}
void validate(const Map &map, double radius)
{
    if (!std::isfinite(radius) || radius < 0)
        throw std::invalid_argument("Path actor radius must be finite and nonnegative.");
    if (!std::isfinite(map.settings.metersPerUnit) || map.settings.metersPerUnit <= 0)
        throw std::invalid_argument("Map scene units must be finite and positive.");
}
} // namespace

namespace detail
{
struct PathQuery
{
    struct Boundary
    {
        Point a, b;
        Box box;
    };
    struct Node
    {
        Box box;
        std::size_t begin = 0, end = 0;
        int left = -1, right = -1;
    };
    const Map &map;
    double units;
    std::vector<Boundary> boundary;
    std::vector<std::vector<Point>> loops;
    std::vector<std::size_t> order;
    std::vector<Node> nodes;

    explicit PathQuery(const Map &source) : map(source), units(map.settings.metersPerUnit)
    {
        for (const auto &loop : map.boundary)
        {
            auto &points = loops.emplace_back();
            for (const auto p : loop)
                points.push_back(plane(p));
            for (std::size_t i = 0; i < points.size(); ++i)
            {
                Boundary segment{points[i], points[(i + 1) % points.size()], {}};
                segment.box.include(segment.a);
                segment.box.include(segment.b);
                boundary.push_back(segment);
            }
        }
        order.resize(boundary.size());
        std::iota(order.begin(), order.end(), std::size_t(0));
        if (!order.empty())
            buildIndex(0, order.size());
    }
    Point plane(Vec3 p) const
    {
        return {p.x * units, (map.settings.up == UpAxis::Z ? p.y : p.z) * units};
    }
    double distance(Vec3 a, Vec3 b) const
    {
        return std::hypot(std::hypot(a.x - b.x, a.y - b.y), a.z - b.z) * units;
    }
    Vec3 lift(Point p, double fallback) const
    {
        double h = fallback;
        if (map.prepared_)
        {
            const auto &grid = map.prepared_->grid;
            const double sampled = grid.heightAt((p.x / units - grid.originU) / grid.cellSize,
                                                 (p.y / units - grid.originV) / grid.cellSize);
            if (std::isfinite(sampled))
                h = sampled;
        }
        return map.settings.up == UpAxis::Z ? Vec3{p.x / units, p.y / units, h} : Vec3{p.x / units, h, p.y / units};
    }
    int buildIndex(std::size_t begin, std::size_t end)
    {
        const auto id = int(nodes.size());
        nodes.push_back({{}, begin, end, -1, -1});
        for (auto i = begin; i < end; ++i)
        {
            nodes[id].box.include(boundary[order[i]].box.lo);
            nodes[id].box.include(boundary[order[i]].box.hi);
        }
        if (end - begin > 8)
        {
            const auto &box = nodes[id].box;
            const bool x = box.hi.x - box.lo.x >= box.hi.y - box.lo.y;
            const auto middle = begin + (end - begin) / 2;
            std::nth_element(
                order.begin() + begin, order.begin() + middle, order.begin() + end, [&](std::size_t a, std::size_t b) {
                    const auto &aa = boundary[a].box, &bb = boundary[b].box;
                    return x ? aa.lo.x + aa.hi.x < bb.lo.x + bb.hi.x : aa.lo.y + aa.hi.y < bb.lo.y + bb.hi.y;
                });
            const int left = buildIndex(begin, middle), right = buildIndex(middle, end);
            nodes[id].left = left;
            nodes[id].right = right;
        }
        return id;
    }
    bool inside(Point p) const
    {
        if (!std::isfinite(p.x) || !std::isfinite(p.y))
            return false;
        bool free = false;
        for (const auto &loop : loops)
            for (std::size_t i = 0, j = loop.size() - 1; i < loop.size(); j = i++)
            {
                const auto a = loop[j], b = loop[i];
                if ((a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) * (b.x - a.x) / (b.y - a.y))
                    free = !free;
            }
        return free;
    }
    bool clearNode(int id, const Box &box, Point a, Point b, double radius) const
    {
        const auto &node = nodes[id];
        if (!node.box.overlaps(box))
            return true;
        if (node.left >= 0)
            return clearNode(node.left, box, a, b, radius) && clearNode(node.right, box, a, b, radius);
        for (auto i = node.begin; i < node.end; ++i)
        {
            const auto &segment = boundary[order[i]];
            if (segment.box.overlaps(box))
            {
                const double d2 = segmentDistance2(a, b, segment.a, segment.b);
                if (d2 <= epsilon * epsilon || d2 + epsilon * epsilon < radius * radius)
                    return false;
            }
        }
        return true;
    }
    bool clear(Point a, Point b, double radius) const
    {
        if (nodes.empty())
            return false;
        Box box;
        box.include(a);
        box.include(b);
        const double margin = radius + epsilon;
        box.lo = box.lo - Point{margin, margin};
        box.hi = box.hi + Point{margin, margin};
        return clearNode(0, box, a, b, radius);
    }
    bool validPoint(Vec3 p, double radius) const
    {
        return finite(p) && inside(plane(p)) && clear(plane(p), plane(p), radius);
    }
    bool retract(Vec3 p, Retraction &result, double radius) const
    {
        const auto q = plane(p);
        if (!validPoint(p, radius) || map.empty())
            return false;
        Point nearest{};
        double nearest2 = INFINITY;
        for (const auto &segment : boundary)
        {
            const auto n = closest(q, segment.a, segment.b);
            const double d2 = distance2(q, n);
            if (d2 < nearest2)
            {
                nearest2 = d2;
                nearest = n;
            }
        }
        if (!std::isfinite(nearest2) || nearest2 <= epsilon * epsilon)
            return false;
        const auto direction = (q - nearest) * (1 / std::sqrt(nearest2));
        double first = INFINITY;
        for (uint32_t edge = 0; edge < map.edges.size(); ++edge)
        {
            const auto &samples = map.edges[edge].samples;
            for (std::size_t i = 1; i < samples.size(); ++i)
            {
                const auto a = plane(samples[i - 1].position), b = plane(samples[i].position);
                const auto d = b - a, offset = a - q;
                const double d2 = dot(d, d);
                if (d2 <= epsilon * epsilon)
                    continue;
                double t, u;
                const double determinant = cross(direction, d);
                if (std::abs(determinant) > 1e-12 * std::sqrt(d2))
                {
                    t = cross(offset, d) / determinant;
                    u = cross(offset, direction) / determinant;
                    if (t < -epsilon || u < -epsilon || u > 1 + epsilon)
                        continue;
                    u = std::clamp(u, 0.0, 1.0);
                }
                else
                {
                    if (std::abs(cross(offset, direction)) > epsilon)
                        continue;
                    const double ta = dot(a - q, direction), tb = dot(b - q, direction);
                    if (std::max(ta, tb) < -epsilon)
                        continue;
                    t = std::max(0.0, std::min(ta, tb));
                    u = std::clamp(dot(q + direction * t - a, d) / d2, 0.0, 1.0);
                }
                if (t < first)
                {
                    first = t;
                    result.position = blend(samples[i - 1].position, samples[i].position, u);
                    result.edge = edge;
                    result.segment = i - 1;
                    result.parameter = u;
                }
            }
        }
        if (!std::isfinite(first) || !clear(q, plane(result.position), radius))
            return false;
        result.nearestObstacle = lift(nearest, map.stats.floorHeight);
        return true;
    }
};
} // namespace detail

bool retractPoint(const Map &map, const Vec3 &point, Retraction &result, double actorRadius)
{
    result = {};
    validate(map, actorRadius);
    Retraction candidate;
    if (!detail::PathQuery(map).retract(point, candidate, actorRadius))
        return false;
    result = candidate;
    return true;
}

bool findPath(const Map &map, const Vec3 &start, const Vec3 &goal, Path &result, const PathSettings &settings)
{
    result = {};
    validate(map, settings.actorRadius);
    if (!std::isfinite(settings.sampleSpacing) || settings.sampleSpacing <= 0 || settings.maxPoints < 2)
        throw std::invalid_argument("Path spacing must be finite and positive, with a budget of at least two points.");
    detail::PathQuery query(map);
    if (!query.validPoint(start, settings.actorRadius) || !query.validPoint(goal, settings.actorRadius))
        return false;
    const auto a = query.lift(query.plane(start), map.stats.floorHeight);
    const auto b = query.lift(query.plane(goal), map.stats.floorHeight);
    Path path;
    if (query.distance(a, b) <= epsilon)
    {
        path.points.push_back(a);
        result = std::move(path);
        return true;
    }
    if (!query.retract(a, path.startRetraction, settings.actorRadius) ||
        !query.retract(b, path.goalRetraction, settings.actorRadius))
        return false;

    struct Curve
    {
        std::vector<double> distances;
    };
    std::vector<Curve> curves(map.edges.size());
    for (std::size_t e = 0; e < map.edges.size(); ++e)
    {
        const auto &samples = map.edges[e].samples;
        auto &distances = curves[e].distances;
        distances.resize(samples.size());
        for (std::size_t i = 1; i < samples.size(); ++i)
            distances[i] = distances[i - 1] + query.distance(samples[i - 1].position, samples[i].position);
    }
    const auto progress = [&](const Retraction &r) {
        const auto &d = curves[r.edge].distances;
        return d[r.segment] + (d[r.segment + 1] - d[r.segment]) * r.parameter;
    };
    const auto pointAt = [&](uint32_t edge, double s) {
        const auto &d = curves[edge].distances;
        const auto &samples = map.edges[edge].samples;
        if (s <= 0)
            return samples.front().position;
        if (s >= d.back())
            return samples.back().position;
        const auto i = std::size_t(std::upper_bound(d.begin(), d.end(), s) - d.begin());
        return blend(samples[i - 1].position, samples[i].position, (s - d[i - 1]) / (d[i] - d[i - 1]));
    };
    const auto clip = [&](uint32_t edge, double begin, double end) {
        const bool reverse = end < begin;
        if (reverse)
            std::swap(begin, end);
        std::vector<Vec3> points{pointAt(edge, begin)};
        const auto &d = curves[edge].distances;
        for (std::size_t i = 1; i + 1 < d.size(); ++i)
            if (d[i] > begin + epsilon && d[i] < end - epsilon)
                points.push_back(map.edges[edge].samples[i].position);
        points.push_back(pointAt(edge, end));
        if (reverse)
            std::reverse(points.begin(), points.end());
        return points;
    };
    struct Arc
    {
        uint32_t to, edge;
        double begin, end;
    };
    std::vector<Vec3> positions;
    for (const auto &v : map.vertices)
        positions.push_back(v.position);
    const auto source = uint32_t(positions.size()), target = source + 1;
    positions.push_back(path.startRetraction.position);
    positions.push_back(path.goalRetraction.position);
    std::vector<uint32_t> aliases(positions.size());
    std::iota(aliases.begin(), aliases.end(), uint32_t(0));
    const auto canonical = [&](uint32_t v) {
        while (aliases[v] != v)
            v = aliases[v];
        return v;
    };
    std::vector<std::vector<Arc>> adjacency(positions.size());
    for (uint32_t edge = 0; edge < map.edges.size(); ++edge)
    {
        const auto &e = map.edges[edge];
        const auto &d = curves[edge].distances;
        if (d.size() < 2 || d.back() <= epsilon)
            continue;
        std::vector<std::pair<double, uint32_t>> cuts{{0, e.from}, {d.back(), e.to}};
        if (path.startRetraction.edge == edge)
            cuts.push_back({progress(path.startRetraction), source});
        if (path.goalRetraction.edge == edge)
            cuts.push_back({progress(path.goalRetraction), target});
        std::sort(cuts.begin(), cuts.end());
        std::vector<std::pair<double, uint32_t>> unique;
        for (const auto &cut : cuts)
            if (!unique.empty() && cut.first - unique.back().first <= epsilon)
            {
                const auto first = canonical(cut.second), second = canonical(unique.back().second);
                aliases[std::max(first, second)] = std::min(first, second);
            }
            else
                unique.push_back(cut);
        for (std::size_t i = 1; i < unique.size(); ++i)
        {
            const auto [begin, from] = unique[i - 1];
            const auto [end, to] = unique[i];
            const auto points = clip(edge, begin, end);
            bool clear = true;
            for (std::size_t j = 1; j < points.size() && clear; ++j)
                clear = query.clear(query.plane(points[j - 1]), query.plane(points[j]), settings.actorRadius);
            if (clear)
            {
                adjacency[from].push_back({to, edge, begin, end});
                adjacency[to].push_back({from, edge, end, begin});
            }
        }
    }
    std::vector<std::vector<Arc>> joined(adjacency.size());
    for (uint32_t node = 0; node < adjacency.size(); ++node)
        for (const auto &arc : adjacency[node])
            joined[canonical(node)].push_back({canonical(arc.to), arc.edge, arc.begin, arc.end});
    adjacency = std::move(joined);
    const auto sourceNode = canonical(source), targetNode = canonical(target);
    struct QueueItem
    {
        double estimate, cost;
        uint32_t node;
        bool operator<(const QueueItem &other) const
        {
            return estimate != other.estimate ? estimate > other.estimate : node > other.node;
        }
    };
    std::priority_queue<QueueItem> queue;
    std::vector<double> costs(positions.size(), INFINITY);
    std::vector<uint32_t> parents(positions.size(), uint32_t(-1));
    std::vector<Arc> previous(positions.size());
    costs[sourceNode] = 0;
    queue.push({query.distance(positions[sourceNode], positions[targetNode]), 0, sourceNode});
    while (!queue.empty())
    {
        const auto item = queue.top();
        queue.pop();
        if (item.cost > costs[item.node])
            continue;
        if (item.node == targetNode)
            break;
        for (const auto &arc : adjacency[item.node])
        {
            const auto next = canonical(arc.to);
            const double cost = item.cost + std::abs(arc.end - arc.begin);
            if (cost < costs[next])
            {
                costs[next] = cost;
                parents[next] = item.node;
                previous[next] = arc;
                queue.push({cost + query.distance(positions[next], positions[targetNode]), cost, next});
            }
        }
    }
    if (!std::isfinite(costs[targetNode]))
        return false;
    std::vector<Arc> route;
    for (auto node = targetNode; node != sourceNode; node = parents[node])
        route.push_back(previous[node]);
    std::reverse(route.begin(), route.end());

    path.points.push_back(a);
    const auto append = [&](Vec3 point) {
        const auto from = path.points.back();
        const double length = query.distance(from, point);
        if (length <= epsilon)
            return;
        const double steps = std::ceil(length / settings.sampleSpacing);
        if (!std::isfinite(steps) || steps > double(settings.maxPoints - path.points.size()))
            throw std::length_error("Path sampling exceeds maxPoints.");
        const auto count = std::size_t(std::max(1.0, steps));
        for (std::size_t i = 1; i <= count; ++i)
            path.points.push_back(blend(from, point, double(i) / count));
        path.length += length;
    };
    const auto connector = [&](Vec3 from, Vec3 to) {
        const double horizontal = std::sqrt(distance2(query.plane(from), query.plane(to)));
        const double step = map.stats.cellSize > 0 ? map.stats.cellSize * 0.5 : settings.sampleSpacing;
        const double steps = std::ceil(horizontal / std::min(settings.sampleSpacing, step));
        if (!std::isfinite(steps) || steps > double(settings.maxPoints - path.points.size()))
            throw std::length_error("Endpoint connection exceeds maxPoints.");
        const auto count = std::size_t(std::max(1.0, steps));
        for (std::size_t i = 1; i < count; ++i)
        {
            const auto p = blend(from, to, double(i) / count);
            append(query.lift(query.plane(p), map.settings.up == UpAxis::Z ? p.z : p.y));
        }
        append(to);
    };
    connector(a, path.startRetraction.position);
    path.startOnAxisIndex = path.points.size() - 1;
    for (const auto &arc : route)
    {
        const auto points = clip(arc.edge, arc.begin, arc.end);
        for (std::size_t i = 1; i < points.size(); ++i)
            append(points[i]);
    }
    path.goalOnAxisIndex = path.points.size() - 1;
    connector(path.goalRetraction.position, b);
    result = std::move(path);
    return true;
}
} // namespace ecm
