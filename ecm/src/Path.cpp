#include "PreparedData.h"
#include "LayerNavigation.h"
#include "MotionClearance.h"
#include "ecm/Ecm.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <future>
#include <limits>
#include <numeric>
#include <map>
#include <mutex>
#include <queue>
#include <stdexcept>
#include <set>
#include <tuple>
#include <unordered_map>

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
// Boundary segments of one map in planar meters with a bounding-volume hierarchy. Immutable and
// shareable between queries (and between copies of the same map).
struct PathIndex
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
    std::vector<Boundary> boundary;
    std::vector<std::size_t> order;
    std::vector<Node> nodes;

    explicit PathIndex(const Map &map)
    {
        const double units = map.settings.metersPerUnit;
        for (const auto &loop : map.boundary)
        {
            std::vector<Point> points;
            for (const auto p : loop)
                points.push_back({p.x * units, (map.settings.up == UpAxis::Z ? p.y : p.z) * units});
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
            build(0, order.size());
    }
    int build(std::size_t begin, std::size_t end)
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
            const int left = build(begin, middle), right = build(middle, end);
            nodes[id].left = left;
            nodes[id].right = right;
        }
        return id;
    }
};

struct PathQuery
{
    using Boundary = PathIndex::Boundary;
    using Node = PathIndex::Node;
    const Map &map;
    double units;
    std::shared_ptr<const PathIndex> index;
    const std::vector<Boundary> &boundary;
    const std::vector<std::size_t> &order;
    const std::vector<Node> &nodes;

    explicit PathQuery(const Map &source) : PathQuery(source, std::make_shared<const PathIndex>(source))
    {
    }
    PathQuery(const Map &source, std::shared_ptr<const PathIndex> shared)
        : map(source), units(map.settings.metersPerUnit), index(std::move(shared)), boundary(index->boundary),
          order(index->order), nodes(index->nodes)
    {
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
    bool insideNode(int id, Point p) const
    {
        const auto &node = nodes[id];
        // Only segments intersecting the horizontal ray to the right can change parity.
        if (p.y < node.box.lo.y || p.y >= node.box.hi.y || p.x >= node.box.hi.x)
            return false;
        if (node.left >= 0)
            return insideNode(node.left, p) != insideNode(node.right, p);
        bool free = false;
        for (auto i = node.begin; i < node.end; ++i)
        {
            const auto &segment = boundary[order[i]];
            const auto a = segment.a, b = segment.b;
            if ((a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) * (b.x - a.x) / (b.y - a.y))
                free = !free;
        }
        return free;
    }
    bool inside(Point p) const
    {
        return std::isfinite(p.x) && std::isfinite(p.y) && !nodes.empty() && insideNode(0, p);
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
    void clearanceNode(int id, Point p, double &best) const
    {
        const auto &node = nodes[id];
        const Point nearest{std::clamp(p.x, node.box.lo.x, node.box.hi.x),
                            std::clamp(p.y, node.box.lo.y, node.box.hi.y)};
        if (distance2(p, nearest) >= best)
            return;
        if (node.left >= 0)
        {
            clearanceNode(node.left, p, best);
            clearanceNode(node.right, p, best);
        }
        else
            for (auto i = node.begin; i < node.end; ++i)
            {
                const auto &s = boundary[order[i]];
                best = std::min(best, distance2(p, closest(p, s.a, s.b)));
            }
    }
    // Closest boundary point via the hierarchy. (Shared segment corners give the same point; distinct
    // equidistant points may resolve differently than a linear scan would.)
    void nearestNode(int id, Point p, double &best, Point &point) const
    {
        if (nodes.empty())
            return;
        const auto &node = nodes[id];
        const Point clamped{std::clamp(p.x, node.box.lo.x, node.box.hi.x), std::clamp(p.y, node.box.lo.y, node.box.hi.y)};
        if (distance2(p, clamped) > best)
            return;
        if (node.left >= 0)
        {
            nearestNode(node.left, p, best, point);
            nearestNode(node.right, p, best, point);
            return;
        }
        for (auto i = node.begin; i < node.end; ++i)
        {
            const auto &s = boundary[order[i]];
            const auto n = closest(p, s.a, s.b);
            const double d2 = distance2(p, n);
            if (d2 < best)
            {
                best = d2;
                point = n;
            }
        }
    }
    double clearance(Point p) const
    {
        double best = INFINITY;
        if (!nodes.empty())
            clearanceNode(0, p, best);
        return std::sqrt(best);
    }
    void segmentClearanceNode(int id, Point a, Point b, const Box &box, double &best) const
    {
        const auto &node = nodes[id];
        const double dx = std::max({node.box.lo.x - box.hi.x, box.lo.x - node.box.hi.x, 0.0});
        const double dy = std::max({node.box.lo.y - box.hi.y, box.lo.y - node.box.hi.y, 0.0});
        if (dx * dx + dy * dy >= best)
            return;
        if (node.left >= 0)
        {
            segmentClearanceNode(node.left, a, b, box, best);
            segmentClearanceNode(node.right, a, b, box, best);
        }
        else
            for (auto i = node.begin; i < node.end; ++i)
            {
                const auto &s = boundary[order[i]];
                best = std::min(best, segmentDistance2(a, b, s.a, s.b));
            }
    }
    double segmentClearance(Point a, Point b) const
    {
        Box box;
        box.include(a);
        box.include(b);
        double best = INFINITY;
        if (!nodes.empty())
            segmentClearanceNode(0, a, b, box, best);
        return std::sqrt(best);
    }

    void averagePath(Path &path, const PathSettings &settings) const
    {
        if (path.points.size() < 2)
            return;
        const double desired = settings.actorRadius + settings.wallClearance;
        std::vector<Point> points{plane(path.points.front())}, pending;
        double inputLength = 0;
        for (std::size_t i = 1; i < path.points.size(); ++i)
            inputLength += std::sqrt(distance2(plane(path.points[i - 1]), plane(path.points[i])));
        if (std::ceil(inputLength / settings.averagingSpacing) >= double(settings.maxPoints))
            throw std::length_error("Neighbor averaging resampling exceeds maxPoints.");
        double remaining = settings.averagingSpacing, spanClearance = INFINITY;
        const auto push = [&](Point p) {
            if (distance2(points.back(), p) <= epsilon * epsilon)
                return;
            if (points.size() == settings.maxPoints)
                throw std::length_error("Neighbor averaging exceeds maxPoints.");
            points.push_back(p);
        };
        const auto emit = [&](Point p) {
            const double required = std::max(settings.actorRadius, std::min(desired, spanClearance) - 4 * epsilon);
            // Uniform resampling must not replace a safe corner with an unsafe
            // chord. Keep the intervening original vertices if needed.
            if (!clear(points.back(), p, required))
                for (auto corner : pending)
                    push(corner);
            push(p);
            pending.clear();
            spanClearance = INFINITY;
        };
        for (std::size_t i = 1; i < path.points.size(); ++i)
        {
            auto from = plane(path.points[i - 1]);
            const auto to = plane(path.points[i]);
            double length = std::sqrt(distance2(from, to));
            while (length >= remaining && length > epsilon)
            {
                const auto p = from + (to - from) * (remaining / length);
                if (p.x == from.x && p.y == from.y)
                    throw std::length_error("Neighbor averaging spacing is below coordinate precision.");
                spanClearance = std::min(spanClearance, segmentClearance(from, p));
                emit(p);
                from = p;
                length = std::sqrt(distance2(from, to));
                remaining = settings.averagingSpacing;
            }
            spanClearance = std::min(spanClearance, segmentClearance(from, to));
            pending.push_back(to);
            remaining = std::max(epsilon, remaining - length);
        }
        emit(plane(path.points.back()));

        // Sequential (Gauss-Seidel) updates with alternating sweep directions.
        // Check the two full replacement segments, not just the moved point.
        for (std::size_t iteration = 0; iteration < settings.averagingIterations; ++iteration)
        {
            double maxMove2 = 0;
            for (std::size_t j = 1; j + 1 < points.size(); ++j)
            {
                const auto i = iteration % 2 ? points.size() - 1 - j : j;
                const auto a = points[i - 1], old = points[i], b = points[i + 1];
                const auto direction = (a + b) * 0.5 - old;
                if (dot(direction, direction) < 1e-12)
                    continue;
                const double oldLength = std::sqrt(distance2(a, old)) + std::sqrt(distance2(old, b));
                const double required = std::max(settings.actorRadius,
                    std::min({desired, segmentClearance(a, old), segmentClearance(old, b)}) - 4 * epsilon);
                double relaxation = settings.averagingRelaxation;
                for (int attempt = 0; attempt < 16; ++attempt, relaxation *= 0.5)
                {
                    const auto candidate = old + direction * relaxation;
                    const double length = std::sqrt(distance2(a, candidate)) + std::sqrt(distance2(candidate, b));
                    // Backtracking also stabilizes omega=2, whose full reflected
                    // step otherwise preserves local length and can oscillate.
                    if (length >= oldLength - 1e-12)
                        continue;
                    if (clear(old, candidate, settings.actorRadius) &&
                        clear(a, candidate, required) && clear(candidate, b, required))
                    {
                        points[i] = candidate;
                        maxMove2 = std::max(maxMove2, distance2(old, candidate));
                        break;
                    }
                }
            }
            if (maxMove2 < 1e-10)
                break;
        }
        sampleSmoothPath(path, points, settings);
    }

    // Shorten the axis route inside its clearance-shrunk empty-disk union.
    // Disk intersections are not ordered portals: overlapping/contained disks
    // and reversing endpoint connectors make a funnel on their chords invalid.
    void smoothPath(Path &path, const PathSettings &settings) const
    {
        if (path.points.size() < 2)
            return;
        struct Disk
        {
            Point center;
            double radius;
        };
        const double desired = settings.actorRadius + settings.wallClearance;
        std::vector<Disk> disks;
        disks.reserve(path.points.size());
        for (std::size_t i = 0; i < path.points.size(); ++i)
        {
            const auto center = plane(path.points[i]);
            const double emptyRadius = clearance(center);
            double step = 0;
            if (i)
                step = std::sqrt(distance2(center, plane(path.points[i - 1])));
            if (i + 1 < path.points.size())
                step = std::max(step, std::sqrt(distance2(center, plane(path.points[i + 1]))));
            // Keep adjacent disks overlapping where possible. Only the preferred
            // margin is relaxed; the actor's hard radius is never reduced.
            const double available = std::max(0.0, emptyRadius - settings.actorRadius - 4 * epsilon);
            const double radius = std::min(available, std::max(emptyRadius - desired, step * 0.75));
            disks.push_back({center, radius});
        }
        // Analytically intersect the candidate segment with each disk in the
        // original route interval. Their parameter intervals must cover [0,1]
        // without gaps. Endpoints alone would allow shortcuts across obstacles.
        const auto covered = [&](Point a, Point b, std::size_t begin, std::size_t end) {
            const auto delta = b - a;
            const double length2 = dot(delta, delta);
            if (length2 <= epsilon * epsilon)
                return true;
            std::vector<std::pair<double, double>> intervals;
            intervals.reserve(end - begin + 1);
            for (auto i = begin; i <= end; ++i)
            {
                const auto offset = disks[i].center - a;
                const double perpendicular = cross(offset, delta);
                const double height2 = disks[i].radius * disks[i].radius -
                                       perpendicular * perpendicular / length2;
                if (height2 < 0)
                    continue;
                const double middle = dot(offset, delta) / length2;
                const double half = std::sqrt(height2 / length2);
                const double lo = std::max(0.0, middle - half), hi = std::min(1.0, middle + half);
                if (lo <= hi)
                    intervals.push_back({lo, hi});
            }
            std::sort(intervals.begin(), intervals.end());
            double reach = 0;
            const double tolerance = epsilon / std::sqrt(length2);
            for (const auto &interval : intervals)
            {
                if (interval.first > reach + tolerance)
                    return false;
                reach = std::max(reach, interval.second);
                if (reach >= 1 - tolerance)
                    return true;
            }
            return false;
        };
        const auto shortcut = [&](std::size_t from, std::size_t to) {
            return clear(disks[from].center, disks[to].center, settings.actorRadius) &&
                   covered(disks[from].center, disks[to].center, from, to);
        };
        std::vector<Point> control{disks.front().center};
        std::vector<std::size_t> controlIndices{0};
        for (std::size_t from = 0; from + 1 < disks.size();)
        {
            // Exponential lookahead followed by refinement bounds the work on
            // long routes. Visibility need not be monotone; a failed test simply
            // limits this shortcut, leaving the remaining original route intact.
            auto next = from + 1;
            while (next + 1 < disks.size())
            {
                const auto probe = next + std::min(next - from, disks.size() - 1 - next);
                if (shortcut(from, probe))
                    next = probe;
                else
                {
                    auto lo = next, hi = probe;
                    while (hi - lo > 1)
                    {
                        const auto middle = lo + (hi - lo) / 2;
                        if (shortcut(from, middle))
                            lo = middle;
                        else
                            hi = middle;
                    }
                    next = lo;
                    break;
                }
            }
            // If the preferred disk corridor collapses, keep the original,
            // already collision-checked adjacent segment as a bridge.
            control.push_back(disks[next].center);
            controlIndices.push_back(next);
            from = next;
        }

        std::vector<Point> rounded{control.front()};
        for (std::size_t i = 1; i + 1 < control.size(); ++i)
        {
            const auto p = control[i - 1], v = control[i], n = control[i + 1];
            const double before = std::sqrt(distance2(p, v)), after = std::sqrt(distance2(v, n));
            double trim = std::min({settings.turnRadius, before * 0.45, after * 0.45});
            bool accepted = false;
            for (int attempt = 0; attempt < 12 && trim > 1e-5; ++attempt, trim *= 0.5)
            {
                const auto entry = v + (p - v) * (trim / before);
                const auto exit = v + (n - v) * (trim / after);
                const double required = std::max(settings.actorRadius,
                    std::min({desired, clearance(entry), clearance(v), clearance(exit)}) - 4 * epsilon);
                // Subdivide independently of output spacing: even coarse output
                // must not turn a safe arc into a chord cutting through a wall.
                const double countValue = std::ceil(2 * trim / std::min(0.025, settings.sampleSpacing));
                if (countValue > double(settings.maxPoints))
                    throw std::length_error("Path rounding exceeds maxPoints.");
                const auto count = std::size_t(std::max(2.0, countValue));
                std::vector<Point> curve{entry};
                bool safe = clear(rounded.back(), entry, settings.actorRadius);
                for (std::size_t j = 1; j <= count && safe; ++j)
                {
                    const double t = double(j) / count;
                    const auto point = entry * ((1 - t) * (1 - t)) + v * (2 * (1 - t) * t) + exit * (t * t);
                    safe = clear(curve.back(), point, required) &&
                           covered(curve.back(), point, controlIndices[i - 1], controlIndices[i + 1]);
                    curve.push_back(point);
                }
                if (safe)
                {
                    if (curve.size() > settings.maxPoints - rounded.size())
                        throw std::length_error("Path rounding exceeds maxPoints.");
                    rounded.insert(rounded.end(), curve.begin(), curve.end());
                    accepted = true;
                    break;
                }
            }
            if (!accepted)
            {
                if (rounded.size() == settings.maxPoints)
                    throw std::length_error("Path rounding exceeds maxPoints.");
                rounded.push_back(v);
            }
        }
        rounded.push_back(control.back());

        sampleSmoothPath(path, rounded, settings);
    }
    void sampleSmoothPath(Path &path, const std::vector<Point> &points, const PathSettings &settings) const
    {
        Path output;
        output.startRetraction = path.startRetraction;
        output.goalRetraction = path.goalRetraction;
        output.startOnAxisIndex = output.goalOnAxisIndex = std::size_t(-1);
        output.points.push_back(path.points.front());
        const auto append = [&](Vec3 p) {
            const auto from = output.points.back();
            const double length = distance(from, p);
            if (length <= epsilon)
                return;
            const double countValue = std::ceil(length / settings.sampleSpacing);
            if (!std::isfinite(countValue) || countValue > double(settings.maxPoints - output.points.size()))
                throw std::length_error("Smoothed path sampling exceeds maxPoints.");
            const auto count = std::size_t(std::max(1.0, countValue));
            for (std::size_t i = 1; i <= count; ++i)
                output.points.push_back(blend(from, p, double(i) / count));
            output.length += length;
        };
        for (std::size_t i = 1; i < points.size(); ++i)
        {
            const auto from = points[i - 1], to = points[i];
            const double floorStep = map.stats.cellSize > 0 ? map.stats.cellSize * 0.5 : settings.sampleSpacing;
            const double countValue = std::ceil(std::sqrt(distance2(from, to)) /
                                                std::min(floorStep, settings.sampleSpacing));
            if (!std::isfinite(countValue) || countValue > double(settings.maxPoints - output.points.size()))
                throw std::length_error("Smoothed floor sampling exceeds maxPoints.");
            const auto count = std::size_t(std::max(1.0, countValue));
            for (std::size_t j = 1; j <= count; ++j)
            {
                const auto p = from + (to - from) * (double(j) / count);
                append(lift(p, map.stats.floorHeight));
            }
        }
        path = std::move(output);
    }
    bool retract(Vec3 p, Retraction &result, double radius) const
    {
        const auto q = plane(p);
        if (!validPoint(p, radius) || map.empty())
            return false;
        Point nearest{};
        double nearest2 = INFINITY;
        nearestNode(0, q, nearest2, nearest);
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
std::vector<std::vector<double>> edgeLengths(const Map &map, const PathQuery &query);
std::vector<uint8_t> openEdges(const Map &map, const PathQuery &query, const std::vector<std::vector<double>> &curves,
                               double radius);
// Single-chart findPath without argument validation. `open` optionally caches openEdges.
bool routeChart(const Map &map, const PathQuery &query, const std::vector<uint8_t> *open,
                const std::vector<std::vector<double>> *lengths, const Vec3 &start, const Vec3 &goal, Path &result,
                const PathSettings &settings);

// ---- Multi-layer routing -------------------------------------------------------------
// Each layer chart has its own ECM. Charts overlap across their seams (see buildFloors), so a
// seam is never a wall inside the overlap. Transfer points are positions in an overlap with the
// most clearance in both charts; routes are single-chart ECM legs joined at transfer points.

// Shortest-route costs on one chart's medial axis for one actor radius. Mirrors findPath's
// graph (retraction connectors, edge splitting, edges skipped when too narrow) using the
// sampled clearances; the final legs are recomputed by findPath itself.
struct ChartSearch
{
    struct Anchor
    {
        Vec3 point; // lifted onto the chart's floor
        Retraction retraction;
        double progress = 0, clearance = 0; // along the retraction edge; axis clearance there
        bool valid = false;
    };
    const Map &chart;
    const PathQuery &query;
    double radius;
    const std::vector<uint8_t> &whole;              // openEdges for this radius
    const std::vector<std::vector<double>> &curves; // edgeLengths: cumulative 3D length per sample, meters

    ChartSearch(const Map &source, const PathQuery &index, double actorRadius, const std::vector<uint8_t> &open,
                const std::vector<std::vector<double>> &lengths)
        : chart(source), query(index), radius(actorRadius), whole(open), curves(lengths)
    {
    }
    bool usable(uint32_t edge) const
    {
        const auto &d = curves[edge];
        return d.size() >= 2 && d.back() > epsilon;
    }
    // Is the part of an edge between two progress values wide enough? lo/hi clearances are the
    // interpolated axis clearances at the cut points.
    bool open(uint32_t edge, double lo, double hi, double loClearance, double hiClearance) const
    {
        double narrowest = std::min(loClearance, hiClearance);
        const auto &d = curves[edge];
        const auto &samples = chart.edges[edge].samples;
        for (std::size_t i = 0; i < samples.size(); ++i)
            if (d[i] > lo && d[i] < hi)
                narrowest = std::min(narrowest, samples[i].clearance);
        return narrowest >= radius - 1e-9;
    }
    Anchor anchor(Vec3 p) const
    {
        Anchor a;
        if (!query.validPoint(p, radius))
            return a;
        a.point = query.lift(query.plane(p), chart.stats.floorHeight);
        if (!query.retract(a.point, a.retraction, radius) || !usable(a.retraction.edge))
            return a;
        const auto &r = a.retraction;
        const auto &d = curves[r.edge];
        const auto &samples = chart.edges[r.edge].samples;
        a.progress = d[r.segment] + (d[r.segment + 1] - d[r.segment]) * r.parameter;
        a.clearance = samples[r.segment].clearance +
                      (samples[r.segment + 1].clearance - samples[r.segment].clearance) * r.parameter;
        a.valid = true;
        return a;
    }
    double connector(const Anchor &a) const
    {
        return query.distance(a.point, a.retraction.position);
    }
    // Route costs from an anchor to every axis vertex.
    std::vector<double> search(const Anchor &source) const
    {
        std::vector<double> costs(chart.vertices.size(), INFINITY);
        using Item = std::pair<double, uint32_t>;
        std::priority_queue<Item, std::vector<Item>, std::greater<Item>> queue;
        const auto relax = [&](uint32_t vertex, double cost) {
            if (cost < costs[vertex])
            {
                costs[vertex] = cost;
                queue.push({cost, vertex});
            }
        };
        const auto edge = source.retraction.edge;
        const auto &e = chart.edges[edge];
        const double base = connector(source), length = curves[edge].back();
        if (open(edge, 0, source.progress, e.samples.front().clearance, source.clearance))
            relax(e.from, base + source.progress);
        if (open(edge, source.progress, length, source.clearance, e.samples.back().clearance))
            relax(e.to, base + length - source.progress);
        while (!queue.empty())
        {
            const auto [cost, vertex] = queue.top();
            queue.pop();
            if (cost > costs[vertex])
                continue;
            for (const auto id : chart.vertices[vertex].edges)
            {
                const auto &next = chart.edges[id];
                if (!whole[id])
                    continue;
                relax(next.from == vertex ? next.to : next.from, cost + curves[id].back());
            }
        }
        return costs;
    }
    // Route cost from the anchor behind `costs` (see search) to another anchor.
    double cost(const std::vector<double> &costs, const Anchor &source, const Anchor &target) const
    {
        if (query.distance(source.point, target.point) <= epsilon)
            return 0;
        const auto edge = target.retraction.edge;
        const auto &e = chart.edges[edge];
        const double length = curves[edge].back();
        double best = INFINITY;
        if (open(edge, 0, target.progress, e.samples.front().clearance, target.clearance))
            best = std::min(best, costs[e.from] + target.progress);
        if (open(edge, target.progress, length, target.clearance, e.samples.back().clearance))
            best = std::min(best, costs[e.to] + length - target.progress);
        if (edge == source.retraction.edge)
        {
            const bool forward = source.progress <= target.progress;
            if (open(edge, forward ? source.progress : target.progress, forward ? target.progress : source.progress,
                     forward ? source.clearance : target.clearance, forward ? target.clearance : source.clearance))
                best = std::min(best, connector(source) + std::abs(target.progress - source.progress));
        }
        return best + connector(target);
    }
};

struct Transfer
{
    Vec3 position; // world/stage units, on a surface shared by both charts
    std::array<uint32_t, 2> charts;
    double clearance; // meters, the smaller of both charts' clearances
};

// Radius-specific: transfer anchors and leg costs between transfers sharing a chart.
struct TransferGraph
{
    struct Leg
    {
        uint32_t to, chart;
        double cost;
    };
    std::vector<std::array<ChartSearch::Anchor, 2>> anchors; // per transfer, per charts[] side
    std::vector<std::vector<Leg>> legs;                      // per transfer
    std::vector<std::vector<uint8_t>> open;                  // per chart: openEdges
};

struct LayerNavigation
{
    std::vector<Transfer> transfers;
    std::vector<std::vector<uint32_t>> chartTransfers; // per chart
    std::vector<uint32_t> edgeOffsets;                 // per chart, into Map::edges
    std::vector<std::shared_ptr<const PathIndex>> indices; // per chart boundary index
    std::vector<std::vector<std::vector<double>>> lengths;  // per chart edgeLengths
    mutable std::mutex mutex;
    mutable std::map<double, std::shared_future<std::shared_ptr<const TransferGraph>>> graphs;
};

struct MultiLayerQuery
{
    static constexpr uint32_t missing = uint32_t(-1);
    const Map &map;
    const PreparedData &data;
    const LayerNavigation &navigation;

    explicit MultiLayerQuery(const Map &source) : MultiLayerQuery(source, *source.navigation_)
    {
    }
    MultiLayerQuery(const Map &source, const LayerNavigation &layers)
        : map(source), data(*source.prepared_), navigation(layers)
    {
    }
    static std::shared_ptr<const LayerNavigation> prepare(const Map &map);
    // The physical surface below/above a point: the closest by height in its column.
    uint32_t locate(Vec3 p) const
    {
        if (!finite(p))
            return missing;
        const auto &grid = data.grid;
        const double u = p.x, v = map.settings.up == UpAxis::Z ? p.y : p.z;
        const double height = map.settings.up == UpAxis::Z ? p.z : p.y;
        const double fx = (u - grid.originU) / grid.cellSize, fy = (v - grid.originV) / grid.cellSize;
        const double x = std::floor(fx), y = std::floor(fy);
        if (!(x >= 0 && x < grid.width && y >= 0 && y < grid.height))
            return missing;
        // A point on a cell edge or corner (e.g. a picked axis vertex) touches every incident
        // column; choose among all of them, preferring the containing cell on ties.
        constexpr double edge = 1e-6;
        const int x0 = fx - x < edge ? -1 : 0, x1 = x + 1 - fx < edge ? 1 : 0;
        const int y0 = fy - y < edge ? -1 : 0, y1 = y + 1 - fy < edge ? 1 : 0;
        double best = INFINITY;
        uint32_t selected = missing;
        for (const int oy : {0, y0, y1})
            for (const int ox : {0, x0, x1})
            {
                const double cx = x + ox, cy = y + oy;
                if (!(cx >= 0 && cx < grid.width && cy >= 0 && cy < grid.height))
                    continue;
                for (const auto s : data.floors.columns[std::size_t(cy) * grid.width + std::size_t(cx)])
                {
                    const double d = std::abs(height - data.floors.surfaces[s].height);
                    if (d < best)
                    {
                        best = d;
                        selected = s;
                    }
                }
            }
        return selected;
    }
    uint32_t chartOf(Vec3 p, double radius) const
    {
        const auto s = locate(p);
        if (s == missing)
            return missing;
        const auto &surface = data.floors.surfaces[s];
        if (query(surface.layer).validPoint(p, radius))
            return surface.layer;
        // A core chart can end at an artificial seam. Use an overlapping chart
        // that contains the same physical surface and has room for the actor.
        for (uint32_t chart = 0; chart < map.layers.size(); ++chart)
            if (data.layers[chart]->grid.surfaceIds[surface.column] == s && query(chart).validPoint(p, radius))
                return chart;
        return missing;
    }
    void offset(Retraction &r, uint32_t chart) const
    {
        if (r.edge != missing)
            r.edge += navigation.edgeOffsets[chart];
    }
    bool retract(Vec3 point, Retraction &result, double radius) const
    {
        const auto chart = chartOf(point, radius);
        if (chart == missing || !retractPoint(map.layers[chart], point, result, radius))
            return false;
        offset(result, chart);
        return true;
    }

    std::shared_ptr<const TransferGraph> graph(double radius) const
    {
        std::shared_ptr<std::promise<std::shared_ptr<const TransferGraph>>> work;
        std::shared_future<std::shared_ptr<const TransferGraph>> future;
        {
            std::lock_guard<std::mutex> lock(navigation.mutex);
            const auto existing = navigation.graphs.find(radius);
            if (existing != navigation.graphs.end())
                future = existing->second;
            else
            {
                work = std::make_shared<std::promise<std::shared_ptr<const TransferGraph>>>();
                future = work->get_future().share();
                navigation.graphs.emplace(radius, future);
            }
        }
        if (work)
            try
            {
                work->set_value(buildGraph(radius));
            }
            catch (...)
            {
                work->set_exception(std::current_exception());
            }
        return future.get();
    }
    PathQuery query(uint32_t chart) const
    {
        return PathQuery(map.layers[chart], navigation.indices[chart]);
    }
    std::shared_ptr<const TransferGraph> buildGraph(double radius) const
    {
        auto result = std::make_shared<TransferGraph>();
        const auto &transfers = navigation.transfers;
        result->anchors.resize(transfers.size());
        result->legs.resize(transfers.size());
        result->open.resize(map.layers.size());
        for (uint32_t chart = 0; chart < uint32_t(map.layers.size()); ++chart)
        {
            const auto chartQuery = query(chart);
            result->open[chart] = openEdges(map.layers[chart], chartQuery, navigation.lengths[chart], radius);
            const auto &ids = navigation.chartTransfers[chart];
            if (ids.empty())
                continue;
            const ChartSearch search(map.layers[chart], chartQuery, radius, result->open[chart],
                                     navigation.lengths[chart]);
            const auto side = [&](uint32_t id) { return transfers[id].charts[0] == chart ? 0 : 1; };
            for (const auto id : ids)
                if (transfers[id].clearance >= radius)
                    result->anchors[id][side(id)] = search.anchor(transfers[id].position);
            for (std::size_t i = 0; i < ids.size(); ++i)
            {
                const auto &from = result->anchors[ids[i]][side(ids[i])];
                if (!from.valid)
                    continue;
                const auto costs = search.search(from);
                for (std::size_t j = i + 1; j < ids.size(); ++j)
                {
                    const auto &to = result->anchors[ids[j]][side(ids[j])];
                    if (!to.valid)
                        continue;
                    const double cost = search.cost(costs, from, to);
                    if (std::isfinite(cost))
                    {
                        result->legs[ids[i]].push_back({ids[j], chart, cost});
                        result->legs[ids[j]].push_back({ids[i], chart, cost});
                    }
                }
            }
        }
        return result;
    }

    bool find(Vec3 start, Vec3 goal, Path &result, const PathSettings &settings) const
    {
        const auto startChart = chartOf(start, settings.actorRadius), goalChart = chartOf(goal, settings.actorRadius);
        if (startChart == missing || goalChart == missing)
            return false;
        const double radius = settings.actorRadius;
        const auto transfers = graph(radius);
        const auto count = navigation.transfers.size();
        const auto side = [&](uint32_t id, uint32_t chart) {
            return navigation.transfers[id].charts[0] == chart ? 0 : 1;
        };

        // Endpoint costs to the transfers of their own charts, and directly to each other.
        const auto startQuery = query(startChart);
        const ChartSearch startSearch(map.layers[startChart], startQuery, radius, transfers->open[startChart],
                                      navigation.lengths[startChart]);
        const auto a = startSearch.anchor(start);
        if (!a.valid)
            return false;
        std::vector<double> fromStart(count, INFINITY), toGoal(count, INFINITY);
        double direct = INFINITY;
        const auto startCosts = startSearch.search(a);
        for (const auto id : navigation.chartTransfers[startChart])
        {
            const auto &anchor = transfers->anchors[id][side(id, startChart)];
            if (anchor.valid)
                fromStart[id] = startSearch.cost(startCosts, a, anchor);
        }
        {
            const auto goalQuery = query(goalChart);
            const ChartSearch goalSearch(map.layers[goalChart], goalQuery, radius, transfers->open[goalChart],
                                         navigation.lengths[goalChart]);
            const auto b = goalSearch.anchor(goal);
            if (!b.valid)
                return false;
            if (goalChart == startChart)
                direct = startSearch.cost(startCosts, a, b);
            const auto goalCosts = goalSearch.search(b);
            for (const auto id : navigation.chartTransfers[goalChart])
            {
                const auto &anchor = transfers->anchors[id][side(id, goalChart)];
                if (anchor.valid)
                    toGoal[id] = goalSearch.cost(goalCosts, b, anchor);
            }
        }

        // Dijkstra over {start, goal, transfers}. A leg whose exact ECM path fails (the costs use
        // sampled clearances) is excluded and the search repeated.
        const uint32_t startNode = uint32_t(count), goalNode = startNode + 1;
        std::set<std::tuple<uint32_t, uint32_t, uint32_t>> banned; // (lower node, higher node, chart)
        const auto allowed = [&](uint32_t u, uint32_t v, uint32_t chart) {
            return !banned.count({std::min(u, v), std::max(u, v), chart});
        };
        const auto position = [&](uint32_t node) {
            return node == startNode ? start : node == goalNode ? goal : navigation.transfers[node].position;
        };
        for (int attempt = 0; attempt < 16; ++attempt)
        {
            std::vector<double> costs(count + 2, INFINITY);
            std::vector<uint32_t> previous(count + 2, missing), previousChart(count + 2, missing);
            using Item = std::pair<double, uint32_t>;
            std::priority_queue<Item, std::vector<Item>, std::greater<Item>> queue;
            const auto relax = [&](uint32_t from, uint32_t to, uint32_t chart, double cost) {
                if (std::isfinite(cost) && cost < costs[to] && allowed(from, to, chart))
                {
                    costs[to] = cost;
                    previous[to] = from;
                    previousChart[to] = chart;
                    queue.push({cost, to});
                }
            };
            costs[startNode] = 0;
            relax(startNode, goalNode, startChart, direct);
            for (uint32_t id = 0; id < count; ++id)
                relax(startNode, id, startChart, fromStart[id]);
            while (!queue.empty())
            {
                const auto [cost, node] = queue.top();
                queue.pop();
                if (node == goalNode)
                    break;
                if (cost > costs[node])
                    continue;
                for (const auto &leg : transfers->legs[node])
                    relax(node, leg.to, leg.chart, cost + leg.cost);
                relax(node, goalNode, goalChart, cost + toGoal[node]);
            }
            if (!std::isfinite(costs[goalNode]))
                return false;
            std::vector<uint32_t> nodes{goalNode};
            while (nodes.back() != startNode)
                nodes.push_back(previous[nodes.back()]);
            std::reverse(nodes.begin(), nodes.end());

            Path path;
            bool failed = false;
            for (std::size_t i = 1; i < nodes.size() && !failed; ++i)
            {
                const auto chart = previousChart[nodes[i]];
                PathSettings legSettings = settings;
                const std::size_t used = path.points.empty() ? 0 : path.points.size() - 1;
                if (settings.maxPoints < used + 2)
                    throw std::length_error("Multi-layer path sampling exceeds maxPoints.");
                legSettings.maxPoints = settings.maxPoints - used;
                Path leg;
                const auto legQuery = query(chart);
                if (!routeChart(map.layers[chart], legQuery, &transfers->open[chart], &navigation.lengths[chart],
                                position(nodes[i - 1]), position(nodes[i]), leg, legSettings))
                {
                    banned.insert({std::min(nodes[i - 1], nodes[i]), std::max(nodes[i - 1], nodes[i]), chart});
                    failed = true;
                    break;
                }
                offset(leg.startRetraction, chart);
                offset(leg.goalRetraction, chart);
                if (path.points.empty())
                {
                    path = std::move(leg);
                    continue;
                }
                // Join at the transfer point: both legs end/start exactly there.
                path.points.insert(path.points.end(), leg.points.begin() + 1, leg.points.end());
                path.length += leg.length;
                path.goalRetraction = leg.goalRetraction;
                path.startOnAxisIndex = path.goalOnAxisIndex = std::size_t(-1);
            }
            if (failed)
                continue;
            result = std::move(path);
            return true;
        }
        return false;
    }
};

std::shared_ptr<const LayerNavigation> buildLayerNavigation(const Map &map)
{
    return MultiLayerQuery::prepare(map);
}

std::shared_ptr<const LayerNavigation> MultiLayerQuery::prepare(const Map &map)
{
    auto navigation = std::make_shared<LayerNavigation>();
    const auto &data = *map.prepared_;
    const auto charts = uint32_t(map.layers.size());
    navigation->chartTransfers.resize(charts);
    for (uint32_t chart = 0, offset = 0; chart < charts; ++chart)
    {
        navigation->edgeOffsets.push_back(offset);
        offset += uint32_t(map.layers[chart].edges.size());
    }
    // Candidates: surfaces in a chart's overlap band (thus in two charts), inside both charts'
    // free space, scored by the smaller of both clearances.
    std::vector<PathQuery> queries;
    queries.reserve(charts);
    for (const auto &layer : map.layers)
    {
        navigation->indices.push_back(std::make_shared<const PathIndex>(layer));
        queries.emplace_back(layer, navigation->indices.back());
        navigation->lengths.push_back(edgeLengths(layer, queries.back()));
    }
    struct Candidate
    {
        double clearance;
        Vec3 position;
        Point plane;
    };
    std::map<std::pair<uint32_t, uint32_t>, std::vector<Candidate>> overlaps;
    const double units = map.settings.metersPerUnit;
    // Free space per surface: present in both charts' grids and not in a forbidden area. (Testing
    // the contour polygons instead would scan every boundary segment per cell.)
    std::vector<uint8_t> forbidden(data.floors.surfaces.size());
    if (map.obstacleCells_) forbidden = *map.obstacleCells_;
    for (std::size_t a = 0; a < data.areaNumbers.size(); ++a)
        if (std::find(map.forbiddenAreas.begin(), map.forbiddenAreas.end(), data.areaNumbers[a]) !=
            map.forbiddenAreas.end())
            for (const auto s : data.areaCells[a])
                forbidden[s] = 1;
    for (uint32_t chart = 0; chart < charts; ++chart)
    {
        const auto &grid = data.layers[chart]->grid;
        const double minimum = 2 * grid.cellSize * units;
        // Transfer placement needs no voxel precision: score cells on a ~0.2 m lattice.
        const auto stride = std::size_t(std::max(1.0, std::round(0.2 / (grid.cellSize * units))));
        for (std::size_t column = 0; column < grid.surfaceIds.size(); ++column)
        {
            if ((column % grid.width) % stride || (column / grid.width) % stride)
                continue;
            const auto s = grid.surfaceIds[column];
            if (s == uint32_t(-1) || forbidden[s])
                continue;
            const auto core = data.floors.surfaces[s].layer;
            if (core == chart)
                continue;
            const double u = grid.originU + (double(column % grid.width) + 0.5) * grid.cellSize;
            const double v = grid.originV + (double(column / grid.width) + 0.5) * grid.cellSize;
            const Point plane{u * units, v * units};
            const double band = queries[chart].clearance(plane);
            if (band < minimum)
                continue;
            const double clearance = std::min(band, queries[core].clearance(plane));
            if (clearance < minimum)
                continue;
            const double h = data.floors.surfaces[s].height;
            const Vec3 position = map.settings.up == UpAxis::Z ? Vec3{u, v, h} : Vec3{u, h, v};
            overlaps[{std::min(chart, core), std::max(chart, core)}].push_back({clearance, position, plane});
        }
    }
    // Greedy selection by clearance. A selected point suppresses candidates within its clearance
    // diameter (or a minimum spacing), so a wide connection gets one central transfer while a long
    // seam gets one every few meters.
    constexpr double spacing = 2.0; // meters
    for (auto &[pair, candidates] : overlaps)
    {
        std::sort(candidates.begin(), candidates.end(), [](const Candidate &a, const Candidate &b) {
            if (a.clearance != b.clearance)
                return a.clearance > b.clearance;
            return a.plane.x != b.plane.x ? a.plane.x < b.plane.x : a.plane.y < b.plane.y;
        });
        // Bucket selected points by the largest suppression distance (the first, best candidate's).
        const double bucket = std::max(spacing, 2 * candidates.front().clearance);
        std::unordered_map<uint64_t, std::vector<const Candidate *>> selected;
        const auto key = [&](long long x, long long y) { return (uint64_t(uint32_t(x)) << 32) | uint32_t(y); };
        for (const auto &candidate : candidates)
        {
            const auto bx = (long long)std::floor(candidate.plane.x / bucket);
            const auto by = (long long)std::floor(candidate.plane.y / bucket);
            bool near = false;
            for (long long y = by - 1; y <= by + 1 && !near; ++y)
                for (long long x = bx - 1; x <= bx + 1 && !near; ++x)
                {
                    const auto found = selected.find(key(x, y));
                    if (found == selected.end())
                        continue;
                    for (const auto *other : found->second)
                    {
                        const double reach = std::max(spacing, 2 * other->clearance);
                        if (distance2(candidate.plane, other->plane) < reach * reach)
                        {
                            near = true;
                            break;
                        }
                    }
                }
            if (near)
                continue;
            selected[key(bx, by)].push_back(&candidate);
            const auto id = uint32_t(navigation->transfers.size());
            navigation->transfers.push_back({candidate.position, {pair.first, pair.second}, candidate.clearance});
            navigation->chartTransfers[pair.first].push_back(id);
            navigation->chartTransfers[pair.second].push_back(id);
        }
    }
    MultiLayerQuery(map, *navigation).graph(map.settings.actorRadius);
    return navigation;
}
std::shared_ptr<const PathIndex> motionIndex(const Map &map)
{
    return std::make_shared<const PathIndex>(map);
}
bool motionClear(const std::shared_ptr<const PathIndex> &index, const BuildSettings &settings,
                 Vec3 from, Vec3 to, double radius)
{
    Map chart;
    chart.settings = settings;
    const PathQuery query(chart, index);
    return query.validPoint(from, radius) && query.validPoint(to, radius) &&
           query.clear(query.plane(from), query.plane(to), radius);
}
} // namespace detail

void preparePathQueries(const Map &map, double actorRadius)
{
    validate(map, actorRadius);
    if (!map.layers.empty())
        detail::MultiLayerQuery(map).graph(actorRadius);
}

bool retractPoint(const Map &map, const Vec3 &point, Retraction &result, double actorRadius)
{
    result = {};
    validate(map, actorRadius);
    if (!map.layers.empty())
        return detail::MultiLayerQuery(map).retract(point, result, actorRadius);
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
    if (!std::isfinite(settings.wallClearance) || settings.wallClearance < 0 ||
        !std::isfinite(settings.turnRadius) || settings.turnRadius < 0 ||
        !std::isfinite(settings.actorRadius + settings.wallClearance))
        throw std::invalid_argument("Path wall clearance and turn radius must be finite and nonnegative.");
    if (!std::isfinite(settings.averagingSpacing) || settings.averagingSpacing <= 0 ||
        !std::isfinite(settings.averagingRelaxation) || settings.averagingRelaxation <= 0 ||
        settings.averagingRelaxation > 2 || settings.averagingIterations > 10000 ||
        (settings.smoothingMethod != SmoothingMethod::Corridor &&
         settings.smoothingMethod != SmoothingMethod::NeighborAverage))
        throw std::invalid_argument("Averaging requires positive spacing, relaxation in (0,2], and at most 10000 iterations.");
    if (!map.layers.empty())
        return detail::MultiLayerQuery(map).find(start, goal, result, settings);
    const detail::PathQuery query(map);
    return detail::routeChart(map, query, nullptr, nullptr, start, goal, result, settings);
}

namespace detail
{
std::vector<std::vector<double>> edgeLengths(const Map &map, const PathQuery &query)
{
    std::vector<std::vector<double>> curves(map.edges.size());
    for (std::size_t e = 0; e < map.edges.size(); ++e)
    {
        const auto &samples = map.edges[e].samples;
        auto &distances = curves[e];
        distances.resize(samples.size());
        for (std::size_t i = 1; i < samples.size(); ++i)
            distances[i] = distances[i - 1] + query.distance(samples[i - 1].position, samples[i].position);
    }
    return curves;
}

// The polyline of an edge between two arc-length positions (in either order).
std::vector<Vec3> clipEdge(const Map &map, const std::vector<double> &d, uint32_t edge, double begin, double end)
{
    const auto &samples = map.edges[edge].samples;
    const auto pointAt = [&](double s) {
        if (s <= 0)
            return samples.front().position;
        if (s >= d.back())
            return samples.back().position;
        const auto i = std::size_t(std::upper_bound(d.begin(), d.end(), s) - d.begin());
        return blend(samples[i - 1].position, samples[i].position, (s - d[i - 1]) / (d[i] - d[i - 1]));
    };
    const bool reverse = end < begin;
    if (reverse)
        std::swap(begin, end);
    std::vector<Vec3> points{pointAt(begin)};
    for (std::size_t i = 1; i + 1 < d.size(); ++i)
        if (d[i] > begin + epsilon && d[i] < end - epsilon)
            points.push_back(samples[i].position);
    points.push_back(pointAt(end));
    if (reverse)
        std::reverse(points.begin(), points.end());
    return points;
}

bool clearPolyline(const PathQuery &query, const std::vector<Vec3> &points, double radius)
{
    for (std::size_t j = 1; j < points.size(); ++j)
        if (!query.clear(query.plane(points[j - 1]), query.plane(points[j]), radius))
            return false;
    return true;
}

// Whole edges wide enough for a radius, exactly as routeChart tests edges no endpoint splits.
std::vector<uint8_t> openEdges(const Map &map, const PathQuery &query, const std::vector<std::vector<double>> &curves,
                               double radius)
{
    std::vector<uint8_t> open(map.edges.size());
    for (uint32_t edge = 0; edge < map.edges.size(); ++edge)
    {
        const auto &d = curves[edge];
        open[edge] = d.size() >= 2 && d.back() > epsilon &&
                     clearPolyline(query, clipEdge(map, d, edge, 0, d.back()), radius);
    }
    return open;
}

bool routeChart(const Map &map, const PathQuery &query, const std::vector<uint8_t> *open,
                const std::vector<std::vector<double>> *lengths, const Vec3 &start, const Vec3 &goal, Path &result,
                const PathSettings &settings)
{
    if (!query.validPoint(start, settings.actorRadius) || !query.validPoint(goal, settings.actorRadius))
        return false;
    const auto a = query.lift(query.plane(start), map.stats.floorHeight);
    const auto b = query.lift(query.plane(goal), map.stats.floorHeight);
    Path path;
    if (query.distance(a, b) <= epsilon)
    {
        path.points.push_back(a);
        if (settings.smooth)
            path.startOnAxisIndex = path.goalOnAxisIndex = std::size_t(-1);
        result = std::move(path);
        return true;
    }
    if (!query.retract(a, path.startRetraction, settings.actorRadius) ||
        !query.retract(b, path.goalRetraction, settings.actorRadius))
        return false;

    std::vector<std::vector<double>> computed;
    if (!lengths)
        computed = edgeLengths(map, query);
    const auto &curves = lengths ? *lengths : computed;
    const auto progress = [&](const Retraction &r) {
        const auto &d = curves[r.edge];
        return d[r.segment] + (d[r.segment + 1] - d[r.segment]) * r.parameter;
    };
    const auto clip = [&](uint32_t edge, double begin, double end) {
        return clipEdge(map, curves[edge], edge, begin, end);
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
        const auto &d = curves[edge];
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
            // Edges no endpoint splits may use the radius' precomputed result.
            const bool clear = open && unique.size() == 2 ?
                                   (*open)[edge] != 0 :
                                   clearPolyline(query, clip(edge, begin, end), settings.actorRadius);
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
        const double spacing = settings.smooth ? std::min(0.2, settings.sampleSpacing) : settings.sampleSpacing;
        const double steps = std::ceil(length / spacing);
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
    if (settings.smooth)
    {
        if (settings.smoothingMethod == SmoothingMethod::NeighborAverage)
            query.averagePath(path, settings);
        else
            query.smoothPath(path, settings);
    }
    result = std::move(path);
    return true;
}
} // namespace detail
} // namespace ecm
