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
    detail::PathQuery query(map);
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
} // namespace ecm
