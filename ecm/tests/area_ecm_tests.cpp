#include "../src/Contours.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <ecm/Ecm.h>
#include <functional>
#include <limits>
#include <numeric>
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
    expect(rejected, "Invalid input must be rejected.");
}
ecm::TriangleMesh rectangle(double x0, double y0, double x1, double y1)
{
    return {{{x0, y0, 0}, {x1, y0, 0}, {x1, y1, 0}, {x0, y1, 0}}, {0, 1, 2, 0, 2, 3}};
}
ecm::BuildSettings settings()
{
    ecm::BuildSettings result;
    result.up = ecm::UpAxis::Z;
    result.cellSize = 0.1;
    return result;
}
std::size_t components(const ecm::Map &map)
{
    std::vector<uint32_t> parent(map.vertices.size());
    std::iota(parent.begin(), parent.end(), 0);
    std::function<uint32_t(uint32_t)> root = [&](uint32_t i) {
        return parent[i] == i ? i : parent[i] = root(parent[i]);
    };
    std::size_t count = parent.size();
    for (const auto &edge : map.edges)
    {
        const auto a = root(edge.from), b = root(edge.to);
        if (a != b)
        {
            parent[a] = b;
            --count;
        }
    }
    return count;
}
// Clip every graph segment against an open rectangle, independently of rasterization.
void avoids(const ecm::Map &map, double x0, double y0, double x1, double y1)
{
    for (const auto &edge : map.edges)
        for (std::size_t i = 1; i < edge.samples.size(); ++i)
        {
            const auto a = edge.samples[i - 1].position, b = edge.samples[i].position;
            const double p[] = {a.x, a.y}, d[] = {b.x - a.x, b.y - a.y};
            const double lo[] = {x0 + 1e-8, y0 + 1e-8}, hi[] = {x1 - 1e-8, y1 - 1e-8};
            double begin = 0, end = 1;
            for (int k = 0; k < 2; ++k)
                if (std::abs(d[k]) < 1e-12)
                {
                    if (p[k] < lo[k] || p[k] > hi[k])
                    {
                        end = -1;
                        break;
                    }
                }
                else
                {
                    double t0 = (lo[k] - p[k]) / d[k], t1 = (hi[k] - p[k]) / d[k];
                    if (t0 > t1)
                        std::swap(t0, t1);
                    begin = std::max(begin, t0);
                    end = std::min(end, t1);
                }
            expect(begin > end, "Graph must not cross a forbidden area.");
        }
}

void variantsAndCache()
{
    const auto floor = rectangle(0, 0, 12, 10);
    const auto prepared = ecm::prepare(floor, settings(), {{42, rectangle(1, 3, 3, 7)}, {7, rectangle(5, -1, 7, 11)}});
    expect(prepared.areaNumbers() == std::vector<int32_t>({7, 42}), "Weights use sorted sparse IDs.");
    ecm::MapCache cache(prepared);
    auto openFuture = cache.request({1, 1});
    auto sameFuture = cache.request({2, 100});
    auto barrierFuture = cache.request({-1, 1});
    auto islandFuture = cache.request({1, -1});
    auto bothFuture = cache.request({-1, -1});
    const auto open = openFuture.get(), barrier = barrierFuture.get();
    const auto island = islandFuture.get(), both = bothFuture.get();
    expect(open == sameFuture.get() && open == cache.request({8, 3}).get(), "Positive costs share a cached map.");
    expect(cache.size() == 4, "Only four requested forbidden sets exist.");
    expect(components(*open) == 1 && components(*barrier) == 2 && components(*both) == 2,
           "Both sides of a forbidden barrier survive.");
    expect(island->edges.size() + components(*island) - island->vertices.size() == 1,
           "A forbidden island creates a bypass cycle.");
    avoids(*barrier, 5, -1, 7, 11);
    avoids(*island, 1, 3, 3, 7);
    avoids(*both, 5, -1, 7, 11);
    avoids(*both, 1, 3, 3, 7);
    expect(both->forbiddenAreas == std::vector<int32_t>({7, 42}), "Maps identify their permissions.");
    expect(both->stats.walkableCells < barrier->stats.walkableCells &&
               barrier->stats.walkableCells < open->stats.walkableCells,
           "Permissions remove floor cells.");
    expect(both->stats.rasterizeMs == 0 && both->stats.floorMs == 0 && both->stats.areaRasterizeMs == 0,
           "Variants do not repeat scene preprocessing.");
    const auto baseline = ecm::build(floor, settings());
    expect(open->vertices.size() == baseline.vertices.size() && open->edges.size() == baseline.edges.size() &&
               open->stats.walkableCells == baseline.stats.walkableCells,
           "All allowed retains original construction.");
    // Concurrent callers must also share the same pending/completed entry.
    std::vector<std::future<ecm::MapCache::Result>> requests;
    for (int i = 0; i < 8; ++i)
        requests.push_back(std::async(std::launch::async, [&] { return cache.request({-1, 9}).get(); }));
    for (auto &request : requests)
        expect(request.get() == barrier, "Concurrent requests share one result.");
    for (double bad :
         {0.0, 0.5, -2.0, std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()})
    {
        rejects([&] { cache.request({bad, 1}); });
        rejects([&] { ecm::build(prepared, {1, bad}); });
    }
    rejects([&] { cache.request({1}); });
    rejects([&] { ecm::build(ecm::PreparedScene{}, {}); });
    expect(cache.size() == 4, "Invalid requests do not enter the cache.");
}

void footprintsAndUnits()
{
    const auto floor = rectangle(0, 0, 12, 10);
    const auto thin = ecm::prepare(floor, settings(), {{1, rectangle(6.001, -1, 6.002, 11)}});
    const auto divided = ecm::build(thin, {-1});
    expect(components(divided) == 2, "Subcell-width markers still block crossings.");
    avoids(divided, 6.001, -1, 6.002, 11);
    const auto covered = ecm::prepare(floor, settings(), {{1, rectangle(-1, -1, 13, 11)}});
    const auto empty = ecm::build(covered, {-1});
    expect(empty.empty() && empty.stats.walkableCells == 0, "Entirely forbidden floor is a valid empty map.");
    const std::vector<ecm::Area> markers{
        {1, rectangle(3, 3, 6, 6)}, {1, rectangle(5, 3, 8, 6)}, {2, rectangle(7, 3, 9, 6)}};
    const auto prepared = ecm::prepare(floor, settings(), markers);
    expect(prepared.areaNumbers().size() == 2, "Repeated IDs are one permission.");
    const auto merged = ecm::build(prepared, {-1, -1});
    avoids(merged, 3, 3, 9, 6);
    expect(merged.edges.size() + components(merged) - merged.vertices.size() == 1,
           "Overlapping forbidden footprints form one obstacle, without internal walls.");
    auto centimeters = floor;
    auto cmMarkers = markers;
    const auto convert = [](ecm::TriangleMesh &mesh) {
        for (auto &p : mesh.vertices)
            p = {100 * p.x, 100 * p.z, 100 * p.y};
    };
    convert(centimeters);
    for (auto &area : cmMarkers)
        convert(area.mesh);
    auto config = settings();
    config.up = ecm::UpAxis::Y;
    config.metersPerUnit = 0.01;
    config.actorRadius = 1.2;
    const auto alternate = ecm::build(ecm::prepare(centimeters, config, cmMarkers), {-1, -1});
    expect(alternate.stats.walkableCells == merged.stats.walkableCells && alternate.edges.size() == merged.edges.size(),
           "Units, up axis and radius preserve area topology.");
    auto invalid = markers;
    invalid[0].mesh.indices[0] = 999;
    rejects([&] { ecm::prepare(floor, settings(), invalid); });
}
void conservativeSimplification()
{
    constexpr int width = 16, height = 16;
    std::vector<uint8_t> mask(width * height);
    for (int y = 1; y < height - 1; ++y)
        for (int x = 1; x < width - 1; ++x)
            mask[y * width + x] = !(x >= 4 && y >= 4 && x <= 12 && y <= 12 && x > y);
    const auto boundary = ecm::detail::extractBoundary(mask, width, height, 1, false, &mask);
    const auto inside = [&](double x, double y) {
        bool free = false;
        for (const auto &loop : boundary.loops)
            for (std::size_t i = 0, j = loop.size() - 1; i < loop.size(); j = i++)
            {
                const auto &a = loop[j], &b = loop[i];
                if ((a.y > y) != (b.y > y) && x < a.x + (y - a.y) * (b.x - a.x) / (b.y - a.y))
                    free = !free;
            }
        return free;
    };
    for (int y = 0; y < height; ++y)
        for (int x = 0; x < width; ++x)
            if (!mask[y * width + x])
                for (double dx : {0.05, 0.5, 0.95})
                    for (double dy : {0.05, 0.5, 0.95})
                        expect(!inside(x + dx, y + dy), "Simplification must not expose blocked cell interiors.");
}

void manyAreas()
{
    std::vector<ecm::Area> areas;
    for (int i = 0; i < 70; ++i)
        areas.push_back({i, rectangle(4, 4, 6, 6)});
    ecm::MapCache cache(ecm::prepare(rectangle(0, 0, 10, 10), settings(), areas));
    std::vector<double> weights(70, 1);
    const auto open = cache.request(weights).get();
    weights.back() = -1;
    const auto blocked = cache.request(weights).get();
    expect(cache.size() == 2 && blocked->forbiddenAreas == std::vector<int32_t>{69},
           "More than 64 areas still construct only requested variants.");
    expect(blocked->stats.walkableCells < open->stats.walkableCells, "High-index area permissions are applied.");
}

void rotatedAreaBoundary()
{
    auto area = rectangle(-2, -1.5, 2, 1.5);
    const double c = std::cos(0.37), s = std::sin(0.37);
    for (auto &p : area.vertices)
        p = {6 + c * p.x - s * p.y, 5 + s * p.x + c * p.y, 0};
    auto config = settings();
    config.cellSize = 0.05;
    auto map = ecm::build(ecm::prepare(rectangle(0, 0, 12, 10), config, {{1, area}}), {-1});
    std::printf("Rotated area: %zu boundary segments, %zu graph edges\n", map.stats.boundarySegments, map.edges.size());
    expect(map.stats.boundarySegments < 40 && map.edges.size() < 40,
           "A rotated straight-sided area must not generate a branch at every grid step.");
    expect(map.edges.size() + components(map) - map.vertices.size() == 1,
           "Smoothing preserves the bypass around the forbidden island.");
    for (auto &edge : map.edges)
        for (auto &sample : edge.samples)
        {
            const auto p = sample.position;
            sample.position = {c * (p.x - 6) + s * (p.y - 5), -s * (p.x - 6) + c * (p.y - 5), 0};
            const auto q = sample.position;
            const double distance = std::hypot(std::max(0.0, std::abs(q.x) - 2), std::max(0.0, std::abs(q.y) - 1.5));
            expect(sample.clearance <= distance + 1e-7, "Clearance stays conservative relative to the source area.");
        }
    avoids(map, -2, -1.5, 2, 1.5);
}
} // namespace
int main()
{
    try
    {
        variantsAndCache();
        footprintsAndUnits();
        conservativeSimplification();
        manyAreas();
        rotatedAreaBoundary();
        std::puts("Area ECM tests passed.");
        return 0;
    }
    catch (const std::exception &e)
    {
        std::printf("FAILED: %s\n", e.what());
        return 1;
    }
}
