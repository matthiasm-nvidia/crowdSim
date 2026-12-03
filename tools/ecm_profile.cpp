// CPU-only end-to-end and cached-boundary profiling using the production ECM algorithms.
#include "MedialAxis.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ecm/Ecm.h>
#include <ecm_ovstage/StageData.h>
#include <ecm_ovstage/StageMesh.h>
#include <filesystem>
#include <stdexcept>
#include <string>

namespace
{
namespace stage = ecm_ovstage::stage;
using Clock = std::chrono::steady_clock;
double elapsed(Clock::time_point start)
{
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}
struct Runtime
{
    Runtime()
    {
        const auto root = std::filesystem::canonical(ECM_PROFILE_OVSTAGE_BIN).u8string();
        const ovstage_config_entry_t entries[] = {
            ovstage_config_entry_binary_package_root_path(stage::str(root.c_str()))};
        const ovstage_config_t config{entries, 1};
        stage::check(ovstage_initialize(&config));
    }
    ~Runtime()
    {
        ovstage_shutdown();
    }
};
struct Stage
{
    ovstage_instance_t *handle = nullptr;
    Stage()
    {
        ovstage_instance_desc_t desc{};
        desc.name = "ecm-profile";
        stage::check(ovstage_create_instance(&desc, &handle));
    }
    ~Stage()
    {
        ovstage_destroy_instance(handle);
    }
};

void checkMultiFloor(const ecm::PreparedScene &prepared, const ecm::Map &map)
{
    if (map.stats.layerCount < 2)
        throw std::runtime_error("Multi-floor check expected multiple retained navigation layers.");
    const auto height = [&](ecm::Vec3 p) { return map.settings.up == ecm::UpAxis::Z ? p.z : p.y; };
    std::vector<ecm::Vertex> candidates = map.vertices;
    double lowestHeight = INFINITY;
    for (const auto &vertex : map.vertices)
        lowestHeight = std::min(lowestHeight, height(vertex.position));
    for (const auto &edge : map.edges)
        for (const auto &sample : edge.samples)
            candidates.push_back({sample.position, sample.clearance, {}});
    std::sort(candidates.begin(), candidates.end(), [&](const auto &a, const auto &b) {
        return a.clearance > b.clearance;
    });
    ecm::Vec3 down{};
    (map.settings.up == ecm::UpAxis::Z ? down.z : down.y) = -1;
    const double units = 1 / map.settings.metersPerUnit;
    ecm::PathSettings query;
    query.actorRadius = map.settings.actorRadius;
    query.smooth = true;
    for (const auto &candidate : candidates)
    {
        if (candidate.clearance < query.actorRadius + 0.1)
            continue;
        const auto upper = candidate.position;
        auto origin = upper;
        (map.settings.up == ecm::UpAxis::Z ? origin.z : origin.y) -= 0.1 * units;
        ecm::Vec3 lower;
        if (!ecm::raycastFloor(prepared, origin, down, lower) ||
            (height(upper) - height(lower)) * map.settings.metersPerUnit < map.settings.actorHeight)
            continue;
        // Prefer the ground beneath the complete staircase, rather than an
        // intermediate tread that also happens to overlap the platform.
        for (std::size_t i = 0; i < map.stats.layerCount; ++i)
        {
            origin = lower;
            (map.settings.up == ecm::UpAxis::Z ? origin.z : origin.y) -= 0.1 * units;
            ecm::Vec3 next;
            if (!ecm::raycastFloor(prepared, origin, down, next))
                break;
            lower = next;
        }
        if ((height(lower) - lowestHeight) * map.settings.metersPerUnit > 2 * map.stats.cellSize)
            continue;
        ecm::Path path;
        if (!ecm::findPath(map, lower, upper, path, query))
            continue;
        const double upwardLength = path.length;
        if (!ecm::findPath(map, upper, lower, path, query))
            throw std::runtime_error("A connected overlapping-floor route failed in reverse.");
        std::printf("Multi-floor check: lowest surface (%.6f, %.6f, %.6f), upper surface (%.6f, %.6f, %.6f); "
                    "up %.3f m; down %.3f m; %zu points\n",
                    lower.x, lower.y, lower.z, upper.x, upper.y, upper.z, upwardLength, path.length,
                    path.points.size());
        return;
    }
    throw std::runtime_error("No traversable route between overlapping floors passed the multi-floor check.");
}

void profilePaths(const ecm::Map &map, ecm::Vec3 start, ecm::Vec3 goal, int repeats)
{
    std::printf("Path endpoints (stage units): (%.6f, %.6f, %.6f) -> (%.6f, %.6f, %.6f)\n",
                start.x, start.y, start.z, goal.x, goal.y, goal.z);
    std::puts("mode,direction,run,query_ms,length_m,points");
    for (int mode = 0; mode < 3; ++mode)
    {
        ecm::PathSettings settings;
        settings.actorRadius = map.settings.actorRadius;
        settings.smooth = mode != 0;
        settings.smoothingMethod = mode == 2 ? ecm::SmoothingMethod::NeighborAverage :
                                               ecm::SmoothingMethod::Corridor;
        const char *name = mode == 0 ? "axis" : mode == 1 ? "corridor" : "average";
        for (int direction = 0; direction < 2; ++direction)
            for (int run = 1; run <= repeats; ++run)
            {
                ecm::Path path;
                const auto before = Clock::now();
                const bool found = ecm::findPath(map, direction ? goal : start, direction ? start : goal,
                                                 path, settings);
                const double milliseconds = elapsed(before);
                if (!found)
                    throw std::runtime_error("A benchmark path query failed.");
                std::printf("%s,%s,%d,%.3f,%.6f,%zu\n", name, direction ? "reverse" : "forward", run,
                            milliseconds, path.length, path.points.size());
            }
    }
}

void profilePathBatch(const ecm::Map &map, ecm::Vec3 start, ecm::Vec3 goal, int repeats,
                      std::size_t count, bool includeAverage)
{
    // Independent actors share an immutable prepared map, but never an identical
    // start/goal pair. The 1 cm lattice also crosses voxel-cell boundaries.
    const auto width = std::size_t(std::ceil(std::sqrt(double(count))));
    const double spacing = 0.01 / map.settings.metersPerUnit;
    const auto offset = [&](ecm::Vec3 p, std::size_t x, std::size_t y) {
        p.x += (double(x) - double(width - 1) * 0.5) * spacing;
        (map.settings.up == ecm::UpAxis::Z ? p.y : p.z) +=
            (double(y) - double(width - 1) * 0.5) * spacing;
        return p;
    };
    std::vector<std::pair<ecm::Vec3, ecm::Vec3>> endpoints;
    endpoints.reserve(count);
    for (std::size_t i = 0; i < count; ++i)
        endpoints.push_back({offset(start, i % width, i / width),
                             offset(goal, width - 1 - i / width, i % width)});
    std::printf("Path batch: %zu distinct endpoint pairs on 1 cm lattices; no query warmup or result reuse\n", count);
    std::puts("mode,direction,run,queries,total_ms,p50_ms,p95_ms,worst_ms,queries_per_second,found");
    for (int mode = 0; mode < (includeAverage ? 3 : 2); ++mode)
    {
        ecm::PathSettings settings;
        settings.actorRadius = map.settings.actorRadius;
        settings.smooth = mode != 0;
        settings.smoothingMethod = mode == 2 ? ecm::SmoothingMethod::NeighborAverage :
                                               ecm::SmoothingMethod::Corridor;
        const char *name = mode == 0 ? "axis" : mode == 1 ? "corridor" : "average";
        for (int direction = 0; direction < 2; ++direction)
            for (int run = 1; run <= repeats; ++run)
            {
                std::vector<double> durations;
                durations.reserve(count);
                std::size_t found = 0;
                const auto beforeBatch = Clock::now();
                for (const auto &pair : endpoints)
                {
                    ecm::Path path;
                    const auto before = Clock::now();
                    found += ecm::findPath(map, direction ? pair.second : pair.first,
                                           direction ? pair.first : pair.second, path, settings) ? 1 : 0;
                    durations.push_back(elapsed(before));
                }
                const double total = elapsed(beforeBatch);
                std::sort(durations.begin(), durations.end());
                const auto percentile = [&](double p) { return durations[std::size_t(std::ceil(p * count)) - 1]; };
                std::printf("%s,%s,%d,%zu,%.3f,%.3f,%.3f,%.3f,%.1f,%zu\n", name,
                            direction ? "reverse" : "forward", run, count, total,
                            percentile(0.5), percentile(0.95), durations.back(), count * 1000.0 / total, found);
                if (found != count)
                    throw std::runtime_error("A path batch contains invalid or disconnected endpoints; all queries must succeed.");
            }
    }
}
} // namespace

int main(int argc, char **argv)
{
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    try
    {
        if (argc < 2)
            throw std::invalid_argument(
                "Usage: ecm_profile scene.usd [repeats=5] [--area-variants] [--multifloor-check] "
                "[--path-profile startX startY startZ goalX goalY goalZ] [--path-batch count] [--path-average]");
        int repeats = 5;
        bool areaVariants = false;
        bool multiFloorCheck = false;
        bool pathProfile = false;
        std::size_t pathBatch = 0;
        bool batchAverage = false;
        ecm::Vec3 pathStart, pathGoal;
        for (int i = 2; i < argc; ++i)
            if (std::string(argv[i]) == "--area-variants")
                areaVariants = true;
            else if (std::string(argv[i]) == "--multifloor-check")
                multiFloorCheck = true;
            else if (std::string(argv[i]) == "--path-profile")
            {
                if (i + 6 >= argc)
                    throw std::invalid_argument("--path-profile requires six endpoint coordinates in stage units.");
                pathStart = {std::stod(argv[i + 1]), std::stod(argv[i + 2]), std::stod(argv[i + 3])};
                pathGoal = {std::stod(argv[i + 4]), std::stod(argv[i + 5]), std::stod(argv[i + 6])};
                pathProfile = true;
                i += 6;
            }
            else if (std::string(argv[i]) == "--path-batch")
            {
                if (++i >= argc)
                    throw std::invalid_argument("--path-batch requires a positive query count.");
                const int count = std::stoi(argv[i]);
                if (count < 1 || count > 1000000)
                    throw std::invalid_argument("Path batch count must be between 1 and 1000000.");
                pathBatch = std::size_t(count);
            }
            else if (std::string(argv[i]) == "--path-average")
                batchAverage = true;
            else
                repeats = std::stoi(argv[i]);
        if (repeats < 1)
            throw std::invalid_argument("Repeats must be positive.");
        if ((pathBatch || batchAverage) && !pathProfile)
            throw std::invalid_argument("Path batch options require --path-profile endpoints.");
        const auto path = std::filesystem::canonical(std::filesystem::u8path(argv[1])).u8string();
        const auto initStart = Clock::now();
        Runtime runtime;
        Stage scene;
        std::printf("Runtime initialization: %.3f ms\n", elapsed(initStart));
        const ovx_string_t properties[] = {stage::str("areaNr"), stage::str("userProperties:areaNr")};
        const ovx_string_t primMetadata[] = {stage::str("instanceable")};
        const ovx_string_t metadata[] = {stage::str("upAxis"), stage::str("metersPerUnit")};
        ovstage_population_selector_t selector{};
        selector.prim_predicate.kind = OVSTAGE_POPULATION_PRIM_PREDICATE_ALL;
        selector.property_predicate = ovstage_population_property_predicate_has_name(properties, 2);
        selector.prim_metadata_paths = primMetadata;
        selector.prim_metadata_path_count = 1;
        ovstage_population_desc_t population{};
        population.domains = OVSTAGE_POPULATION_DOMAIN_RENDERING;
        population.selectors = &selector;
        population.selector_count = 1;
        population.stage_metadata_paths = metadata;
        population.stage_metadata_path_count = 2;
        auto start = Clock::now();
        stage::populationWait(scene.handle, ovstage_population_open_usd_from_file_with_desc(
                                                scene.handle, stage::str(path.c_str()), 1, 0, &population, 1));
        stage::seal(scene.handle, 1);
        std::printf("USD population: %.3f ms\n", elapsed(start));
        start = Clock::now();
        stage::wait(scene.handle,
                    ovstage_compute_hierarchy(scene.handle, OVSTAGE_HIERARCHY_COMPUTATION_MODEL_DEFAULT_CPU, 1, 2));
        stage::seal(scene.handle, 2);
        std::printf("Hierarchy: %.3f ms\n", elapsed(start));
        start = Clock::now();
        const auto triangles = ecm_ovstage::extractStageTriangles(scene.handle, 2, "/__Viewer");
        std::printf("Triangle extraction: %.3f ms\n", elapsed(start));
        std::printf(
            "Scene: %s\nMeshes: %zu; shapes: %zu; instances: %zu; hidden: %zu; triangles: %zu; area markers: %zu\n",
            path.c_str(), triangles.meshes, triangles.primitives, triangles.instances, triangles.hidden,
            triangles.mesh.indices.size() / 3, triangles.areas.size());
        ecm::BuildSettings settings;
        settings.up = triangles.zUp ? ecm::UpAxis::Z : ecm::UpAxis::Y;
        settings.metersPerUnit = triangles.metersPerUnit;
        std::printf("Settings: requested cell %.6f m; radius %.3f m; height %.3f m; slope %.3f deg; step %.3f m; max "
                    "cells %zu\n",
                    settings.cellSize, settings.actorRadius, settings.actorHeight, settings.maxSlopeDegrees,
                    settings.maxStepHeight, settings.maxCells);
        if (pathProfile)
        {
            start = Clock::now();
            const auto prepared = ecm::prepare(triangles.mesh, settings, triangles.areas);
            const auto map = ecm::build(prepared, std::vector<double>(prepared.areaNumbers().size(), 1));
            std::printf("Scene preparation and map build (excluded from query times): %.3f ms\n", elapsed(start));
            if (pathBatch)
                profilePathBatch(map, pathStart, pathGoal, repeats, pathBatch, batchAverage);
            else
                profilePaths(map, pathStart, pathGoal, repeats);
            return 0;
        }
        if (areaVariants)
        {
            start = Clock::now();
            const auto prepared = ecm::prepare(triangles.mesh, settings, triangles.areas);
            const double preparationMs = elapsed(start);
            const auto &prep = prepared.stats();
            std::printf("Prepare: %.3f ms; voxels %.3f ms; floor %.3f ms; areas %.3f ms\n", preparationMs,
                        prep.rasterizeMs, prep.floorMs, prep.areaRasterizeMs);
            const auto &numbers = prepared.areaNumbers();
            if (multiFloorCheck)
                checkMultiFloor(prepared, ecm::build(prepared, std::vector<double>(numbers.size(), 1)));
            if (numbers.size() > 8)
                throw std::invalid_argument(
                    "Exhaustive profiling is limited to eight areas; production caching is lazy.");
            std::printf("Weight order:");
            for (auto number : numbers)
                std::printf(" %d", number);
            std::puts("\nkind,run,forbidden_bits,total_ms,mask_ms,boundary_ms,diagram_ms,axis_ms,graph_ms,walkable_"
                      "cells,vertices,edges");
            for (int run = 1; run <= repeats; ++run)
            {
                // Fresh cache per repeat measures misses against the same prepared floor.
                ecm::MapCache cache(prepared);
                std::size_t previousCells = 0;
                for (unsigned bits = 0; bits < (1u << numbers.size()); ++bits)
                {
                    std::vector<double> weights(numbers.size(), 1);
                    for (std::size_t area = 0; area < numbers.size(); ++area)
                        if (bits & (1u << area))
                            weights[area] = -1;
                    start = Clock::now();
                    const auto map = cache.request(weights).get();
                    const double total = elapsed(start);
                    const auto &s = map->stats;
                    std::printf("area_miss,%d,%u,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%zu,%zu,%zu\n", run, bits, total,
                                s.maskMs, s.contourMs, s.voronoiDiagramMs, s.medialAxisMs, s.graphMs, s.walkableCells,
                                map->vertices.size(), map->edges.size());
                    if (s.rasterizeMs != 0 || s.floorMs != 0 || s.areaRasterizeMs != 0)
                        throw std::runtime_error("An area variant repeated preprocessing.");
                    if (bits == 0)
                        previousCells = s.walkableCells;
                    else if (s.walkableCells > previousCells)
                        throw std::runtime_error("A restricted variant added walkable cells.");
                    for (auto &weight : weights)
                        if (weight >= 1)
                            weight = 7;
                    start = Clock::now();
                    const auto hit = cache.request(weights).get();
                    const double hitMs = elapsed(start);
                    if (hit != map)
                        throw std::runtime_error("Equivalent permissions failed to reuse their ECM.");
                    std::printf("area_hit,%d,%u,%.6f,0,0,0,0,0,%zu,%zu,%zu\n", run, bits, hitMs, s.walkableCells,
                                map->vertices.size(), map->edges.size());
                }
                if (cache.size() != (std::size_t(1) << numbers.size()))
                    throw std::runtime_error("Unexpected number of cached variants.");
            }
            return 0;
        }
        std::printf("kind,run,total_ms,rasterize_ms,floor_ms,boundary_ms,voronoi_stage_ms,diagram_ms,axis_ms,graph_ms,"
                    "other_ms\n");
        std::vector<std::vector<ecm::detail::Loop>> cachedLayers;
        double spacing = 0;
        std::size_t expectedVertices = 0, expectedEdges = 0, expectedVoronoiEdges = 0;
        for (int run = 1; run <= repeats; ++run)
        {
            start = Clock::now();
            const auto map = ecm::build(triangles.mesh, settings, triangles.areas);
            const double total = elapsed(start);
            const auto &s = map.stats;
            const double accounted = s.rasterizeMs + s.floorMs + s.contourMs + s.voronoiMs + s.graphMs;
            std::printf("full,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n", run, total, s.rasterizeMs, s.floorMs,
                        s.contourMs, s.voronoiMs, s.voronoiDiagramMs, s.medialAxisMs, s.graphMs, total - accounted);
            if (run == 1)
            {
                expectedVertices = map.vertices.size();
                expectedEdges = map.edges.size();
                expectedVoronoiEdges = s.voronoiEdges;
                if (multiFloorCheck)
                {
                    const auto prepared = ecm::prepare(triangles.mesh, settings, triangles.areas);
                    checkMultiFloor(prepared, map);
                }
                std::printf("Map: %d x %d cells; actual cell %.6f m; walkable %zu; loops %zu; segments %zu; Voronoi "
                            "edges %zu; vertices %zu; edges %zu; layers %zu; portals %zu\n",
                            s.gridWidth, s.gridHeight, s.cellSize, s.walkableCells, s.boundaryLoops, s.boundarySegments,
                            s.voronoiEdges, map.vertices.size(), map.edges.size(), s.layerCount, s.portalCount);
                if (map.boundary.empty() || map.boundary.front().empty())
                    throw std::runtime_error("No boundary available for cached-boundary profiling.");
                // Restore each layer independently; overlapping floors cannot be sent
                // to one planar Voronoi diagram.
                const auto horizontalY = [&](const ecm::Vec3 &p) { return triangles.zUp ? p.y : p.z; };
                const double scale = settings.metersPerUnit / s.cellSize;
                const auto cacheLayer = [&](const ecm::Map &layer) {
                    auto &loops = cachedLayers.emplace_back();
                    if (layer.boundary.empty())
                        return;
                    const auto anchor = layer.boundary.front().front();
                    for (const auto &boundary : layer.boundary)
                    {
                        ecm::detail::Loop loop;
                        for (const auto &p : boundary)
                            loop.push_back({int32_t(std::llround((p.x - anchor.x) * scale)),
                                            int32_t(std::llround((horizontalY(p) - horizontalY(anchor)) * scale))});
                        loops.push_back(std::move(loop));
                    }
                };
                if (map.layers.empty())
                    cacheLayer(map);
                else
                    for (const auto &layer : map.layers)
                        cacheLayer(layer);
                spacing = std::max(1.0, 0.25 / s.cellSize);
            }
        }
        for (int run = 1; run <= repeats; ++run)
        {
            start = Clock::now();
            std::size_t vertices = 0, edges = 0, voronoiEdges = 0;
            double diagramMs = 0, extractionMs = 0;
            for (const auto &loops : cachedLayers)
            {
                const auto axis = ecm::detail::computeMedialAxis(loops, spacing);
                vertices += axis.vertices.size();
                edges += axis.edges.size();
                voronoiEdges += axis.voronoiEdges;
                diagramMs += axis.diagramMs;
                extractionMs += axis.extractionMs;
            }
            const double total = elapsed(start);
            if (vertices != expectedVertices || edges != expectedEdges || voronoiEdges != expectedVoronoiEdges)
                throw std::runtime_error("Cached-boundary graph counts differ from the full build.");
            std::printf("cached_boundary,%d,%.3f,0,0,0,%.3f,%.3f,%.3f,0,0\n", run, total, total, diagramMs,
                        extractionMs);
        }
        // The cached benchmark excludes permission selection, loop assembly and world-space graph conversion.
        std::puts("Cached-boundary runs measure diagram + axis only; no area selection, loop assembly or world-space "
                  "graph conversion.");
    }
    catch (const std::exception &e)
    {
        std::fprintf(stderr, "Profile failed: %s\n", e.what());
        return 1;
    }
    return 0;
}
