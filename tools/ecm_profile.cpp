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
} // namespace

int main(int argc, char **argv)
{
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    try
    {
        if (argc < 2 || argc > 4)
            throw std::invalid_argument("Usage: ecm_profile scene.usd [repeats=5] [--area-variants]");
        int repeats = 5;
        bool areaVariants = false;
        for (int i = 2; i < argc; ++i)
            if (std::string(argv[i]) == "--area-variants")
                areaVariants = true;
            else
                repeats = std::stoi(argv[i]);
        if (repeats < 1)
            throw std::invalid_argument("Repeats must be positive.");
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
        if (areaVariants)
        {
            start = Clock::now();
            const auto prepared = ecm::prepare(triangles.mesh, settings, triangles.areas);
            const double preparationMs = elapsed(start);
            const auto &prep = prepared.stats();
            std::printf("Prepare: %.3f ms; voxels %.3f ms; floor %.3f ms; areas %.3f ms\n", preparationMs,
                        prep.rasterizeMs, prep.floorMs, prep.areaRasterizeMs);
            const auto &numbers = prepared.areaNumbers();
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
                if (cache.size() != (1u << numbers.size()))
                    throw std::runtime_error("Unexpected number of cached variants.");
            }
            return 0;
        }
        std::printf("kind,run,total_ms,rasterize_ms,floor_ms,boundary_ms,voronoi_stage_ms,diagram_ms,axis_ms,graph_ms,"
                    "other_ms\n");
        std::vector<ecm::detail::Loop> cachedLoops;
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
                std::printf("Map: %d x %d cells; actual cell %.6f m; walkable %zu; loops %zu; segments %zu; Voronoi "
                            "edges %zu; vertices %zu; edges %zu\n",
                            s.gridWidth, s.gridHeight, s.cellSize, s.walkableCells, s.boundaryLoops, s.boundarySegments,
                            s.voronoiEdges, map.vertices.size(), map.edges.size());
                if (map.boundary.empty() || map.boundary.front().empty())
                    throw std::runtime_error("No boundary available for cached-boundary profiling.");
                // Restore the integer contour coordinates up to a common translation.
                const auto anchor = map.boundary.front().front();
                const auto horizontalY = [&](const ecm::Vec3 &p) { return triangles.zUp ? p.y : p.z; };
                const double scale = settings.metersPerUnit / s.cellSize;
                for (const auto &boundary : map.boundary)
                {
                    ecm::detail::Loop loop;
                    for (const auto &p : boundary)
                        loop.push_back({int32_t(std::llround((p.x - anchor.x) * scale)),
                                        int32_t(std::llround((horizontalY(p) - horizontalY(anchor)) * scale))});
                    cachedLoops.push_back(std::move(loop));
                }
                spacing = std::max(1.0, 0.25 / s.cellSize);
            }
        }
        for (int run = 1; run <= repeats; ++run)
        {
            start = Clock::now();
            const auto axis = ecm::detail::computeMedialAxis(cachedLoops, spacing);
            const double total = elapsed(start);
            if (axis.vertices.size() != expectedVertices || axis.edges.size() != expectedEdges ||
                axis.voronoiEdges != expectedVoronoiEdges)
                throw std::runtime_error("Cached-boundary graph counts differ from the full build.");
            std::printf("cached_boundary,%d,%.3f,0,0,0,%.3f,%.3f,%.3f,0,0\n", run, total, total, axis.diagramMs,
                        axis.extractionMs);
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
