#pragma once
// Explicit Corridor Maps (Geraerts 2010) for walkable surfaces of an arbitrary triangle soup.
//
// Pipeline: triangles -> voxel heightfield -> connected surfaces and planar layers -> free-space
// boundary polygons -> segment Voronoi diagram -> medial axis annotated with clearance and the
// closest obstacle points on either side. Nothing here depends on USD or the viewer.
#include <cstdint>
#include <future>
#include <memory>
#include <string>
#include <vector>

namespace ecm
{
class PreparedScene;
class GroundQuery;
namespace detail
{
struct PreparedData;
struct PathQuery;
struct MultiLayerQuery;
struct LayerNavigation;
struct MapBuilder;
struct ObstacleRasterizer;
}
struct Vec3
{
    double x = 0, y = 0, z = 0;
};

enum class UpAxis
{
    Y,
    Z
};

// World-space triangles in stage units. Winding and normals are ignored.
struct TriangleMesh
{
    std::vector<Vec3> vertices;
    std::vector<uint32_t> indices; // three per triangle
};

// Semantic area marker in world space, never physical geometry.
struct Area
{
    int32_t number = 0;
    TriangleMesh mesh;
};

struct BuildSettings
{
    // Actor parameters, in meters / degrees.
    double actorRadius = 0.3;
    double actorHeight = 1.8;
    double maxSlopeDegrees = 45;
    double maxStepHeight = 0.4;
    // Horizontal voxel size in meters. Grows automatically when the grid would exceed maxCells.
    double cellSize = 0.05;
    std::size_t maxCells = std::size_t(4096) * 4096;
    // Walkable components not connected to anything else are kept only if their area reaches this,
    // in square meters (the largest component is always kept). Filters table tops, pillar caps and
    // the inside of small closed shells while retaining e.g. elevator-only floors.
    double minIslandArea = 10;
    // Each navigation layer's chart extends this far (meters) across its seams onto physically
    // connected surfaces of other layers. Routes switch layers inside these overlaps, so it must
    // exceed about twice the largest actor radius that should pass between layers.
    double layerOverlap = 3;
    // Scene description.
    UpAxis up = UpAxis::Y;
    double metersPerUnit = 1;
};

// One point along a medial-axis edge. Positions are world space (stage units) on the floor;
// clearance is in meters. left/right are the closest obstacle points when walking from the
// edge's start vertex to its end vertex.
struct Sample
{
    Vec3 position;
    double clearance = 0;
    Vec3 left, right;
    bool event = false; // a Voronoi vertex: the closest obstacle feature changes here
};

struct Vertex
{
    Vec3 position;
    double clearance = 0; // meters
    std::vector<uint32_t> edges;
};

struct Edge
{
    uint32_t from = 0, to = 0;
    std::vector<Sample> samples; // first and last coincide with the end vertices
    double length = 0;           // meters
    double minClearance = 0;     // meters
};

struct BuildStats
{
    std::size_t triangles = 0;
    int gridWidth = 0, gridHeight = 0;
    double cellSize = 0; // meters, after automatic growth
    std::size_t walkableCells = 0;
    std::size_t layerCount = 0; // planar navigation charts; may contain disconnected components
    std::size_t portalCount = 0; // traversable cell-neighbor links crossing chart boundaries
    std::size_t boundaryLoops = 0, boundarySegments = 0;
    std::size_t voronoiEdges = 0;
    double floorHeight = 0; // stage units, median of the retained physical surfaces
    double rasterizeMs = 0, floorMs = 0, contourMs = 0, voronoiMs = 0, graphMs = 0;
    // Subtimings of voronoiMs: site setup/diagram construction, then medial-axis extraction/sampling.
    double voronoiDiagramMs = 0, medialAxisMs = 0;
    double areaRasterizeMs = 0, maskMs = 0;
    // Last obstacle update: charts reconstructed or retained, and blocked physical surfaces.
    std::size_t rebuiltCharts = 0, reusedCharts = 0, obstacleCells = 0;
};

struct Map
{
    // Multi-layer maps retain each chart's ECM. A chart is one planar layer plus an overlap band
    // (BuildSettings::layerOverlap) across its seams, so neighboring charts' graphs duplicate the
    // overlap. The vectors below concatenate the chart graphs for rendering.
    // Empty for a single-layer map. Layer indices are stable across permission variants.
    std::vector<Map> layers;
    std::vector<Vertex> vertices;
    std::vector<Edge> edges;
    // Free-space boundary (obstacle outlines) at floor height, closed loops without a repeated end point.
    std::vector<std::vector<Vec3>> boundary;
    BuildStats stats;
    BuildSettings settings;
    // Semantic markers and the forbidden IDs used to construct this map.
    std::vector<Area> areas;
    std::vector<int32_t> forbiddenAreas;
    bool empty() const
    {
        return edges.empty();
    }

  private:
    std::shared_ptr<const detail::PreparedData> prepared_;
    std::shared_ptr<const detail::LayerNavigation> navigation_;
    // Obstacle occupancy by physical surface ID. Physical preparation remains unchanged.
    std::shared_ptr<const std::vector<uint8_t>> obstacleCells_;
    friend struct detail::MapBuilder;
    friend struct detail::ObstacleRasterizer;
    friend Map build(const PreparedScene &, const std::vector<double> &);
    friend struct detail::PathQuery;
    friend struct detail::MultiLayerQuery;
    friend void preparePathQueries(const Map &, double);
    friend class GroundQuery;
};

struct Retraction
{
    Vec3 position; // A' on the sampled medial axis, in world/stage units
    Vec3 nearestObstacle; // nearest boundary point to the input A
    uint32_t edge = uint32_t(-1);
    std::size_t segment = 0; // samples[segment] -> samples[segment + 1]
    double parameter = 0; // interpolation parameter on that segment
};

enum class SmoothingMethod
{
    Corridor,
    NeighborAverage
};

struct PathSettings
{
    double sampleSpacing = 0.1; // maximum distance between returned points, in meters
    double actorRadius = 0; // horizontal clearance in meters; zero plans for a point
    std::size_t maxPoints = 1000000; // sampling budget; throws std::length_error if exceeded
    bool smooth = false; // enable the selected smoothing method; false preserves the axis route
    double wallClearance = 0.3; // preferred extra clearance beyond actorRadius, in meters (smooth mode)
    double turnRadius = 0.75; // maximum corner trim distance in meters; zero disables rounding
    SmoothingMethod smoothingMethod = SmoothingMethod::Corridor; // used when smooth=true
    double averagingSpacing = 0.25; // initial approximately uniform horizontal spacing, meters
    std::size_t averagingIterations = 20; // sequential averaging sweeps, 0..10000
    double averagingRelaxation = 1.8; // (0,2]; unsafe/non-shortening steps are reduced
};

struct Path
{
    std::vector<Vec3> points; // world/stage units; smoothed routes need not pass through A'/B'
    Retraction startRetraction, goalRetraction;
    // Indices into points in axis mode only; both are size_t(-1) for a smoothed path
    // or a route that changes layers.
    std::size_t startOnAxisIndex = 0, goalOnAxisIndex = 0;
    double length = 0; // length of the returned 3D polyline, in meters
};

// ECM.pdf section 3: extend the ray nearestObstacle -> point to its first axis hit.
// Uses the stored sampled curves, not a nearest-axis-point snap. Returns false for
// points outside free space, insufficient clearance, or no valid connector.
bool retractPoint(const Map &map, const Vec3 &point, Retraction &result, double actorRadius = 0);

// Controller-independent, unweighted shortest route on the sampled medial axis between
// retractions, optionally shortened and rounded inside a clearance corridor.
// No terrain triangle traversal or other actors. Obstacle updates produce new map snapshots.
// Endpoints are vertically projected onto the closest prepared surface by height. Outside/blocked
// endpoints and disconnected routes return false and clear result. Bad settings throw.
// Axis mode preserves bends and A'/B'. In both modes actorRadius is checked on
// entire segments, including endpoint connections, independently of sample spacing.
// Coincident projected endpoints return one point without a retraction (edge == -1).
// With smooth=true, use shortcuts inside a conservative disk corridor and collision-checked
// quadratic corner rounding. actorRadius is mandatory; wallClearance is a preference,
// reduced near endpoints and bottlenecks. Retractions remain available as metadata.
// NeighborAverage instead resamples and sequentially averages neighbors with fixed
// endpoints, backtracking for clearance and length. turnRadius applies to Corridor only.
// Multi-layer queries search the charts' medial axes together with transfer points: positions
// in chart overlaps that keep the most clearance in both charts. Each leg of the route is an
// ordinary single-chart ECM path (axis or smoothed) and legs join at transfer points.
// Retractions refer to the first and last leg, offset into the aggregate edge list.
bool findPath(const Map &map, const Vec3 &start, const Vec3 &goal, Path &result,
              const PathSettings &settings = {});

// Prepare the shared multi-layer transfer graph (leg costs between transfer points) for an
// actor radius, in meters.
// Call during actor setup (or on a loading worker) for each distinct radius in use.
// Map construction prepares BuildSettings::actorRadius. An unprepared radius is
// prepared synchronously by its first query; subsequent queries share that graph.
// Safe to call concurrently. Single-layer maps need no additional preparation.
void preparePathQueries(const Map &map, double actorRadius);

// Immutable, shareable floor heights/walkability and sparse area-cell membership.
// Recreate when geometry, areas, height, slope, step, units, or grid settings change.
class PreparedScene
{
  public:
    PreparedScene() = default;
    explicit operator bool() const { return bool(data_); }
    const std::vector<int32_t> &areaNumbers() const; // sorted, unique IDs: the order of actor weights
    const BuildSettings &settings() const;
    const BuildStats &stats() const; // one-time preprocessing costs

  private:
    std::shared_ptr<const detail::PreparedData> data_;
    friend PreparedScene prepare(const TriangleMesh &, const BuildSettings &, const std::vector<Area> &);
    friend Map build(const PreparedScene &, const std::vector<double> &);
    friend bool raycastFloor(const PreparedScene &, const Vec3 &, const Vec3 &, Vec3 &);
    friend struct detail::MapBuilder;
    friend struct detail::ObstacleRasterizer;
};

PreparedScene prepare(const TriangleMesh &mesh, const BuildSettings &settings, const std::vector<Area> &areas = {});
// Closest nonnegative ray hit on the physical prepared floor's horizontal cell surfaces.
// Direction need not be normalized. Walls, markers, overlays and area permissions are
// excluded. A hit in a forbidden area is valid for picking but cannot start a path there.
// Returns false for an unprepared scene, nonfinite/zero ray, parallel ray, or a miss.
bool raycastFloor(const PreparedScene &scene, const Vec3 &origin, const Vec3 &direction, Vec3 &hit);
// Exactly one finite weight per areaNumbers(): -1 (forbidden) or >= 1 (allowed).
// Positive costs do not change geometry; the caller retains them for future path searches.
// Keeps all remaining connected components. A completely blocked floor returns an empty Map.
Map build(const PreparedScene &scene, const std::vector<double> &areaWeights);

// One worker builds only requested permission variants. Repeated requests, including those
// still pending, share a future. Positive weights share an ECM when their forbidden IDs match.
// request() never waits for construction; future.get() can block and should only be used once
// ready on a simulation thread. Destruction cancels queued jobs and joins the current build.
class MapCache
{
  public:
    using Result = std::shared_ptr<const Map>;
    using Future = std::shared_future<Result>;
    explicit MapCache(PreparedScene scene);
    ~MapCache();
    MapCache(const MapCache &) = delete;
    MapCache &operator=(const MapCache &) = delete;
    Future request(const std::vector<double> &areaWeights);
    const PreparedScene &scene() const;
    std::size_t size() const; // cached + pending variants

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

// Throws std::invalid_argument for bad settings and std::runtime_error when no floor is found.
// Convenience: preprocess and build the all-allowed variant synchronously.
Map build(const TriangleMesh &mesh, const BuildSettings &settings, const std::vector<Area> &areas = {});
} // namespace ecm
