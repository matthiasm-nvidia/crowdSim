#include "ecm/Ecm.h"
#include "Contours.h"
#include "Heightfield.h"
#include "MedialAxis.h"
#include "PreparedData.h"
#include "LayerNavigation.h"
#include "MapBuilder.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>

namespace ecm
{
namespace
{
using Clock = std::chrono::steady_clock;
double msSince(Clock::time_point start)
{
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

// Plane coordinates: (u, v) horizontal, h up.
Vec3 toPlane(const Vec3 &p, UpAxis up)
{
    return up == UpAxis::Z ? p : Vec3{p.x, p.z, p.y};
}
Vec3 fromPlane(double u, double v, double h, UpAxis up)
{
    return up == UpAxis::Z ? Vec3{u, v, h} : Vec3{u, h, v};
}

void validate(const BuildSettings &s)
{
    const auto positive = [](double value) { return std::isfinite(value) && value > 0; };
    if (!positive(s.actorRadius) || !positive(s.actorHeight) || !positive(s.cellSize) || !positive(s.metersPerUnit))
        throw std::invalid_argument("Actor radius, height, cell size and meters per unit must be positive.");
    if (!std::isfinite(s.maxStepHeight) || s.maxStepHeight < 0)
        throw std::invalid_argument("Maximum step height must be zero or positive.");
    if (!(s.maxSlopeDegrees > 0 && s.maxSlopeDegrees < 90))
        throw std::invalid_argument("Maximum slope must be between 0 and 90 degrees.");
    if (s.maxCells < 16)
        throw std::invalid_argument("The cell budget is too small.");
    if (!std::isfinite(s.minIslandArea) || s.minIslandArea < 0 || !std::isfinite(s.layerOverlap) || s.layerOverlap < 0)
        throw std::invalid_argument("Minimum island area and layer overlap must be finite and nonnegative.");
}

// Conservative triangle/square intersection. Markers attach to the nearest surface
// in height, so a platform marker does not also forbid the floor beneath it.
void markArea(std::vector<uint8_t> &mask, const Area &area, const detail::FloorGrid &grid, UpAxis up,
              const detail::FloorLayers &floors)
{
    const auto &mesh = area.mesh;
    if (mesh.indices.size() % 3)
        throw std::invalid_argument("Area marker indices must describe triangles.");
    for (const auto &p : mesh.vertices)
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
            throw std::invalid_argument("Area marker vertices must be finite.");
    for (std::size_t i = 0; i < mesh.indices.size(); i += 3)
    {
        Vec3 p[3];
        double loX = INFINITY, loY = INFINITY, hiX = -INFINITY, hiY = -INFINITY;
        for (int k = 0; k < 3; ++k)
        {
            if (mesh.indices[i + k] >= mesh.vertices.size())
                throw std::invalid_argument("Area marker index out of range.");
            const auto v = toPlane(mesh.vertices[mesh.indices[i + k]], up);
            p[k] = {(v.x - grid.originU) / grid.cellSize, (v.y - grid.originV) / grid.cellSize, v.z};
            if (!std::isfinite(p[k].x) || !std::isfinite(p[k].y))
                throw std::invalid_argument("Area marker coordinates exceed the grid range.");
            loX = std::min(loX, p[k].x);
            loY = std::min(loY, p[k].y);
            hiX = std::max(hiX, p[k].x);
            hiY = std::max(hiY, p[k].y);
        }
        if (std::abs((p[1].x - p[0].x) * (p[2].y - p[0].y) -
                     (p[2].x - p[0].x) * (p[1].y - p[0].y)) < 1e-12)
            continue; // vertical faces have no projected area
        if (hiX < 0 || hiY < 0 || loX > grid.width || loY > grid.height)
            continue;
        constexpr double epsilon = 1e-9;
        const int x0 = int(std::clamp(std::ceil(loX - epsilon) - 1, 0.0, double(grid.width - 1)));
        const int y0 = int(std::clamp(std::ceil(loY - epsilon) - 1, 0.0, double(grid.height - 1)));
        const int x1 = int(std::clamp(std::floor(hiX + epsilon), 0.0, double(grid.width - 1)));
        const int y1 = int(std::clamp(std::floor(hiY + epsilon), 0.0, double(grid.height - 1)));
        for (int y = y0; y <= y1; ++y)
            for (int x = x0; x <= x1; ++x)
            {
                const auto index = std::size_t(y) * grid.width + x;
                if (!grid.walkable(x, y) || mask[index])
                    continue;
                bool hit = true;
                for (int k = 0; k < 3 && hit; ++k)
                {
                    const auto &a = p[k], &b = p[(k + 1) % 3];
                    const double nx = a.y - b.y, ny = b.x - a.x;
                    const double centre = nx * (x + 0.5) + ny * (y + 0.5);
                    const double extent = 0.5 * (std::abs(nx) + std::abs(ny));
                    double lo = INFINITY, hi = -INFINITY;
                    for (const auto &v : p)
                    {
                        const double d = nx * v.x + ny * v.y;
                        lo = std::min(lo, d);
                        hi = std::max(hi, d);
                    }
                    hit = hi >= centre - extent - epsilon && lo <= centre + extent + epsilon;
                }
                if (hit)
                {
                    const double determinant = (p[1].x - p[0].x) * (p[2].y - p[0].y) -
                                               (p[2].x - p[0].x) * (p[1].y - p[0].y);
                    const double u = ((x + 0.5 - p[0].x) * (p[2].y - p[0].y) -
                                      (y + 0.5 - p[0].y) * (p[2].x - p[0].x)) / determinant;
                    const double v = ((p[1].x - p[0].x) * (y + 0.5 - p[0].y) -
                                      (p[1].y - p[0].y) * (x + 0.5 - p[0].x)) / determinant;
                    double height = p[0].z + u * (p[1].z - p[0].z) + v * (p[2].z - p[0].z);
                    if (u < 0 || v < 0 || u + v > 1)
                    {
                        // A subcell marker may touch only the cell's corner. Use its closest
                        // triangle point instead of extrapolating a sloped plane to the centre.
                        double nearest2 = INFINITY;
                        for (int k = 0; k < 3; ++k)
                        {
                            const auto &a = p[k], &b = p[(k + 1) % 3];
                            const double dx = b.x - a.x, dy = b.y - a.y;
                            const double t = std::clamp(((x + 0.5 - a.x) * dx + (y + 0.5 - a.y) * dy) /
                                                        (dx * dx + dy * dy), 0.0, 1.0);
                            const double qx = a.x + t * dx - x - 0.5, qy = a.y + t * dy - y - 0.5;
                            if (qx * qx + qy * qy < nearest2)
                            {
                                nearest2 = qx * qx + qy * qy;
                                height = a.z + t * (b.z - a.z);
                            }
                        }
                    }
                    uint32_t nearest = uint32_t(-1);
                    double distance = INFINITY;
                    for (const auto id : floors.columns[index])
                    {
                        const double d = std::abs(floors.surfaces[id].height - height);
                        if (d < distance)
                        {
                            distance = d;
                            nearest = id;
                        }
                    }
                    if (nearest == grid.surfaceIds[index])
                        mask[index] = 1;
                }
            }
    }
}
} // namespace

namespace detail
{
std::vector<uint8_t> permissionKey(const PreparedScene &scene, const std::vector<double> &weights)
{
    if (weights.size() != scene.areaNumbers().size())
        throw std::invalid_argument("Expected exactly one weight per prepared area number.");
    std::vector<uint8_t> key;
    key.reserve(weights.size());
    for (const double weight : weights)
    {
        if (!std::isfinite(weight) || !(weight == -1 || weight >= 1))
            throw std::invalid_argument("Area weights must be finite and either -1 or >= 1.");
        key.push_back(weight == -1);
    }
    return key;
}
}

const std::vector<int32_t> &PreparedScene::areaNumbers() const
{
    if (!data_)
        throw std::invalid_argument("Scene has not been prepared.");
    return data_->areaNumbers;
}
const BuildSettings &PreparedScene::settings() const
{
    if (!data_)
        throw std::invalid_argument("Scene has not been prepared.");
    return data_->settings;
}
const BuildStats &PreparedScene::stats() const
{
    if (!data_)
        throw std::invalid_argument("Scene has not been prepared.");
    return data_->stats;
}

PreparedScene prepare(const TriangleMesh &mesh, const BuildSettings &settings, const std::vector<Area> &areas)
{
    validate(settings);
    auto data = std::make_shared<detail::PreparedData>();
    data->settings = settings;
    data->areas = areas;
    auto &stats = data->stats;
    stats.triangles = mesh.indices.size() / 3;
    if (mesh.indices.size() % 3)
        throw std::invalid_argument("Mesh indices must describe triangles.");
    for (const uint32_t index : mesh.indices)
        if (index >= mesh.vertices.size())
            throw std::invalid_argument("Triangle index out of range.");

    std::vector<Vec3> plane;
    plane.reserve(mesh.vertices.size());
    for (const auto &p : mesh.vertices)
    {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
            throw std::invalid_argument("Mesh vertices must be finite.");
        plane.push_back(toPlane(p, settings.up));
    }
    const double units = 1 / settings.metersPerUnit; // stage units per meter
    detail::FloorSettings floorSettings;
    floorSettings.cellSize = settings.cellSize * units;
    floorSettings.actorHeight = settings.actorHeight * units;
    floorSettings.maxStep = settings.maxStepHeight * units;
    floorSettings.cosMaxSlope = std::cos(settings.maxSlopeDegrees * 3.14159265358979323846 / 180);
    floorSettings.maxCells = settings.maxCells;
    floorSettings.minIslandArea = settings.minIslandArea * units * units;
    floorSettings.overlap = settings.layerOverlap * units;
    data->floors = detail::buildFloors(plane, mesh.indices, floorSettings, stats);
    stats.layerCount = data->floors.layers.size();
    stats.cellSize = data->floors.layers.front().cellSize * settings.metersPerUnit;
    for (uint32_t id = 0; id < data->floors.surfaces.size(); ++id)
        for (const auto neighbor : data->floors.surfaces[id].neighbors)
            if (neighbor > id && data->floors.surfaces[id].layer != data->floors.surfaces[neighbor].layer)
                ++stats.portalCount;
    auto start = Clock::now();
    for (const auto &area : areas)
        data->areaNumbers.push_back(area.number);
    std::sort(data->areaNumbers.begin(), data->areaNumbers.end());
    data->areaNumbers.erase(std::unique(data->areaNumbers.begin(), data->areaNumbers.end()), data->areaNumbers.end());
    for (auto &grid : data->floors.layers)
    {
        auto child = std::make_shared<detail::PreparedData>();
        child->settings = settings;
        child->stats = stats;
        child->stats.layerCount = 1;
        child->stats.portalCount = 0;
        child->areas = areas;
        child->areaNumbers = data->areaNumbers;
        child->mask.resize(grid.floor.size());
        for (std::size_t i = 0; i < child->mask.size(); ++i)
            child->mask[i] = !std::isnan(grid.floor[i]);
        for (const auto number : data->areaNumbers)
        {
            std::vector<uint8_t> membership(grid.floor.size());
            for (const auto &area : areas)
                if (area.number == number)
                    markArea(membership, area, grid, settings.up, data->floors);
            auto &cells = child->areaCells.emplace_back();
            for (std::size_t i = 0; i < membership.size(); ++i)
                if (membership[i])
                    cells.push_back(uint32_t(i));
        }
        child->grid = std::move(grid);
        data->layers.push_back(std::move(child));
    }
    if (data->layers.size() == 1)
    {
        auto child = std::const_pointer_cast<detail::PreparedData>(data->layers.front());
        child->floors = std::move(data->floors);
        data = std::move(child);
    }
    else
    {
        // Root grid stores only common coordinates; the children own dense chart arrays.
        // (The grids in data->floors.layers were moved into the children.)
        const auto &first = data->layers.front()->grid;
        data->grid.width = first.width;
        data->grid.height = first.height;
        data->grid.originU = first.originU;
        data->grid.originV = first.originV;
        data->grid.cellSize = first.cellSize;
        data->floors.layers.clear();
        data->mask.assign(data->floors.surfaces.size(), 1);
        data->areaCells.resize(data->areaNumbers.size());
        // Root area membership is per surface; overlapping charts mark shared surfaces twice.
        for (const auto &child : data->layers)
            for (std::size_t a = 0; a < child->areaCells.size(); ++a)
                for (const auto column : child->areaCells[a])
                    data->areaCells[a].push_back(child->grid.surfaceIds[column]);
        for (auto &cells : data->areaCells)
        {
            std::sort(cells.begin(), cells.end());
            cells.erase(std::unique(cells.begin(), cells.end()), cells.end());
        }
    }
    data->stats.areaRasterizeMs = msSince(start);
    PreparedScene scene;
    scene.data_ = std::move(data);
    return scene;
}

bool raycastFloor(const PreparedScene &scene, const Vec3 &origin, const Vec3 &direction, Vec3 &hit)
{
    hit = {};
    const auto finite = [](Vec3 p) { return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z); };
    if (!scene || !finite(origin) || !finite(direction))
        return false;
    const auto &data = *scene.data_;
    const auto &grid = data.grid;
    auto o = toPlane(origin, data.settings.up), d = toPlane(direction, data.settings.up);
    const double length = std::hypot(std::hypot(d.x, d.y), d.z);
    if (!(length > 0) || !std::isfinite(length))
        return false;
    d = {d.x / length, d.y / length, d.z / length};
    if (std::abs(d.z) < 1e-15)
        return false; // no unique intersection with horizontal cell surfaces
    double enter = 0, leave = INFINITY;
    const auto slab = [&](double p, double v, double lo, double hi) {
        if (v == 0)
            return p >= lo && p <= hi;
        double a = (lo - p) / v, b = (hi - p) / v;
        if (a > b) std::swap(a, b);
        enter = std::max(enter, a);
        leave = std::min(leave, b);
        return enter <= leave;
    };
    if (!slab(o.x, d.x, grid.originU, grid.originU + grid.width * grid.cellSize) ||
        !slab(o.y, d.y, grid.originV, grid.originV + grid.height * grid.cellSize))
        return false;
    if (!std::isfinite(enter))
        return false;
    const auto cell = [&](double p, double v, double base, int count) {
        const double coordinate = (p - base) / grid.cellSize;
        return std::clamp(int(std::floor(std::nextafter(coordinate, v < 0 ? -INFINITY : INFINITY))), 0, count - 1);
    };
    int x = cell(o.x + enter * d.x, d.x, grid.originU, grid.width);
    int y = cell(o.y + enter * d.y, d.y, grid.originV, grid.height);
    const int stepX = d.x > 0 ? 1 : d.x < 0 ? -1 : 0;
    const int stepY = d.y > 0 ? 1 : d.y < 0 ? -1 : 0;
    double nextX = stepX ? (grid.originU + (x + (stepX > 0)) * grid.cellSize - o.x) / d.x : INFINITY;
    double nextY = stepY ? (grid.originV + (y + (stepY > 0)) * grid.cellSize - o.y) / d.y : INFINITY;
    const double deltaX = stepX ? grid.cellSize / std::abs(d.x) : INFINITY;
    const double deltaY = stepY ? grid.cellSize / std::abs(d.y) : INFINITY;
    double current = enter;
    while (x >= 0 && y >= 0 && x < grid.width && y < grid.height && current <= leave)
    {
        const double end = std::min({nextX, nextY, leave});
        const auto column = std::size_t(y) * grid.width + x;
        double first = INFINITY, height = 0;
        const auto consider = [&](double h) {
            const double t = (h - o.z) / d.z;
            if (std::isfinite(t) && t >= 0 && t >= current - 1e-9 && t <= end + 1e-9 && t < first)
            {
                first = t;
                height = h;
            }
        };
        if (!data.floors.columns.empty())
        {
            for (const auto id : data.floors.columns[column])
                consider(data.floors.surfaces[id].height);
        }
        else if (grid.walkable(x, y))
            consider(grid.floor[column]);
        if (std::isfinite(first))
        {
            hit = fromPlane(o.x + first * d.x, o.y + first * d.y, height, data.settings.up);
            return true;
        }
        if (!std::isfinite(end) || end >= leave)
            break;
        current = end;
        const bool advanceX = nextX <= nextY, advanceY = nextY <= nextX;
        if (advanceX) { x += stepX; nextX += deltaX; }
        if (advanceY) { y += stepY; nextY += deltaY; }
    }
    return false;
}

Map build(const PreparedScene &scene, const std::vector<double> &areaWeights)
{
    return detail::MapBuilder::build(scene, areaWeights);
}

Map detail::MapBuilder::build(const PreparedScene &scene, const std::vector<double> &areaWeights,
                            std::shared_ptr<const std::vector<uint8_t>> obstacles, const Map *previous)
{
    const auto key = detail::permissionKey(scene, areaWeights);
    const auto &data = *scene.data_;
    const auto &settings = data.settings;
    if (data.layers.size() > 1)
    {
        Map map;
        map.prepared_ = scene.data_;
        map.settings = settings;
        map.areas = data.areas;
        map.stats = data.stats;
        map.stats.rasterizeMs = map.stats.floorMs = map.stats.areaRasterizeMs = 0;
        for (std::size_t a = 0; a < key.size(); ++a)
            if (key[a])
                map.forbiddenAreas.push_back(data.areaNumbers[a]);
        map.obstacleCells_ = obstacles;
        for (std::size_t chart = 0; chart < data.layers.size(); ++chart)
        {
            PreparedScene child;
            child.data_ = data.layers[chart];
            auto built = build(child, areaWeights, obstacles, previous ? &previous->layers[chart] : nullptr);
            map.stats.rebuiltCharts += built.stats.rebuiltCharts;
            map.stats.reusedCharts += built.stats.reusedCharts;
            const auto vertexOffset = uint32_t(map.vertices.size()), edgeOffset = uint32_t(map.edges.size());
            for (auto vertex : built.vertices)
            {
                for (auto &edge : vertex.edges)
                    edge += edgeOffset;
                map.vertices.push_back(std::move(vertex));
            }
            for (auto edge : built.edges)
            {
                edge.from += vertexOffset;
                edge.to += vertexOffset;
                map.edges.push_back(std::move(edge));
            }
            map.boundary.insert(map.boundary.end(), built.boundary.begin(), built.boundary.end());
            auto &stats = map.stats;
            const auto &s = built.stats;
            stats.boundaryLoops += s.boundaryLoops;
            stats.boundarySegments += s.boundarySegments;
            stats.voronoiEdges += s.voronoiEdges;
            stats.maskMs += s.maskMs;
            stats.contourMs += s.contourMs;
            stats.voronoiMs += s.voronoiMs;
            stats.voronoiDiagramMs += s.voronoiDiagramMs;
            stats.medialAxisMs += s.medialAxisMs;
            stats.graphMs += s.graphMs;
            map.layers.push_back(std::move(built));
        }
        // Count physical surfaces once, although chart overlaps share them.
        std::vector<uint8_t> blocked(data.floors.surfaces.size());
        if (obstacles) blocked = *obstacles;
        for (std::size_t a = 0; a < key.size(); ++a)
            if (key[a])
                for (const auto s : data.areaCells[a])
                    blocked[s] = 1;
        map.stats.walkableCells = std::size_t(std::count(blocked.begin(), blocked.end(), uint8_t(0)));
        map.stats.obstacleCells = obstacles ? std::count(obstacles->begin(), obstacles->end(), uint8_t(1)) : 0;
        const auto navigationStart = Clock::now();
        map.navigation_ = previous && map.stats.rebuiltCharts == 0 ? previous->navigation_ : detail::buildLayerNavigation(map);
        map.stats.graphMs += msSince(navigationStart);
        return map;
    }
    const auto &grid = data.grid;
    const auto blocked = [](const auto &cells, uint32_t surface) {
        return surface != uint32_t(-1) && cells && (*cells)[surface];
    };
    Map map;
    map.prepared_ = scene.data_;
    map.obstacleCells_ = obstacles;
    map.settings = settings;
    map.areas = data.areas;
    auto &stats = map.stats;
    stats = data.stats;
    stats.rasterizeMs = stats.floorMs = stats.areaRasterizeMs = 0;

    auto start = Clock::now();
    auto mask = data.mask;
    const bool obstacleInChart = obstacles && std::any_of(grid.surfaceIds.begin(), grid.surfaceIds.end(),
        [&](uint32_t surface) { return blocked(obstacles, surface); });
    const bool restricted = obstacleInChart || std::find(key.begin(), key.end(), uint8_t(1)) != key.end();
    // Subtracted footprints need conservative simplification; physical-only maps retain
    // their original voxel-tolerance behavior.
    std::vector<uint8_t> simplificationMask(restricted ? mask.size() : 0, 1);
    for (std::size_t area = 0; area < key.size(); ++area)
        if (key[area])
        {
            map.forbiddenAreas.push_back(data.areaNumbers[area]);
            for (const auto cell : data.areaCells[area])
            {
                mask[cell] = 0;
                simplificationMask[cell] = 0;
            }
        }
    if (previous)
    {
        bool changed = false;
        for (std::size_t cell = 0; cell < mask.size() && !changed; ++cell)
            if (mask[cell])
                changed = blocked(obstacles, grid.surfaceIds[cell]) != blocked(previous->obstacleCells_, grid.surfaceIds[cell]);
        if (!changed)
        {
            Map reused = *previous;
            reused.obstacleCells_ = std::move(obstacles);
            reused.stats.rebuiltCharts = 0;
            reused.stats.reusedCharts = 1;
            reused.stats.obstacleCells = reused.obstacleCells_ ?
                std::count(reused.obstacleCells_->begin(), reused.obstacleCells_->end(), uint8_t(1)) : 0;
            reused.stats.rasterizeMs = reused.stats.floorMs = reused.stats.areaRasterizeMs = 0;
            reused.stats.contourMs = reused.stats.voronoiMs = reused.stats.graphMs = 0;
            reused.stats.voronoiDiagramMs = reused.stats.medialAxisMs = 0;
            reused.stats.maskMs = msSince(start);
            return reused;
        }
    }
    if (obstacleInChart)
        for (std::size_t cell = 0; cell < mask.size(); ++cell)
            if (blocked(obstacles, grid.surfaceIds[cell]))
            {
                mask[cell] = 0;
                simplificationMask[cell] = 0;
            }
    stats.rebuiltCharts = previous ? 1 : 0;
    stats.obstacleCells = obstacles ? std::count(obstacles->begin(), obstacles->end(), uint8_t(1)) : 0;
    stats.maskMs = msSince(start);
    start = Clock::now();
    // A projected straight boundary can span a full cell diagonal in the conservative
    // rasterization. Allow that envelope for areas so outward simplification can remove
    // the staircase; ordinary physical ECMs retain their original one-cell tolerance.
    const double boundaryTolerance = restricted ? std::sqrt(2.0) : 1.0;
    const auto boundary = detail::extractBoundary(mask, grid.width, grid.height, boundaryTolerance, false,
                                                  restricted ? &simplificationMask : nullptr);
    stats.walkableCells = boundary.freeCells;
    stats.boundaryLoops = boundary.loops.size();
    for (const auto &loop : boundary.loops)
        stats.boundarySegments += loop.size();
    stats.contourMs = msSince(start);

    start = Clock::now();
    // Sample curved edges about every 25 cm, and at least every other cell.
    const double spacing = std::max(1.0, 0.25 / stats.cellSize);
    const auto axis = detail::computeMedialAxis(boundary.loops, spacing);
    stats.voronoiEdges = axis.voronoiEdges;
    stats.voronoiMs = msSince(start);
    stats.voronoiDiagramMs = axis.diagramMs;
    stats.medialAxisMs = axis.extractionMs;

    start = Clock::now();
    // Grid corner (x, y) to world, lifted onto the floor.
    const auto world = [&](double x, double y, double fallback) {
        double h = grid.heightAt(x, y);
        if (std::isnan(h))
            h = fallback;
        return fromPlane(grid.originU + x * grid.cellSize, grid.originV + y * grid.cellSize, h, settings.up);
    };
    const double meters = grid.cellSize * settings.metersPerUnit; // meters per cell
    for (const auto &v : axis.vertices)
        map.vertices.push_back({world(v.x, v.y, stats.floorHeight), v.clearance * meters, {}});
    for (const auto &e : axis.edges)
    {
        Edge edge;
        edge.from = e.from;
        edge.to = e.to;
        edge.minClearance = INFINITY;
        double previousHeight = stats.floorHeight;
        for (std::size_t i = 0; i < e.samples.size(); ++i)
        {
            const auto &s = e.samples[i];
            Sample out;
            out.position = world(s.x, s.y, previousHeight);
            previousHeight = toPlane(out.position, settings.up).z;
            out.left = world(s.leftX, s.leftY, previousHeight);
            out.right = world(s.rightX, s.rightY, previousHeight);
            out.clearance = s.clearance * meters;
            out.event = s.event;
            edge.minClearance = std::min(edge.minClearance, out.clearance);
            if (i)
                edge.length += std::hypot(s.x - e.samples[i - 1].x, s.y - e.samples[i - 1].y) * meters;
            edge.samples.push_back(out);
        }
        const uint32_t id = uint32_t(map.edges.size());
        map.vertices[edge.from].edges.push_back(id);
        if (edge.to != edge.from)
            map.vertices[edge.to].edges.push_back(id);
        map.edges.push_back(std::move(edge));
    }
    for (const auto &loop : boundary.loops)
    {
        std::vector<Vec3> points;
        for (const auto &p : loop)
            points.push_back(world(p.x, p.y, stats.floorHeight));
        map.boundary.push_back(std::move(points));
    }
    stats.graphMs = msSince(start);
    return map;
}

Map build(const TriangleMesh &mesh, const BuildSettings &settings, const std::vector<Area> &areas)
{
    const auto scene = prepare(mesh, settings, areas);
    auto map = build(scene, std::vector<double>(scene.areaNumbers().size(), 1));
    map.stats.rasterizeMs = scene.stats().rasterizeMs;
    map.stats.floorMs = scene.stats().floorMs;
    map.stats.areaRasterizeMs = scene.stats().areaRasterizeMs;
    return map;
}
} // namespace ecm
