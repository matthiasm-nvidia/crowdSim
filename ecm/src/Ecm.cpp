#include "ecm/Ecm.h"
#include "Contours.h"
#include "Heightfield.h"
#include "MedialAxis.h"
#include "PreparedData.h"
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
}

// Conservative triangle/square intersection. A marker is projected onto the selected
// floor; touching cells count, including footprints thinner than one grid cell.
void markArea(std::vector<uint8_t> &mask, const Area &area, const detail::FloorGrid &grid, UpAxis up)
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
            p[k] = {(v.x - grid.originU) / grid.cellSize, (v.y - grid.originV) / grid.cellSize, 0};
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
                    mask[index] = 1;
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
    data->grid = detail::buildFloor(plane, mesh.indices, floorSettings, stats);
    const auto &grid = data->grid;
    stats.cellSize = grid.cellSize * settings.metersPerUnit;

    data->mask.resize(grid.floor.size());
    for (std::size_t i = 0; i < data->mask.size(); ++i)
        data->mask[i] = !std::isnan(grid.floor[i]);
    auto start = Clock::now();
    for (const auto &area : areas)
        data->areaNumbers.push_back(area.number);
    std::sort(data->areaNumbers.begin(), data->areaNumbers.end());
    data->areaNumbers.erase(std::unique(data->areaNumbers.begin(), data->areaNumbers.end()), data->areaNumbers.end());
    for (const auto number : data->areaNumbers)
    {
        std::vector<uint8_t> membership(grid.floor.size());
        for (const auto &area : areas)
            if (area.number == number)
                markArea(membership, area, grid, settings.up);
        auto &cells = data->areaCells.emplace_back();
        for (std::size_t i = 0; i < membership.size(); ++i)
            if (membership[i])
                cells.push_back(uint32_t(i));
    }
    stats.areaRasterizeMs = msSince(start);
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
        if (grid.walkable(x, y))
        {
            const double height = grid.floor[std::size_t(y) * grid.width + x];
            const double t = (height - o.z) / d.z;
            if (std::isfinite(t) && t >= 0 && t >= current - 1e-9 && t <= end + 1e-9)
            {
                hit = fromPlane(o.x + t * d.x, o.y + t * d.y, height, data.settings.up);
                return true;
            }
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
    const auto key = detail::permissionKey(scene, areaWeights);
    const auto &data = *scene.data_;
    const auto &settings = data.settings;
    const auto &grid = data.grid;
    Map map;
    map.prepared_ = scene.data_;
    map.settings = settings;
    map.areas = data.areas;
    auto &stats = map.stats;
    stats = data.stats;
    stats.rasterizeMs = stats.floorMs = stats.areaRasterizeMs = 0;

    auto start = Clock::now();
    auto mask = data.mask;
    const bool restricted = std::find(key.begin(), key.end(), uint8_t(1)) != key.end();
    // Only forbidden footprints need the stronger simplification constraint. Physical
    // boundaries retain the original voxel-tolerance behavior in every permission variant.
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
    stats.maskMs = msSince(start);
    start = Clock::now();
    // A projected straight boundary can span a full cell diagonal in the conservative
    // rasterization. Allow that envelope for areas so outward simplification can remove
    // the staircase; ordinary physical ECMs retain their original one-cell tolerance.
    const double boundaryTolerance = restricted ? std::sqrt(2.0) : 1.0;
    const auto boundary = detail::extractBoundary(mask, grid.width, grid.height, boundaryTolerance, !restricted,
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
