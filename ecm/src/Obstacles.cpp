#include <ecm/Obstacles.h>
#include "MapBuilder.h"
#include <algorithm>
#include <cmath>
#include <map>
#include <stdexcept>
#include <tuple>
#include <unordered_map>
#include <unordered_set>

namespace ecm
{
namespace
{
struct Column
{
    std::vector<std::pair<double, double>> boundary;
    std::vector<double> crossings;
};

bool closedMesh(const TriangleMesh &mesh, const std::vector<Vec3> &vertices)
{
    // Weld exact duplicate positions: collision meshes often split vertices per face.
    std::map<std::tuple<double,double,double>, uint32_t> positions;
    std::vector<uint32_t> welded;
    welded.reserve(vertices.size());
    for (const auto p : vertices)
    {
        const auto inserted = positions.emplace(std::make_tuple(p.x,p.y,p.z), uint32_t(positions.size()));
        welded.push_back(inserted.first->second);
    }
    std::unordered_map<uint64_t, unsigned> edges;
    for (std::size_t triangle = 0; triangle < mesh.indices.size(); triangle += 3)
    {
        uint32_t ids[3];
        for (int k = 0; k < 3; ++k)
        {
            const auto index = mesh.indices[triangle + k];
            if (index >= vertices.size()) throw std::invalid_argument("Obstacle triangle index out of range.");
            ids[k] = welded[index];
        }
        if (ids[0] == ids[1] || ids[1] == ids[2] || ids[2] == ids[0]) continue;
        for (int k = 0; k < 3; ++k)
        {
            const auto a = std::min(ids[k], ids[(k + 1) % 3]), b = std::max(ids[k], ids[(k + 1) % 3]);
            ++edges[(uint64_t(a) << 32) | b];
        }
    }
    return !edges.empty() && std::all_of(edges.begin(), edges.end(), [](const auto &edge) { return edge.second == 2; });
}

// Clip a triangle against the horizontal cell square, preserving its height range.
// This also retains vertical faces and subcell geometry whose projection has zero area.
std::vector<Vec3> clip(std::vector<Vec3> polygon, int axis, double value, bool greater)
{
    std::vector<Vec3> result;
    if (polygon.empty()) return result;
    const auto coordinate = [axis](Vec3 p) { return axis == 0 ? p.x : p.y; };
    auto a = polygon.back();
    double da = (coordinate(a) - value) * (greater ? 1 : -1);
    for (const auto b : polygon)
    {
        const double db = (coordinate(b) - value) * (greater ? 1 : -1);
        if ((da >= 0) != (db >= 0))
        {
            const double t = da / (da - db);
            result.push_back({a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), a.z + t * (b.z - a.z)});
        }
        if (db >= 0) result.push_back(b);
        a = b;
        da = db;
    }
    return result;
}

void rasterize(const Obstacle &obstacle, const detail::PreparedData &data, std::vector<uint8_t> &blocked)
{
    const auto &mesh = obstacle.mesh;
    if (mesh.indices.size() % 3) throw std::invalid_argument("Obstacle indices must describe triangles.");
    const auto &m = obstacle.transform;
    for (const auto value : m)
        if (!std::isfinite(value)) throw std::invalid_argument("Obstacle transforms must be finite.");
    if (m[3] != 0 || m[7] != 0 || m[11] != 0 || m[15] != 1)
        throw std::invalid_argument("Obstacle transforms must be affine column-major matrices.");
    const auto &grid = data.grid;
    std::vector<Vec3> vertices;
    vertices.reserve(mesh.vertices.size());
    for (const auto p : mesh.vertices)
    {
        const Vec3 world{m[0] * p.x + m[4] * p.y + m[8] * p.z + m[12],
                         m[1] * p.x + m[5] * p.y + m[9] * p.z + m[13],
                         m[2] * p.x + m[6] * p.y + m[10] * p.z + m[14]};
        const auto plane = data.settings.up == UpAxis::Z ? world : Vec3{world.x, world.z, world.y};
        const Vec3 v{(plane.x - grid.originU) / grid.cellSize, (plane.y - grid.originV) / grid.cellSize, plane.z};
        if (!std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z))
            throw std::invalid_argument("Obstacle vertices and transformed coordinates must be finite.");
        vertices.push_back(v);
    }
    const bool solid = closedMesh(mesh, vertices);
    // Sparse columns bound rasterization memory to projected obstacle geometry.
    std::unordered_map<uint32_t, Column> columns;
    for (std::size_t triangle = 0; triangle < mesh.indices.size(); triangle += 3)
    {
        Vec3 p[3];
        for (int k = 0; k < 3; ++k)
        {
            const auto index = mesh.indices[triangle + k];
            p[k] = vertices[index];
        }
        const double loX = std::min({p[0].x, p[1].x, p[2].x}), hiX = std::max({p[0].x, p[1].x, p[2].x});
        const double loY = std::min({p[0].y, p[1].y, p[2].y}), hiY = std::max({p[0].y, p[1].y, p[2].y});
        if (hiX < 0 || hiY < 0 || loX > grid.width || loY > grid.height) continue;
        const int x0 = int(std::clamp(std::ceil(loX) - 1, 0.0, double(grid.width - 1)));
        const int y0 = int(std::clamp(std::ceil(loY) - 1, 0.0, double(grid.height - 1)));
        const int x1 = int(std::clamp(std::floor(hiX), 0.0, double(grid.width - 1)));
        const int y1 = int(std::clamp(std::floor(hiY), 0.0, double(grid.height - 1)));
        const double determinant = (p[1].x - p[0].x) * (p[2].y - p[0].y) -
                                   (p[2].x - p[0].x) * (p[1].y - p[0].y);
        for (int y = y0; y <= y1; ++y)
            for (int x = x0; x <= x1; ++x)
            {
                const auto id = uint32_t(std::size_t(y) * grid.width + x);
                if (data.floors.columns[id].empty()) continue;
                auto polygon = clip({p[0], p[1], p[2]}, 0, x, true);
                polygon = clip(std::move(polygon), 0, x + 1.0, false);
                polygon = clip(std::move(polygon), 1, y, true);
                polygon = clip(std::move(polygon), 1, y + 1.0, false);
                if (polygon.empty()) continue;
                double lo = INFINITY, hi = -INFINITY;
                for (const auto v : polygon) { lo = std::min(lo, v.z); hi = std::max(hi, v.z); }
                auto &column = columns[id];
                column.boundary.push_back({lo, hi});
                if (solid && std::abs(determinant) > 1e-12)
                {
                    const double u = ((x + .5 - p[0].x) * (p[2].y - p[0].y) -
                                      (y + .5 - p[0].y) * (p[2].x - p[0].x)) / determinant;
                    const double v = ((p[1].x - p[0].x) * (y + .5 - p[0].y) -
                                      (p[1].y - p[0].y) * (x + .5 - p[0].x)) / determinant;
                    if (u >= -1e-10 && v >= -1e-10 && u + v <= 1 + 1e-10)
                        column.crossings.push_back(p[0].z + u * (p[1].z - p[0].z) + v * (p[2].z - p[0].z));
                }
            }
    }
    const double actorHeight = data.settings.actorHeight / data.settings.metersPerUnit;
    const double epsilon = 1e-6 / data.settings.metersPerUnit;
    for (auto &[id, column] : columns)
    {
        auto &heights = column.crossings;
        std::sort(heights.begin(), heights.end());
        heights.erase(std::unique(heights.begin(), heights.end(), [epsilon](double a, double b) {
            return std::abs(a - b) < epsilon;
        }), heights.end());
        // Pair ray crossings to fill closed interiors. Boundary spans independently catch
        // thin walls and geometry touching a cell away from its center ray.
        if (solid)
            for (std::size_t i = 1; i < heights.size(); i += 2)
                column.boundary.push_back({heights[i - 1], heights[i]});
        for (const auto surface : data.floors.columns[id])
        {
            const double foot = data.floors.surfaces[surface].height;
            for (const auto &[lo, hi] : column.boundary)
                if (hi > foot + epsilon && lo < foot + actorHeight - epsilon)
                { blocked[surface] = 1; break; }
        }
    }
}
} // namespace

namespace detail
{
struct ObstacleRasterizer
{
    static Map update(const Map &previous, const std::vector<Obstacle> &obstacles)
    {
        if (!previous.prepared_) throw std::invalid_argument("Obstacle updates require a prepared map.");
        const auto &data = *previous.prepared_;
        auto cells = std::make_shared<std::vector<uint8_t>>(data.floors.surfaces.size());
        std::unordered_set<uint64_t> ids;
        for (const auto &obstacle : obstacles)
        {
            if (!ids.insert(obstacle.id).second) throw std::invalid_argument("Obstacle IDs must be unique.");
            rasterize(obstacle, data, *cells);
        }
        std::vector<double> weights(data.areaNumbers.size(), 1);
        for (std::size_t a = 0; a < weights.size(); ++a)
            if (std::find(previous.forbiddenAreas.begin(), previous.forbiddenAreas.end(), data.areaNumbers[a]) !=
                previous.forbiddenAreas.end()) weights[a] = -1;
        PreparedScene scene;
        scene.data_ = previous.prepared_;
        if (std::find(cells->begin(), cells->end(), uint8_t(1)) == cells->end()) cells.reset();
        return MapBuilder::build(scene, weights, std::move(cells), &previous);
    }
};
} // namespace detail

Map updateObstacles(const Map &previous, const std::vector<Obstacle> &obstacles)
{
    return detail::ObstacleRasterizer::update(previous, obstacles);
}
} // namespace ecm
