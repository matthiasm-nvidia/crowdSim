#include "Heightfield.h"
#include <algorithm>
#include <chrono>
#include <limits>
#include <queue>
#include <stdexcept>

namespace ecm::detail
{
namespace
{
using Clock = std::chrono::steady_clock;
double msSince(Clock::time_point start)
{
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

// Solid vertical interval in one grid column. `walkable` describes its top surface.
struct Span
{
    float lo, hi;
    int32_t next;
    uint8_t walkable;
};

class Heightfield
{
  public:
    Heightfield(int width, int height, float mergeTolerance)
        : width(width), height(height), heads(std::size_t(width) * height, -1), mergeTolerance(mergeTolerance)
    {
    }
    // Inserts a span into a column, merging every span it overlaps. When merged tops are within
    // the step height either walkable flag wins; otherwise the higher top decides.
    void add(std::size_t column, float lo, float hi, bool walkable)
    {
        int32_t previous = -1, current = heads[column];
        while (current != -1)
        {
            const Span &span = spans[current];
            if (span.lo > hi)
                break;
            if (span.hi < lo)
            {
                previous = current;
                current = span.next;
                continue;
            }
            lo = std::min(lo, span.lo);
            if (std::abs(span.hi - hi) <= mergeTolerance)
            {
                walkable = walkable || span.walkable;
                hi = std::max(hi, span.hi);
            }
            else if (span.hi > hi)
            {
                hi = span.hi;
                walkable = span.walkable != 0;
            }
            const int32_t next = span.next;
            release(current);
            if (previous == -1)
                heads[column] = next;
            else
                spans[previous].next = next;
            current = next;
        }
        const int32_t created = allocate();
        spans[created] = {lo, hi, current, uint8_t(walkable)};
        if (previous == -1)
            heads[column] = created;
        else
            spans[previous].next = created;
    }

    int width, height;
    std::vector<int32_t> heads;
    std::vector<Span> spans;

  private:
    int32_t allocate()
    {
        if (freeList != -1)
        {
            const int32_t index = freeList;
            freeList = spans[index].next;
            return index;
        }
        if (spans.size() >= std::size_t(std::numeric_limits<int32_t>::max()))
            throw std::runtime_error("Heightfield is too large; increase the cell size.");
        spans.push_back({});
        return int32_t(spans.size() - 1);
    }
    void release(int32_t index)
    {
        spans[index].next = freeList;
        freeList = index;
    }
    float mergeTolerance;
    int32_t freeList = -1;
};

// Sutherland-Hodgman clip of a convex polygon against one axis-aligned half plane.
int clip(const Vec3 *in, int count, Vec3 *out, int axis, double value, bool keepGreater)
{
    const auto coordinate = [axis](const Vec3 &p) { return axis == 0 ? p.x : p.y; };
    int written = 0;
    for (int i = 0; i < count; ++i)
    {
        const Vec3 &a = in[i], &b = in[(i + 1) % count];
        const double da = (coordinate(a) - value) * (keepGreater ? 1 : -1);
        const double db = (coordinate(b) - value) * (keepGreater ? 1 : -1);
        if (da >= 0)
            out[written++] = a;
        if ((da >= 0) != (db >= 0))
        {
            const double t = da / (da - db);
            out[written++] = {a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t};
        }
    }
    return written;
}

void rasterize(Heightfield &field, const Vec3 (&triangle)[3], bool walkable, double originU, double originV,
               double cell)
{
    double minU = triangle[0].x, maxU = minU, minV = triangle[0].y, maxV = minV;
    for (const auto &p : triangle)
    {
        minU = std::min(minU, p.x);
        maxU = std::max(maxU, p.x);
        minV = std::min(minV, p.y);
        maxV = std::max(maxV, p.y);
    }
    const int x0 = std::clamp(int(std::floor((minU - originU) / cell)), 0, field.width - 1);
    const int x1 = std::clamp(int(std::floor((maxU - originU) / cell)), 0, field.width - 1);
    const int y0 = std::clamp(int(std::floor((minV - originV) / cell)), 0, field.height - 1);
    const int y1 = std::clamp(int(std::floor((maxV - originV) / cell)), 0, field.height - 1);
    // Walls project to (nearly) zero plan area; they mark every cell they pass through.
    const double planArea = (triangle[1].x - triangle[0].x) * (triangle[2].y - triangle[0].y) -
                            (triangle[2].x - triangle[0].x) * (triangle[1].y - triangle[0].y);
    const bool vertical = std::abs(planArea) <= 1e-6 * cell * cell;
    Vec3 row[8], rowTmp[8], cellPoly[8], cellTmp[8];
    for (int y = y0; y <= y1; ++y)
    {
        const double v0 = originV + y * cell, v1 = v0 + cell;
        int n = clip(triangle, 3, rowTmp, 1, v0, true);
        n = clip(rowTmp, n, row, 1, v1, false);
        if (n < 3)
            continue;
        for (int x = x0; x <= x1; ++x)
        {
            const double u0 = originU + x * cell, u1 = u0 + cell;
            int m = clip(row, n, cellTmp, 0, u0, true);
            m = clip(cellTmp, m, cellPoly, 0, u1, false);
            if (m < 3)
                continue;
            if (!vertical)
            {
                // A sloped triangle that only touches the cell along an edge does not cover it.
                double area = 0;
                for (int i = 0; i < m; ++i)
                    area += cellPoly[i].x * cellPoly[(i + 1) % m].y - cellPoly[(i + 1) % m].x * cellPoly[i].y;
                if (std::abs(area) <= 1e-9 * cell * cell)
                    continue;
            }
            double lo = cellPoly[0].z, hi = lo;
            for (int i = 1; i < m; ++i)
            {
                lo = std::min(lo, cellPoly[i].z);
                hi = std::max(hi, cellPoly[i].z);
            }
            field.add(std::size_t(y) * field.width + x, float(lo), float(hi), walkable);
        }
    }
}
} // namespace

double FloorGrid::heightAt(double x, double y) const
{
    const int cx = int(std::floor(x)), cy = int(std::floor(y));
    double best = std::numeric_limits<double>::quiet_NaN(), bestDistance = std::numeric_limits<double>::max();
    for (int ring = 0; ring <= 3; ++ring)
    {
        for (int j = cy - ring; j <= cy + ring; ++j)
            for (int i = cx - ring; i <= cx + ring; ++i)
            {
                if (std::max(std::abs(i - cx), std::abs(j - cy)) != ring || !walkable(i, j))
                    continue;
                const double dx = i + 0.5 - x, dy = j + 0.5 - y, distance = dx * dx + dy * dy;
                if (distance < bestDistance)
                {
                    bestDistance = distance;
                    best = floor[std::size_t(j) * width + i];
                }
            }
        if (!std::isnan(best))
            return best;
    }
    return best;
}

FloorLayers buildFloors(const std::vector<Vec3> &vertices, const std::vector<uint32_t> &indices,
                       const FloorSettings &settings, BuildStats &stats)
{
    auto start = Clock::now();
    double minU = std::numeric_limits<double>::max(), minV = minU;
    double maxU = std::numeric_limits<double>::lowest(), maxV = maxU;
    for (std::size_t i = 0; i + 2 < indices.size(); i += 3)
        for (int k = 0; k < 3; ++k)
        {
            const auto &p = vertices[indices[i + k]];
            minU = std::min(minU, p.x);
            maxU = std::max(maxU, p.x);
            minV = std::min(minV, p.y);
            maxV = std::max(maxV, p.y);
        }
    if (!(minU <= maxU && minV <= maxV))
        throw std::runtime_error("The scene contains no triangles.");

    // One cell of margin keeps the floor away from the grid border, so every boundary is closed.
    double cell = settings.cellSize;
    const auto dimensions = [&](double c) {
        return std::pair<double, double>{std::ceil((maxU - minU) / c) + 2, std::ceil((maxV - minV) / c) + 2};
    };
    auto [w, h] = dimensions(cell);
    if (w * h > double(settings.maxCells))
    {
        cell *= std::sqrt(w * h / double(settings.maxCells)) * 1.001;
        std::tie(w, h) = dimensions(cell);
    }
    FloorGrid grid;
    grid.width = int(w);
    grid.height = int(h);
    grid.cellSize = cell;
    grid.originU = minU - cell;
    grid.originV = minV - cell;

    Heightfield field(grid.width, grid.height, float(settings.maxStep));
    for (std::size_t i = 0; i + 2 < indices.size(); i += 3)
    {
        const Vec3 triangle[3] = {vertices[indices[i]], vertices[indices[i + 1]], vertices[indices[i + 2]]};
        const Vec3 e1{triangle[1].x - triangle[0].x, triangle[1].y - triangle[0].y, triangle[1].z - triangle[0].z};
        const Vec3 e2{triangle[2].x - triangle[0].x, triangle[2].y - triangle[0].y, triangle[2].z - triangle[0].z};
        const Vec3 n{e1.y * e2.z - e1.z * e2.y, e1.z * e2.x - e1.x * e2.z, e1.x * e2.y - e1.y * e2.x};
        const double length = std::sqrt(n.x * n.x + n.y * n.y + n.z * n.z);
        if (!(length > 0) || !std::isfinite(length))
            continue;
        rasterize(field, triangle, std::abs(n.z) >= settings.cosMaxSlope * length, grid.originU, grid.originV, cell);
    }
    stats.rasterizeMs = msSince(start);
    start = Clock::now();

    // Walkable surfaces: tops of walkable spans with enough free space above them.
    constexpr float open = std::numeric_limits<float>::infinity();
    const auto ceiling = [&](int32_t s) { return field.spans[s].next == -1 ? open : field.spans[field.spans[s].next].lo; };
    const auto standable = [&](int32_t s) {
        return field.spans[s].walkable && ceiling(s) - field.spans[s].hi >= settings.actorHeight;
    };
    // Preserve each usable top surface, even when several occupy the same column. Neighbor
    // links encode physical connectivity before the surfaces are partitioned into 2D layers.
    FloorLayers result;
    result.columns.resize(field.heads.size());
    std::vector<float> ceilings;
    for (uint32_t column = 0; column < uint32_t(field.heads.size()); ++column)
        for (int32_t s = field.heads[column]; s != -1; s = field.spans[s].next)
            if (standable(s))
            {
                if (result.surfaces.size() >= std::size_t(UINT32_MAX))
                    throw std::runtime_error("Too many walkable surfaces; increase the cell size.");
                const uint32_t id = uint32_t(result.surfaces.size());
                result.columns[column].push_back(id);
                result.surfaces.push_back({column, UINT32_MAX, field.spans[s].hi, {}});
                ceilings.push_back(ceiling(s));
            }
    if (result.surfaces.empty())
        throw std::runtime_error("No walkable floor found. Check the slope, step and height settings.");

    const int dx[4] = {1, -1, 0, 0}, dy[4] = {0, 0, 1, -1};
    for (uint32_t id = 0; id < uint32_t(result.surfaces.size()); ++id)
    {
        auto &surface = result.surfaces[id];
        surface.neighbors.reserve(4);
        const int cx = int(surface.column) % grid.width, cy = int(surface.column) / grid.width;
        for (int k = 0; k < 4; ++k)
        {
            const int nx = cx + dx[k], ny = cy + dy[k];
            if (nx < 0 || ny < 0 || nx >= grid.width || ny >= grid.height)
                continue;
            for (const auto neighbor : result.columns[std::size_t(ny) * grid.width + nx])
            {
                const auto &other = result.surfaces[neighbor];
                if (std::abs(other.height - surface.height) <= settings.maxStep &&
                    std::min(ceilings[id], ceilings[neighbor]) - std::max(surface.height, other.height) >=
                        settings.actorHeight)
                    surface.neighbors.push_back(neighbor);
            }
        }
    }

    // Drop small unconnected components: table tops, pillar caps and the inside of small closed
    // shells are walkable surfaces but not floors. The largest component is always kept.
    {
        std::vector<uint32_t> component(result.surfaces.size(), UINT32_MAX), stack;
        std::vector<std::size_t> sizes;
        for (uint32_t seed = 0; seed < uint32_t(result.surfaces.size()); ++seed)
        {
            if (component[seed] != UINT32_MAX)
                continue;
            const auto id = uint32_t(sizes.size());
            sizes.push_back(0);
            component[seed] = id;
            stack.assign(1, seed);
            while (!stack.empty())
            {
                const auto s = stack.back();
                stack.pop_back();
                ++sizes[id];
                for (const auto n : result.surfaces[s].neighbors)
                    if (component[n] == UINT32_MAX)
                    {
                        component[n] = id;
                        stack.push_back(n);
                    }
            }
        }
        const auto largest = std::size_t(std::max_element(sizes.begin(), sizes.end()) - sizes.begin());
        const double minCells = settings.minIslandArea / (cell * cell);
        std::vector<uint8_t> keep(sizes.size());
        bool dropped = false;
        for (std::size_t c = 0; c < sizes.size(); ++c)
        {
            keep[c] = c == largest || double(sizes[c]) >= minCells;
            dropped = dropped || !keep[c];
        }
        if (dropped)
        {
            std::vector<uint32_t> remap(result.surfaces.size(), UINT32_MAX);
            std::vector<FloorSurface> kept;
            for (uint32_t s = 0; s < uint32_t(result.surfaces.size()); ++s)
                if (keep[component[s]])
                {
                    remap[s] = uint32_t(kept.size());
                    kept.push_back(std::move(result.surfaces[s]));
                }
            for (auto &surface : kept)
                for (auto &n : surface.neighbors)
                    n = remap[n]; // components are closed under neighbor links
            for (auto &column : result.columns)
                column.clear();
            for (uint32_t s = 0; s < uint32_t(kept.size()); ++s)
                result.columns[kept[s].column].push_back(s);
            result.surfaces = std::move(kept);
        }
    }
    std::vector<float> heights;
    heights.reserve(result.surfaces.size());
    for (const auto &surface : result.surfaces)
        heights.push_back(surface.height);

    // Assign layers in height order so stairs cannot claim strips of an upper floor before
    // the ground below is filled. Keep physically connected neighbors in the same layer if possible.
    // The extra adjacent-cell test preserves cliffs and walls when projecting the layer:
    // any adjacent cells in one layer must be joined by a physical neighbor link.
    std::vector<uint32_t> seeds(result.surfaces.size());
    for (uint32_t id = 0; id < uint32_t(seeds.size()); ++id)
        seeds[id] = id;
    std::sort(seeds.begin(), seeds.end(), [&](uint32_t a, uint32_t b) {
        const float ha = result.surfaces[a].height, hb = result.surfaces[b].height;
        return ha != hb ? ha < hb : a < b;
    });
    const auto fits = [&](uint32_t id, uint32_t layer) {
        const auto &surface = result.surfaces[id];
        const auto &occupied = result.layers[layer].surfaceIds;
        if (occupied[surface.column] != UINT32_MAX)
            return false;
        const int cx = int(surface.column) % grid.width, cy = int(surface.column) / grid.width;
        for (int k = 0; k < 4; ++k)
        {
            const int nx = cx + dx[k], ny = cy + dy[k];
            if (nx < 0 || ny < 0 || nx >= grid.width || ny >= grid.height)
                continue;
            const auto other = occupied[std::size_t(ny) * grid.width + nx];
            if (other != UINT32_MAX &&
                std::find(surface.neighbors.begin(), surface.neighbors.end(), other) == surface.neighbors.end())
                return false;
        }
        return true;
    };
    for (const auto id : seeds)
    {
        auto &surface = result.surfaces[id];
        uint32_t layer = UINT32_MAX;
        for (const auto neighbor : surface.neighbors)
        {
            const auto candidate = result.surfaces[neighbor].layer;
            if (candidate != UINT32_MAX && fits(id, candidate))
            {
                layer = candidate;
                break;
            }
        }
        if (layer == UINT32_MAX)
            for (uint32_t candidate = 0; candidate < uint32_t(result.layers.size()); ++candidate)
                if (fits(id, candidate))
                {
                    layer = candidate;
                    break;
                }
        if (layer == UINT32_MAX)
        {
            // Bound the aggregate dense layer storage as well as the horizontal raster.
            // Reject an impractical input explicitly rather than dropping upper surfaces.
            constexpr std::size_t maxLayerBytes = std::size_t(1024) * 1024 * 1024;
            const std::size_t cells = field.heads.size();
            if (cells > maxLayerBytes / (sizeof(float) + sizeof(uint32_t)) /
                            (result.layers.size() + 1))
                throw std::runtime_error("Navigation layers exceed the memory budget; increase the cell size.");
            layer = uint32_t(result.layers.size());
            auto &created = result.layers.emplace_back(grid);
            created.floor.assign(cells, std::numeric_limits<float>::quiet_NaN());
            created.surfaceIds.assign(cells, UINT32_MAX);
        }
        surface.layer = layer;
        result.layers[layer].floor[surface.column] = surface.height;
        result.layers[layer].surfaceIds[surface.column] = id;
    }

    // Extend every chart across its seams onto the connected surfaces of other layers, in order
    // of planar distance from the seam. A seam is then interior to the overlap of two charts, and
    // each chart's ECM sees real walls (not the seam) within the band. Columns already used by a
    // chart, and cells that would join physically disconnected neighbors, stay excluded.
    const double reach = settings.overlap / cell;
    if (result.layers.size() > 1 && reach >= 1)
    {
        std::vector<std::vector<std::pair<uint32_t, uint32_t>>> seams(result.layers.size()); // (core, other)
        for (uint32_t s = 0; s < uint32_t(result.surfaces.size()); ++s)
            for (const auto n : result.surfaces[s].neighbors)
                if (result.surfaces[n].layer != result.surfaces[s].layer)
                    seams[result.surfaces[s].layer].push_back({s, n});
        struct Item
        {
            double distance;
            uint32_t surface, seed; // seed: the chart's own surface where the band started
            bool operator<(const Item &other) const
            {
                return distance != other.distance ? distance > other.distance : surface > other.surface;
            }
        };
        const auto planar = [&](uint32_t a, uint32_t b) {
            const int ax = int(result.surfaces[a].column % grid.width), ay = int(result.surfaces[a].column / grid.width);
            const int bx = int(result.surfaces[b].column % grid.width), by = int(result.surfaces[b].column / grid.width);
            return std::hypot(double(ax - bx), double(ay - by));
        };
        for (uint32_t layer = 0; layer < uint32_t(result.layers.size()); ++layer)
        {
            auto &chart = result.layers[layer];
            std::priority_queue<Item> band;
            for (const auto [core, other] : seams[layer])
                band.push({planar(core, other), other, core});
            while (!band.empty())
            {
                const auto item = band.top();
                band.pop();
                const auto &surface = result.surfaces[item.surface];
                if (!fits(item.surface, layer))
                    continue;
                chart.floor[surface.column] = surface.height;
                chart.surfaceIds[surface.column] = item.surface;
                for (const auto n : surface.neighbors)
                    if (chart.surfaceIds[result.surfaces[n].column] == UINT32_MAX)
                    {
                        const double d = planar(item.seed, n);
                        if (d <= reach)
                            band.push({d, n, item.seed});
                    }
            }
        }
    }
    std::nth_element(heights.begin(), heights.begin() + heights.size() / 2, heights.end());
    stats.floorHeight = heights[heights.size() / 2];
    stats.gridWidth = grid.width;
    stats.gridHeight = grid.height;
    stats.floorMs = msSince(start);
    return result;
}

FloorGrid buildFloor(const std::vector<Vec3> &vertices, const std::vector<uint32_t> &indices,
                     const FloorSettings &settings, BuildStats &stats)
{
    auto floors = buildFloors(vertices, indices, settings, stats);
    // Keep the old diagnostic API's largest-component selection and lowest surface per column.
    std::vector<uint8_t> visited(floors.surfaces.size());
    std::vector<uint32_t> largest, queue;
    for (uint32_t seed = 0; seed < uint32_t(floors.surfaces.size()); ++seed)
    {
        if (visited[seed])
            continue;
        queue.assign(1, seed);
        visited[seed] = 1;
        for (std::size_t q = 0; q < queue.size(); ++q)
            for (const auto neighbor : floors.surfaces[queue[q]].neighbors)
                if (!visited[neighbor])
                {
                    visited[neighbor] = 1;
                    queue.push_back(neighbor);
                }
        if (queue.size() > largest.size())
            largest = queue;
    }
    auto grid = std::move(floors.layers.front());
    std::fill(grid.floor.begin(), grid.floor.end(), std::numeric_limits<float>::quiet_NaN());
    std::fill(grid.surfaceIds.begin(), grid.surfaceIds.end(), UINT32_MAX);
    for (const auto id : largest)
    {
        const auto &surface = floors.surfaces[id];
        auto &height = grid.floor[surface.column];
        if (std::isnan(height) || surface.height < height)
        {
            height = surface.height;
            grid.surfaceIds[surface.column] = id;
        }
    }
    std::vector<float> heights;
    for (const auto height : grid.floor)
        if (!std::isnan(height))
            heights.push_back(height);
    std::nth_element(heights.begin(), heights.begin() + heights.size() / 2, heights.end());
    stats.floorHeight = heights[heights.size() / 2];
    return grid;
}
} // namespace ecm::detail
