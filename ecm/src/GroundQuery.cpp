#include <ecm/GroundQuery.h>
#include "PreparedData.h"
#include "MotionClearance.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <mutex>
#include <numeric>
#include <unordered_map>

namespace ecm
{
struct GroundQuery::Impl
{
    std::shared_ptr<const detail::PreparedData> data;
    std::vector<uint8_t> blocked;
    mutable std::once_flag samplingOnce;
    mutable std::vector<uint32_t> samplingSurfaces;
    mutable std::unordered_map<uint32_t, std::vector<uint32_t>> samplingByComponent;
    std::vector<uint32_t> component; // connected region of permitted physical links, per surface
    std::vector<std::shared_ptr<const detail::PathIndex>> boundaries;
    std::vector<std::array<uint32_t,4>> physicalLinks, permittedLinks;
    static constexpr uint32_t missing = uint32_t(-1);
    Vec3 plane(Vec3 p) const { return data->settings.up == UpAxis::Z ? p : Vec3{p.x, p.z, p.y}; }
    Vec3 world(Vec3 p) const { return data->settings.up == UpAxis::Z ? p : Vec3{p.x, p.z, p.y}; }
    bool finite(Vec3 p) const { return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z); }
    bool cell(double x, double y) const
    {
        return x >= 0 && y >= 0 && x < data->grid.width && y < data->grid.height;
    }
    uint32_t resolveNeighbor(uint32_t id, int x, int y, bool permissions) const
    {
        if (!cell(x, y)) return missing;
        const auto column = uint32_t(std::size_t(y) * data->grid.width + x);
        uint32_t found = missing;
        double best = INFINITY;
        bool tie = false;
        const double height = data->floors.surfaces[id].height;
        const double epsilon = 1e-5 / data->settings.metersPerUnit;
        // Several physical links into one column: take the closest height. Equal heights are
        // truly ambiguous and rejected rather than silently choosing another floor.
        for (auto next : data->floors.surfaces[id].neighbors)
            if ((!permissions || !blocked[next]) && data->floors.surfaces[next].column == column)
            {
                const double distance = std::abs(data->floors.surfaces[next].height - height);
                if (next == found) continue;
                if (distance < best - epsilon) { best = distance; found = next; tie = false; }
                else if (distance <= best + epsilon) tie = true;
            }
        return tie ? missing : found;
    }
    uint32_t neighbor(uint32_t id,int direction,bool permissions) const
    {
        return (permissions&&!permittedLinks.empty()?permittedLinks:physicalLinks)[id][direction];
    }
};

GroundQuery::GroundQuery(const Map &map)
{
    if (!map.prepared_ || map.prepared_->floors.surfaces.empty())
        throw std::invalid_argument("Ground queries need a built map with physical surfaces.");
    auto impl = std::make_shared<Impl>();
    impl->data = map.prepared_;
    const auto &data = *impl->data;
    impl->blocked.resize(data.floors.surfaces.size());
    if (map.obstacleCells_) impl->blocked = *map.obstacleCells_;
    if (map.layers.empty()) impl->boundaries.push_back(detail::motionIndex(map));
    else for (const auto &chart : map.layers) impl->boundaries.push_back(detail::motionIndex(chart));
    for (std::size_t a = 0; a < data.areaNumbers.size(); ++a)
        if (std::find(map.forbiddenAreas.begin(), map.forbiddenAreas.end(), data.areaNumbers[a]) != map.forbiddenAreas.end())
            for (auto cell : data.areaCells[a])
            {
                // A single-chart preparation stores membership by column, a multilevel
                // root by physical surface. Never use chart IDs as physical IDs.
                const auto surface = data.layers.empty() ? data.grid.surfaceIds[cell] : cell;
                if (surface != Impl::missing) impl->blocked[surface] = 1;
            }
    // Resolve each cardinal transition once. Keep permission variants separate only
    // when needed; physical interaction queries must ignore forbidden areas.
    impl->physicalLinks.resize(data.floors.surfaces.size());
    const bool restricted=std::find(impl->blocked.begin(),impl->blocked.end(),uint8_t(1))!=impl->blocked.end();
    if(restricted)impl->permittedLinks.resize(data.floors.surfaces.size());
    constexpr int dx[4]={-1,1,0,0},dy[4]={0,0,-1,1};
    for(std::size_t id=0;id<data.floors.surfaces.size();++id)
    {
        const auto column=data.floors.surfaces[id].column;
        const int x=int(column%data.grid.width),y=int(column/data.grid.width);
        for(int direction=0;direction<4;++direction)
        {
            impl->physicalLinks[id][direction]=impl->resolveNeighbor(uint32_t(id),x+dx[direction],y+dy[direction],false);
            if(restricted)impl->permittedLinks[id][direction]=impl->resolveNeighbor(uint32_t(id),x+dx[direction],y+dy[direction],true);
        }
    }
    // Connected regions over the links actors may use (links are treated as undirected).
    impl->component.resize(data.floors.surfaces.size());
    std::iota(impl->component.begin(), impl->component.end(), 0u);
    const auto find = [&](uint32_t id)
    {
        while (impl->component[id] != id) id = impl->component[id] = impl->component[impl->component[id]];
        return id;
    };
    const auto &links = restricted ? impl->permittedLinks : impl->physicalLinks;
    for (std::size_t id = 0; id < links.size(); ++id)
        if (!impl->blocked[id])
            for (auto next : links[id])
                if (next != Impl::missing && !impl->blocked[next])
                    impl->component[find(uint32_t(id))] = find(next);
    for (std::size_t id = 0; id < links.size(); ++id) impl->component[id] = find(uint32_t(id));
    impl_ = std::move(impl);
}

bool GroundQuery::locate(Vec3 point, GroundLocation &result) const
{
    const auto &q = *impl_;
    if (!q.finite(point)) return false;
    auto p = q.plane(point);
    const auto &grid = q.data->grid;
    const double x = std::floor((p.x - grid.originU) / grid.cellSize);
    const double y = std::floor((p.y - grid.originV) / grid.cellSize);
    if (!q.cell(x, y)) return false;
    uint32_t selected = Impl::missing;
    double best = INFINITY;
    for (auto id : q.data->floors.columns[std::size_t(y) * grid.width + std::size_t(x)])
    {
        const double distance = std::abs(p.z - q.data->floors.surfaces[id].height);
        if (distance < best) { best = distance; selected = id; }
    }
    if (selected == Impl::missing || q.blocked[selected]) return false;
    p.z = q.data->floors.surfaces[selected].height;
    result = {q.world(p), selected};
    return true;
}

bool GroundQuery::sharesScene(const GroundQuery &other) const { return impl_->data == other.impl_->data; }

bool GroundQuery::randomPoint(std::mt19937_64 &random, double radius, GroundLocation &result,
                              std::size_t maxAttempts, const GroundLocation *connectedTo) const
{
    if (!std::isfinite(radius) || radius < 0) throw std::invalid_argument("Sampling radius must be finite and nonnegative.");
    const auto &q = *impl_;
    const auto &surfaces = q.data->floors.surfaces;
    const auto &grid = q.data->grid;
    std::call_once(q.samplingOnce, [&] {
        for (std::size_t id=0;id<surfaces.size();++id)
            if (!q.blocked[id])
            {
                q.samplingSurfaces.push_back(uint32_t(id));
                q.samplingByComponent[q.component[id]].push_back(uint32_t(id));
            }
    });
    const std::vector<uint32_t> *pool = &q.samplingSurfaces;
    if (connectedTo)
    {
        if (connectedTo->surface >= q.component.size() || q.blocked[connectedTo->surface]) return false;
        const auto found = q.samplingByComponent.find(q.component[connectedTo->surface]);
        if (found == q.samplingByComponent.end()) return false;
        pool = &found->second;
    }
    if (pool->empty()) return false;
    std::uniform_int_distribution<std::size_t> surface(0, pool->size() - 1);
    std::uniform_real_distribution<double> fraction(0, 1);
    for (std::size_t attempt = 0; attempt < maxAttempts; ++attempt)
    {
        const auto id = (*pool)[surface(random)];
        const auto &floor = surfaces[id];
        const auto column = floor.column;
        const Vec3 point{grid.originU + (column % grid.width + fraction(random)) * grid.cellSize,
                         grid.originV + (column / grid.width + fraction(random)) * grid.cellSize, floor.height};
        const GroundLocation candidate{q.world(point), id};
        GroundLocation checked;
        if (move(candidate, candidate.position, checked, radius)) { result = checked; return true; }
    }
    return false;
}

bool GroundQuery::connected(const GroundLocation &a, const GroundLocation &b) const
{
    const auto &q = *impl_;
    return a.surface < q.component.size() && b.surface < q.component.size() && !q.blocked[a.surface] &&
           q.component[a.surface] == q.component[b.surface];
}

bool GroundQuery::sameFloor(const GroundLocation &a, const GroundLocation &b) const
{
    GroundLocation projected;
    return trace(a, b.position, projected, false) && projected.surface == b.surface;
}

bool GroundQuery::move(const GroundLocation &from, Vec3 target, GroundLocation &result, double radius) const
{
    if (!std::isfinite(radius) || radius < 0) throw std::invalid_argument("Movement radius must be finite and nonnegative.");
    GroundLocation next;
    if (!trace(from, target, next, true)) return false;
    if (radius > 0)
    {
        const auto &q = *impl_;
        const auto &surfaces = q.data->floors.surfaces;
        bool clear = false;
        for (std::size_t chart = 0; chart < q.boundaries.size() && !clear; ++chart)
        {
            const auto &grid = q.data->layers.empty() ? q.data->grid : q.data->layers[chart]->grid;
            if (grid.surfaceIds[surfaces[from.surface].column] != from.surface ||
                grid.surfaceIds[surfaces[next.surface].column] != next.surface) continue;
            clear = detail::motionClear(q.boundaries[chart], q.data->settings, from.position, next.position, radius);
        }
        if (!clear) return false;
    }
    result = next;
    return true;
}

bool GroundQuery::trace(const GroundLocation &from, Vec3 target, GroundLocation &result, bool permissions) const
{
    const auto &q = *impl_;
    const auto &grid = q.data->grid;
    if (!q.finite(from.position) || !q.finite(target) || from.surface >= q.blocked.size() || (permissions && q.blocked[from.surface]))
        return false;
    auto a = q.plane(from.position), b = q.plane(target);
    const double ax = (a.x - grid.originU) / grid.cellSize, ay = (a.y - grid.originV) / grid.cellSize;
    const double bx = (b.x - grid.originU) / grid.cellSize, by = (b.y - grid.originV) / grid.cellSize;
    if (!q.cell(std::floor(ax), std::floor(ay)) || !q.cell(std::floor(bx), std::floor(by))) return false;
    int x = int(std::floor(ax)), y = int(std::floor(ay));
    const int endX = int(std::floor(bx)), endY = int(std::floor(by));
    auto surface = from.surface;
    if (q.data->floors.surfaces[surface].column != uint32_t(std::size_t(y) * grid.width + x) ||
        std::abs(a.z - q.data->floors.surfaces[surface].height) > 1e-5 / q.data->settings.metersPerUnit)
        return false;
    const double dx = bx - ax, dy = by - ay;
    const int sx = dx > 0 ? 1 : -1, sy = dy > 0 ? 1 : -1;
    const int directionX=sx>0?1:0,directionY=sy>0?3:2;
    const double stepX = dx == 0 ? INFINITY : 1 / std::abs(dx);
    const double stepY = dy == 0 ? INFINITY : 1 / std::abs(dy);
    double tx = dx == 0 ? INFINITY : ((sx > 0 ? x + 1.0 : double(x)) - ax) / dx;
    double ty = dy == 0 ? INFINITY : ((sy > 0 ? y + 1.0 : double(y)) - ay) / dy;
    while (x != endX || y != endY)
    {
        // Do not cross an axis that has already reached its destination column.
        const double nextX = x == endX ? INFINITY : tx, nextY = y == endY ? INFINITY : ty;
        uint32_t next;
        if (std::abs(nextX - nextY) <= 1e-10)
        {
            // Exact corner crossing: either side route may realize it. Accept one when the other is
            // unavailable, but two available routes must agree on the physical surface.
            const auto viaX = q.neighbor(surface, directionX, permissions), viaY = q.neighbor(surface, directionY, permissions);
            const auto throughX = viaX == Impl::missing ? Impl::missing : q.neighbor(viaX, directionY, permissions);
            const auto throughY = viaY == Impl::missing ? Impl::missing : q.neighbor(viaY, directionX, permissions);
            if (throughX != Impl::missing && throughY != Impl::missing && throughX != throughY) return false;
            next = throughX != Impl::missing ? throughX : throughY;
            if (next == Impl::missing) return false;
            x += sx; y += sy; tx += stepX; ty += stepY;
        }
        else if (nextX < nextY)
        { x += sx; tx += stepX; next = q.neighbor(surface, directionX, permissions); }
        else
        { y += sy; ty += stepY; next = q.neighbor(surface, directionY, permissions); }
        if (next == Impl::missing) return false;
        surface = next;
    }
    b.z = q.data->floors.surfaces[surface].height;
    result = {q.world(b), surface};
    return true;
}
} // namespace ecm
