#include <ecm/GroundQuery.h>
#include "PreparedData.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace ecm
{
struct GroundQuery::Impl
{
    std::shared_ptr<const detail::PreparedData> data;
    std::vector<uint8_t> blocked;
    static constexpr uint32_t missing = uint32_t(-1);
    Vec3 plane(Vec3 p) const { return data->settings.up == UpAxis::Z ? p : Vec3{p.x, p.z, p.y}; }
    Vec3 world(Vec3 p) const { return data->settings.up == UpAxis::Z ? p : Vec3{p.x, p.z, p.y}; }
    bool finite(Vec3 p) const { return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z); }
    bool cell(double x, double y) const
    {
        return x >= 0 && y >= 0 && x < data->grid.width && y < data->grid.height;
    }
    uint32_t neighbor(uint32_t id, int x, int y) const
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
            if (!blocked[next] && data->floors.surfaces[next].column == column)
            {
                const double distance = std::abs(data->floors.surfaces[next].height - height);
                if (next == found) continue;
                if (distance < best - epsilon) { best = distance; found = next; tie = false; }
                else if (distance <= best + epsilon) tie = true;
            }
        return tie ? missing : found;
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
    for (std::size_t a = 0; a < data.areaNumbers.size(); ++a)
        if (std::find(map.forbiddenAreas.begin(), map.forbiddenAreas.end(), data.areaNumbers[a]) != map.forbiddenAreas.end())
            for (auto cell : data.areaCells[a])
            {
                // A single-chart preparation stores membership by column, a multilevel
                // root by physical surface. Never use chart IDs as physical IDs.
                const auto surface = data.layers.empty() ? data.grid.surfaceIds[cell] : cell;
                if (surface != Impl::missing) impl->blocked[surface] = 1;
            }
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

bool GroundQuery::move(const GroundLocation &from, Vec3 target, GroundLocation &result) const
{
    const auto &q = *impl_;
    const auto &grid = q.data->grid;
    if (!q.finite(from.position) || !q.finite(target) || from.surface >= q.blocked.size() || q.blocked[from.surface])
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
            const auto viaX = q.neighbor(surface, x + sx, y), viaY = q.neighbor(surface, x, y + sy);
            const auto throughX = viaX == Impl::missing ? Impl::missing : q.neighbor(viaX, x + sx, y + sy);
            const auto throughY = viaY == Impl::missing ? Impl::missing : q.neighbor(viaY, x + sx, y + sy);
            if (throughX != Impl::missing && throughY != Impl::missing && throughX != throughY) return false;
            next = throughX != Impl::missing ? throughX : throughY;
            if (next == Impl::missing) return false;
            x += sx; y += sy; tx += stepX; ty += stepY;
        }
        else if (nextX < nextY)
        { x += sx; tx += stepX; next = q.neighbor(surface, x, y); }
        else
        { y += sy; ty += stepY; next = q.neighbor(surface, x, y); }
        if (next == Impl::missing) return false;
        surface = next;
    }
    b.z = q.data->floors.surfaces[surface].height;
    result = {q.world(b), surface};
    return true;
}
} // namespace ecm
