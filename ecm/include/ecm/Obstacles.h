#pragma once
#include <ecm/Ecm.h>
#include <array>

namespace ecm
{
// A simplified closed triangle mesh in local stage units. Winding is ignored.
// Open meshes still block touched cells, but only closed meshes define solid interiors.
struct Obstacle
{
    uint64_t id = 0;
    TriangleMesh mesh;
    // Column-major affine local-to-world matrix. Translation is in stage units.
    std::array<double, 16> transform{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
};

// Replace the complete obstacle set, preserving the physical scene and area permissions.
// Rasterizes conservatively at the prepared cell resolution and height. Obstacles subtract
// walkability; their tops do not become new floors. Radius clearance remains a query setting.
// Only charts whose effective occupancy changed are reconstructed. Overlapping obstacles
// are combined before construction, so removing one never erases another or static geometry.
// Synchronous, starts no threads, and leaves previous untouched (also on invalid input).
// Safe to run on a caller-owned worker while readers retain the old immutable map.
Map updateObstacles(const Map &previous, const std::vector<Obstacle> &obstacles);
} // namespace ecm
