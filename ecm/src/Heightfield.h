#pragma once
#include "ecm/Ecm.h"
#include <cmath>
#include <cstdint>
#include <vector>

namespace ecm::detail
{
// Triangle vertices in plane coordinates: x = u, y = v (horizontal), z = h (up).
struct FloorSettings
{
    double cellSize = 0;    // stage units
    double actorHeight = 0; // stage units
    double maxStep = 0;     // stage units
    double cosMaxSlope = 0;
    std::size_t maxCells = 0;
    double minIslandArea = 0; // stage units squared; smaller unconnected components are dropped
    double overlap = 0;       // stage units; chart extension across layer seams
};

// One planar navigation layer on a regular grid. Cell (x, y) covers
// [originU + x * cellSize, originU + (x + 1) * cellSize) and likewise in v.
struct FloorGrid
{
    int width = 0, height = 0;
    double originU = 0, originV = 0, cellSize = 0;
    std::vector<float> floor; // floor height per cell, NaN where the cell is not part of the floor
    std::vector<uint32_t> surfaceIds; // global surface ID per cell, UINT32_MAX where absent
    bool walkable(int x, int y) const
    {
        return x >= 0 && y >= 0 && x < width && y < height && !std::isnan(floor[std::size_t(y) * width + x]);
    }
    // Floor height near a point given in cell units, searching a few rings outward. NaN if none.
    double heightAt(double x, double y) const;
};

struct FloorSurface
{
    uint32_t column = 0, layer = 0;
    float height = 0;
    std::vector<uint32_t> neighbors; // physical connections, including connections between layers
};

struct FloorLayers
{
    // Layers share their grid extent and origin. A layer never contains stacked surfaces or
    // adjacent cells whose surfaces are physically disconnected. Disconnected islands may share
    // a layer; their separate contours keep them disconnected in its ECM.
    // Each layer grid is a chart: its own surfaces (FloorSurface::layer) plus an overlap band of
    // other layers' surfaces reached across its seams, so a surface may appear in several charts.
    std::vector<FloorGrid> layers;
    std::vector<FloorSurface> surfaces;
    std::vector<std::vector<uint32_t>> columns;
};

FloorLayers buildFloors(const std::vector<Vec3> &planeVertices, const std::vector<uint32_t> &indices,
                       const FloorSettings &settings, BuildStats &stats);

// Compatibility helper for diagnostics that still request just the largest physical component.
FloorGrid buildFloor(const std::vector<Vec3> &planeVertices, const std::vector<uint32_t> &indices,
                     const FloorSettings &settings, BuildStats &stats);
} // namespace ecm::detail
