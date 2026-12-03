#pragma once
#include "Heightfield.h"

namespace ecm::detail
{
struct PreparedData
{
    BuildSettings settings;
    BuildStats stats;
    FloorGrid grid;
    // Root preparations retain surface topology; child preparations hold one planar chart.
    FloorLayers floors;
    std::vector<std::shared_ptr<const PreparedData>> layers;
    std::vector<uint8_t> mask;
    std::vector<Area> areas;
    std::vector<int32_t> areaNumbers;
    std::vector<std::vector<uint32_t>> areaCells;
};
std::vector<uint8_t> permissionKey(const PreparedScene &scene, const std::vector<double> &weights);
} // namespace ecm::detail
