#pragma once
#include "Heightfield.h"

namespace ecm::detail
{
struct PreparedData
{
    BuildSettings settings;
    BuildStats stats;
    FloorGrid grid;
    std::vector<uint8_t> mask;
    std::vector<Area> areas;
    std::vector<int32_t> areaNumbers;
    std::vector<std::vector<uint32_t>> areaCells;
};
std::vector<uint8_t> permissionKey(const PreparedScene &scene, const std::vector<double> &weights);
} // namespace ecm::detail
