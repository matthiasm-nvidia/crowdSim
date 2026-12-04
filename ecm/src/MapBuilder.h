#pragma once
#include "PreparedData.h"

namespace ecm::detail
{
struct MapBuilder
{
    static Map build(const PreparedScene &scene, const std::vector<double> &weights,
                     std::shared_ptr<const std::vector<uint8_t>> obstacles = {}, const Map *previous = nullptr);
};
} // namespace ecm::detail
