#pragma once
#include "ecm/Ecm.h"
#include <memory>

namespace ecm::detail
{
struct LayerNavigation;
std::shared_ptr<const LayerNavigation> buildLayerNavigation(const Map &map);
}
