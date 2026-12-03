#pragma once
#include <ecm/Ecm.h>
namespace ecm::detail
{
struct PathIndex;
std::shared_ptr<const PathIndex> motionIndex(const Map &map);
bool motionClear(const std::shared_ptr<const PathIndex> &index, const BuildSettings &settings,
                 Vec3 from, Vec3 to, double radius);
}
