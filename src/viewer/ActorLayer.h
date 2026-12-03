#pragma once
#include <string>
#include <vector>
#include <cstdint>

namespace viewer
{
// Local mesh with its lowest point at zero; dimensions in stage units.
std::string actorLayer(const std::string &viewerRoot, double radius, double height, bool zUp);
struct CapsuleShape { uint64_t id; double radius, height; };
std::string actorsLayer(const std::string &viewerRoot, const std::vector<CapsuleShape> &shapes, bool zUp);
}
