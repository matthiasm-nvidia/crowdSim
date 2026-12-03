#pragma once
#include <string>

namespace viewer
{
// Local mesh with its lowest point at zero; dimensions in stage units.
std::string actorLayer(const std::string &viewerRoot, double radius, double height, bool zUp);
}
