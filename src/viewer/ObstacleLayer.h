#pragma once
#include <ecm/Obstacles.h>
#include <string>

namespace viewer
{
// Bake the same collision meshes and transforms into an excluded viewer-only USD layer.
std::string obstaclesLayer(const std::string &viewerRoot,const std::vector<ecm::Obstacle> &obstacles);
}
