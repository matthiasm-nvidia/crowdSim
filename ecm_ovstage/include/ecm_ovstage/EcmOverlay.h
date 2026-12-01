#pragma once
#include <ecm/Ecm.h>
#include <string>

namespace ecm_ovstage
{
struct EcmDisplay
{
    bool medialAxis = true;
    bool clearanceColors = true; // otherwise one color
    bool narrow = false;         // also draw parts with clearance below the actor radius
    bool spokes = false;         // closest obstacle points at every Voronoi vertex
    bool boundary = true;        // free-space boundary
    float lineWidth = 0.1f;      // meters
};

struct PathEndpoints
{
    ecm::Vec3 start, goal;
};

// USDA layer drawing the map as linear BasisCurves under `root` (an absolute prim path whose
// parent the stage already defines), lifted slightly above the floor. Plain text with no SDK
// calls; stage::ReferencedLayer puts it on a stage.
std::string ecmOverlayLayer(const ecm::Map &map, const EcmDisplay &display, const std::string &root,
                            const ecm::Path *path = nullptr, const PathEndpoints *endpoints = nullptr);
} // namespace ecm_ovstage
