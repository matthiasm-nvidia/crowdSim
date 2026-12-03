#include "ActorLayer.h"
#include <cmath>
#include <sstream>

namespace viewer
{
static std::string capsuleMesh(const std::string &name, double radius, double height, bool zUp)
{
    constexpr int sides = 24, hemiRings = 6, rings = 2 * (hemiRings + 1);
    constexpr double pi = 3.14159265358979323846;
    std::ostringstream os;
    os.precision(12);
    os << " def Mesh \"" << name << "\"\n {\n"
       << "  uniform token subdivisionScheme = \"none\"\n"
       << "  color3f[] primvars:displayColor = [(0.15, 0.55, 1)]\n"
       << "  double3 xformOp:translate = (0, 0, 0)\n"
       << "  uniform token[] xformOpOrder = [\"xformOp:translate\"]\n"
       << "  point3f[] points = [";
    for (int ring = 0; ring < rings; ++ring)
    {
        const bool upper = ring > hemiRings;
        const int index = upper ? ring - hemiRings - 1 : ring;
        const double latitude = (upper ? 0.0 : -pi / 2) + index * pi / (2 * hemiRings);
        const double h = (upper ? height - radius : radius) + radius * std::sin(latitude);
        const double r = radius * std::cos(latitude);
        for (int side = 0; side < sides; ++side)
        {
            const double angle = 2 * pi * side / sides;
            const double x = r * std::cos(angle), y = r * std::sin(angle);
            // The Y-up mapping flips one horizontal axis to preserve outward winding.
            os << (ring || side ? ", " : "") << '(' << x << ", " << (zUp ? y : h)
               << ", " << (zUp ? h : -y) << ')';
        }
    }
    os << "]\n  int[] faceVertexCounts = [";
    for (int i = 0; i < (rings - 1) * sides * 2; ++i) os << (i ? ", 3" : "3");
    os << "]\n  int[] faceVertexIndices = [";
    for (int ring = 0; ring < rings - 1; ++ring)
        for (int side = 0; side < sides; ++side)
        {
            const int a = ring * sides + side, b = ring * sides + (side + 1) % sides;
            os << (ring || side ? ", " : "") << a << ", " << b << ", " << b + sides
               << ", " << a << ", " << b + sides << ", " << a + sides;
        }
    os << "]\n  float3[] extent = [(" << -radius << ", " << (zUp ? -radius : 0)
       << ", " << (zUp ? 0 : -radius) << "), (" << radius << ", " << (zUp ? radius : height)
       << ", " << (zUp ? height : radius) << ")]\n }\n";
    return os.str();
}
std::string actorsLayer(const std::string &root, const std::vector<CapsuleShape> &shapes, bool zUp)
{
    if(shapes.empty())return {};
    std::string layer="#usda 1.0\nover \""+root.substr(1)+"\"\n{\n";
    for(const auto &shape:shapes)
        layer+=capsuleMesh("Actor_"+std::to_string(shape.id),shape.radius,shape.height,zUp);
    return layer+"}\n";
}
std::string actorLayer(const std::string &root, double radius, double height, bool zUp)
{
    return actorsLayer(root,{{0,radius,height}},zUp);
}
} // namespace viewer
