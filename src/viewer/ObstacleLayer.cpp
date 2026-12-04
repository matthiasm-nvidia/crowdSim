#include "ObstacleLayer.h"
#include <algorithm>
#include <cmath>
#include <locale>
#include <set>
#include <sstream>
#include <stdexcept>

namespace viewer
{
std::string obstaclesLayer(const std::string &root,const std::vector<ecm::Obstacle> &obstacles)
{
    if(obstacles.empty())return {};
    std::ostringstream out;out.imbue(std::locale::classic());out.precision(17);
    out<<"#usda 1.0\nover \""<<root.substr(1)<<"\"\n{\n def Scope \"Obstacles\"\n {\n";
    std::set<uint64_t> ids;
    for(const auto &obstacle:obstacles)
    {
        if(!ids.insert(obstacle.id).second||obstacle.mesh.indices.size()%3)
            throw std::invalid_argument("Obstacle display needs unique IDs and triangle meshes.");
        out<<"  def Mesh \"Obstacle_"<<obstacle.id<<"\"\n  {\n"
           <<"   uniform token subdivisionScheme = \"none\"\n"
           <<"   double3 xformOp:translate = (0, 0, 0)\n"
           <<"   uniform token[] xformOpOrder = [\"xformOp:translate\"]\n"
           <<"   color3f[] primvars:displayColor = [(0.95, 0.48, 0.12)]\n"
           <<"   point3f[] points = [";
        const auto &m=obstacle.transform;
        ecm::Vec3 lo{INFINITY,INFINITY,INFINITY},hi{-INFINITY,-INFINITY,-INFINITY};
        for(std::size_t i=0;i<obstacle.mesh.vertices.size();++i)
        {
            const auto p=obstacle.mesh.vertices[i];
            const ecm::Vec3 world{m[0]*p.x+m[4]*p.y+m[8]*p.z+m[12],
                                  m[1]*p.x+m[5]*p.y+m[9]*p.z+m[13],
                                  m[2]*p.x+m[6]*p.y+m[10]*p.z+m[14]};
            if(!std::isfinite(world.x)||!std::isfinite(world.y)||!std::isfinite(world.z))
                throw std::invalid_argument("Obstacle display needs finite world coordinates.");
            lo={std::min(lo.x,world.x),std::min(lo.y,world.y),std::min(lo.z,world.z)};
            hi={std::max(hi.x,world.x),std::max(hi.y,world.y),std::max(hi.z,world.z)};
            out<<(i?", ":"")<<'('<<world.x<<", "<<world.y<<", "<<world.z<<')';
        }
        out<<"]\n   int[] faceVertexCounts = [";
        for(std::size_t i=0;i<obstacle.mesh.indices.size()/3;++i)out<<(i?", 3":"3");
        out<<"]\n   int[] faceVertexIndices = [";
        for(std::size_t i=0;i<obstacle.mesh.indices.size();++i)
        {
            const auto index=obstacle.mesh.indices[i];
            if(index>=obstacle.mesh.vertices.size())throw std::invalid_argument("Obstacle display index out of range.");
            out<<(i?", ":"")<<index;
        }
        out<<"]\n";
        if(!obstacle.mesh.vertices.empty())
            out<<"   float3[] extent = [("<<lo.x<<", "<<lo.y<<", "<<lo.z<<"), ("<<hi.x<<", "<<hi.y<<", "<<hi.z<<")]\n";
        out<<"  }\n";
    }
    return out.str()+" }\n}\n";
}
}
