#pragma once
#include <array>
#include <cstdint>
#include <unordered_map>
#include <vector>
#include <cmath>

namespace crowdsim::detail
{
class SpatialGrid
{
    using Key=std::array<int64_t,3>;
    struct Hash
    {
        std::size_t operator()(const Key &key)const
        {
            std::size_t h=0;
            for(auto v:key)h^=std::hash<int64_t>{}(v)+0x9e3779b9+(h<<6)+(h>>2);
            return h;
        }
    };
    double size_;
    std::unordered_map<Key,std::vector<std::size_t>,Hash> cells_;
    Key key(double x,double y,double h)const
    {return {int64_t(std::floor(x/size_)),int64_t(std::floor(y/size_)),int64_t(std::floor(h/size_))};}
  public:
    explicit SpatialGrid(double size):size_(size){}
    void add(double x,double y,double h,std::size_t id){cells_[key(x,y,h)].push_back(id);}
    template<class F> void nearby(double x,double y,double h,F visit)const
    {
        const auto k=key(x,y,h);
        for(int z=-1;z<=1;++z)for(int yOffset=-1;yOffset<=1;++yOffset)for(int xOffset=-1;xOffset<=1;++xOffset)
        {
            const auto found=cells_.find({k[0]+xOffset,k[1]+yOffset,k[2]+z});
            if(found!=cells_.end())for(auto id:found->second)visit(id);
        }
    }
};
}
