#pragma once
#include <algorithm>
#include <cmath>
#include <functional>
#include <vector>

namespace crowdsim::detail
{
struct V2
{
    double x = 0, y = 0;
    V2 operator+(V2 b) const { return {x+b.x,y+b.y}; }
    V2 operator-(V2 b) const { return {x-b.x,y-b.y}; }
    V2 operator*(double s) const { return {x*s,y*s}; }
};
inline double dot(V2 a,V2 b) { return a.x*b.x+a.y*b.y; }
inline double length(V2 a) { return std::hypot(a.x,a.y); }
inline V2 capped(V2 v,double maximum) { const double n=length(v);return n>maximum?v*(maximum/n):v; }
// Plane coordinates are (X,Y) for Z-up and (X,Z) for Y-up, with opposite handedness.
inline V2 rightOf(V2 forward,bool zUp) { return zUp?V2{forward.y,-forward.x}:V2{-forward.y,forward.x}; }
struct Neighbor { V2 offset, velocity; double radius; double responsibility = 0.5; V2 heading; };
V2 avoid(V2 current,V2 preferred,double radius,double acceleration,double dt,
         const std::vector<Neighbor> &neighbors,const std::function<bool(V2)> &valid,
         bool zUp = true);
// Minimum center distance over the entire simultaneous linear movement, not only endpoints.
inline double sweptDistance(V2 offset,V2 relativeMove)
{
    const double n=dot(relativeMove,relativeMove);
    const double t=n>1e-20?std::clamp(-dot(offset,relativeMove)/n,0.0,1.0):0;
    return length(offset+relativeMove*t);
}
// Prefer keeping the priority actor's move, provided it clears the other actor after
// yielding. If yielding alone cannot make the crossing safe, stop both proposals.
bool resolveConflict(V2 offset,V2 &first,V2 &second,double clearance,bool firstPriority);
}
