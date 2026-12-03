#include "LocalAvoidance.h"
#include <limits>

namespace crowdsim::detail
{
bool resolveConflict(V2 offset,V2 &first,V2 &second,double clearance,bool firstPriority)
{
    if(sweptDistance(offset,second-first)>=clearance-1e-8)return false;
    bool changed=false;
    auto stop=[&](V2 &move){if(length(move)>1e-12){move={};changed=true;}};
    stop(firstPriority?second:first);
    if(sweptDistance(offset,second-first)<clearance-1e-8)stop(firstPriority?first:second);
    return changed;
}
V2 avoid(V2 current,V2 preferred,double radius,double acceleration,double dt,
         const std::vector<Neighbor> &neighbors,const std::function<bool(V2)> &valid,bool zUp)
{
    constexpr double horizon=1.5,pi=3.14159265358979323846;
    const double speed=length(preferred);
    // Consistent right-hand passing breaks the symmetry of head-on encounters.
    if(speed>1e-9)
    {
        const auto forward=preferred*(1/speed);
        const V2 right=rightOf(forward,zUp);
        for(const auto &n:neighbors)
        {
            const double ahead=dot(n.offset,forward),lateral=dot(n.offset,right),side=std::abs(lateral);
            if(ahead>-(radius+n.radius) && ahead<radius+n.radius+speed*horizon && side<radius+n.radius+0.4 &&
               dot(preferred-n.velocity,forward)>0.1)
            {
                // Oncoming traffic prefers the actor's own right. Following/standing
                // obstacles can still be passed on the side that has available space.
                const bool oncoming=dot(n.heading,forward)<-.3;
                const double sideSign=oncoming?1.0:(side>0.1?(lateral>0?-1.0:1.0):1.0);
                preferred=capped(preferred+right*(sideSign*speed),speed);
                break;
            }
        }
    }
    V2 best{};
    double bestScore=std::numeric_limits<double>::infinity();
    const auto consider=[&](V2 target)
    {
        const auto candidate=current+capped(target-current,acceleration*dt);
        double score=dot(candidate-preferred,candidate-preferred)+0.05*dot(candidate-current,candidate-current);
        for(const auto &n:neighbors)
        {
            const double safe=radius+n.radius+0.08;
            const auto relative=n.velocity-candidate;
            const double vv=dot(relative,relative);
            const double time=vv>1e-12?std::clamp(-dot(n.offset,relative)/vv,0.0,horizon):0;
            const double separation=length(n.offset+relative*time);
            if(separation<safe)
                score+=2*n.responsibility*(40*(safe-separation)/safe+8*(horizon-time));
        }
        // A small consistent preference for right turns when alternatives otherwise tie.
        score+=0.01*(zUp?1:-1)*(preferred.x*candidate.y-preferred.y*candidate.x);
        // Grounding is more expensive than scoring. Losing candidates cannot
        // change the selected velocity, so only validate potential improvements.
        if(score<bestScore&&valid(candidate)){bestScore=score;best=candidate;}
    };
    consider(preferred);
    for(double scale:{1.0,0.5})
        for(int angle=0;angle<24;++angle)
        {
            const double a=angle*pi/12;
            consider({speed*scale*std::cos(a),speed*scale*std::sin(a)});
        }
    consider({});
    // An emergency stop is always available, including when acceleration cannot avoid a wall.
    return bestScore<std::numeric_limits<double>::infinity()?best:V2{};
}
}
