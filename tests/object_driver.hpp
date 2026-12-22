#pragma once
#include "lane_driver.hpp"
#include "lane_objects.hpp"

namespace pg::builder::demo {
// Follow a smooth line through the centres of consecutive gates.
// Avoid the orange drum on the ice by aiming 90 cm farther
// to the left. No access to wheel forces or to future vehicle states.
inline double lineAt(const Track& track,double x){
    auto aim=[](Props p){
        switch(p){
        case Props::Left:return 1.35;
        case Props::Right:return -1.35;
        case Props::BarrelRight:return .9;
        case Props::BarrelLeft:return -.9;
        default:return 0.;
        }
    };
    double u=(x-begin)/length;
    auto target=[&](int i){return i>=0&&i<count?aim(track.props(i)):0.;};
    int j=int(std::floor(u));
    return center+mix(target(j-1),target(j),smooth(0.,1.,u-j));
}
inline Driver gates(const Game& g,int id,double reach=5.5,double bend=1.){
    if(id==13)return {.analog=true};
    if(id==14)return {.brake=double(g.car.state.markers.count>0),.analog=true};
    auto u=controls(g,id);
    auto& c=g.car;auto f=c.frame();
    double x=f.p.x+reach;
    auto target=f.local({x,center+(lineAt(c.spec.road.track,x)-center)*bend,f.p.z});
    auto curvature=2.*target.y/max(12.,norm2(target.flat()));
    u.steer=clamp(std::atan((spec::base+.0029*sq(c.speed()))*curvature)/.54,-1.,1.);
    return u;
}
} // namespace pg::builder::demo

