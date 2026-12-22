#pragma once
#include "directions.hpp"
#include "game.hpp"
namespace pg::directions::test {
// A test driver with just the polyline, its own pose and its speed.
// Every movement still goes through the normal steering and tire model.
inline Driver follow(const Car& car,const Route& r){
    Pose pose=car.frame();V p=pose*V{1.37,0.,0.};
    auto at=r.nearest(p);
    double remain=at.metres;
    double v=abs(car.speed());
    double ahead=4.+.36*v;
    auto look=r.at(remain-ahead);
    if(remain<ahead)look+=unit(r.line.back()-r.line[r.line.size()-2])*(ahead-remain);
    V q=pose.local(look+Z*pose.p.z);
    double turn=2.*q.y/max(12.,norm2(q.flat()));
    double steer=q.x<.8?(q.y>=0.?1.:-1.):clamp(std::atan((spec::base+.0033*v*v)*turn)/.54,-1.,1.);
    double desired=15.;
    for(double d=0.;d<=min(75.,remain);d+=5.){
        V a=r.at(remain-d+6.),b=r.at(remain-d),c=r.at(remain-d-6.);
        auto surface=surfaceAt(car.spec.road,b);
        double speed=surface==Surface::Ice?1.55:surface==Surface::Snow?3.05:
                     surface==Surface::Mud?5.8:surface==Surface::Gravel?10.2:15.;
        desired=min(desired,sqrt(speed*speed+3.9*max(0.,d-10.)));
        if(gap(b,c)<1.||gap(a,b)<1.)continue;
        double curvature=abs(wrap(angle(c-b)-angle(b-a)))/12.;
        desired=min(desired,sqrt(2.4/max(.0005,curvature)+5.*max(0.,d-8.)));
    }
    desired=min(desired,sqrt(4.5/max(.001,abs(turn))));
    desired=min(desired,4.+sqrt(4.*remain));desired=max(desired,1.49);
    if(q.x<.8)desired=3.0;
    double error=desired-v;
    Driver in{steer,sat(.084+.18*error+pose.r.a.z*1.35),sat(-.20*error-.043),0,true};

    return in;
}
}
