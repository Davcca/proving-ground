#pragma once
#include "game.hpp"
#include "timber.hpp"
// A stand-in for a driver's two pedals and steering wheel for unattended
// grip and suspension tests. Input only, with no simulation privileges.
namespace pg::timber::test {
struct Pace {
    double lateral=3.08,braking=2.16,limit=22.,stones=10.6;
};
inline Driver controls(const Car& car,bool back,Pace pace={}){
    const auto& road=timber::road();
    int way=back?-1:1;
    auto f=car.frame();auto h=road.locate(f.p);
    double v=max(0.,car.speed());
    double forward=3.61+v*.419;
    auto target=road.at(h.s+way*forward);
    V aim=f.local(target.at);
    double turn=std::atan((spec::base+.0057*v*v)*(2.*aim.y/max(12.,norm2(aim.flat()))))/.54;
    double desired=pace.limit;
    for(double dist=-4.;dist<139.;dist+=3.){
        auto pt=road.at(h.s+way*dist);
        double curve=abs(pt.curve);
        double bank=pt.curve<0?pt.bank:-pt.bank;
        double g=max(.18,pace.lateral+bank*5.);
        auto type=road.zone(pt.metres).terrain;
        if(type==Surface::Mud)g*=.64;
        double ahead=sqrt(g/max(.0005,curve));
        if(type==Surface::Rock&&pt.metres>=2000.)ahead=min(ahead,pace.stones);
        if(type==Surface::Water)ahead=min(ahead,pace.stones*1.35);
        if(type==Surface::Mud)ahead=min(ahead,pace.stones);
        double ds=max(0.,dist-10.);
        double change=ds>0.?pt.at.z-road.at(h.s+way*8.).at.z:0.;
        double work=max(.61*ds,pace.braking*ds+gravity*.73*change);
        desired=min(desired,sqrt(sq(ahead)+2.*work));
    }
    double diff=desired-v;
    auto grade=(target.at.z-road.at(h.s).at.z)/forward;
    double throttle=sat(.149+.137*diff+1.23*grade);
    double stop=sat(-.108*diff-.085-.72*grade);
    return {clamp(turn,-1.,1.),throttle,stop,0.,true};
}
}
