#pragma once
#include "game.hpp"
namespace pg::works::demo {
constexpr int speeds[]={20,17,8,19,82};
inline Driver drive(const Game& g){
    auto& r=g.crossing;const auto& c=g.car;auto& a=c.state;
    auto p=a.body.p;
    Driver u{};u.analog=true;
    if(r.event()==Event::Center){
        // Brake as the center passes over the pin, then hold.
        if(p.y>155.04)u.brake=1.;
    }else if(r.event()==Event::Steps||r.event()==Event::Keys){
        double accel=.37*(speeds[r.id]/3.6-c.speed())+a.body.r.a.z*1.65;
        u.power=sat(accel);u.brake=sat(-accel*.72);
        if(r.event()==Event::Keys)
            u.steer=clamp(.27*(p.x-tilt::track[r.id])+1.2*a.body.r.a.x,-.4,.4);
    }
    return u;
}
inline void stage(Game& g,int id,int kmh=-1){
    if(kmh<0)kmh=speeds[id];
    g.restart(Mode::Free,location(id),kmh>0,kmh,97,0,Suspension{Package::Raised,0});
}
}
