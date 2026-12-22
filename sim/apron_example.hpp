#pragma once
#include "game.hpp"
namespace pg::apron::demo {
// These presets are also used for the keyboard and controller UI checks.
// All contact, steering, braking and scoring run in the ordinary game.
constexpr int entry[]={0,0,0,30,0,66};
constexpr int direction[]={0,0,-12,0,0,0};
inline void prepare(Game& g,int id){
    g.restart(Mode::Free,location(id),true,entry[id],97,direction[id]);
}
inline Driver controls(const Game& g,double delay=.20){
    auto& r=g.round;
    if(r.event()!=Event::Colors)return {0.,0.,r.first>=0&&r.age()>=delay?1.:0.,0.,true};
    const auto& t=tests[r.id];
    const auto& c=g.car;
    auto f=c.frame();
    double speed=abs(c.speed()),x=f.p.x+4.+.32*speed;
    V aim={x,t.at.y};
    V before=start(location(r.id)).p;
    for(int j=0;j<int(std::size(sequence));j++){
        V next={t.at.x+j*16.8,t.at.y+sequence[j]*.8};
        if(x<=next.x){
            double t=sat((x-before.x)/(next.x-before.x));
            aim.y=mix(before.y,next.y,(1.-cos(pi*t))*.5);
            break;
        }
        before=next;aim.y=next.y;
    }
    V local=f.local(aim+Z*f.p.z);
    double curvature=2.*local.y/max(4.,norm2(local.flat()));
    double steer=clamp(std::atan((spec::base+.0029*speed*speed)*curvature)/.54,-1.,1.);
    return {steer,sat(.115+.30*(10.-speed)),0.,0.,true};
}
} // namespace pg::apron::demo
