#pragma once
#include "game.hpp"
#include "blueprint.hpp"
#include "wind_display.hpp"

namespace pg::builder::demo {
inline void stage(Game& g,Plan m){
    g.flags=Controls::Raw;
    g.restart(Mode::Free,Location::Custom,m.kmh>0,m.kmh,97,0,m.suspension(),m.cm,m.track,m.sky);
}
inline Driver controls(const Game& g,int id){
    if(id>=27&&id<=32)return windDisplay(g,id);
    auto& a=g.car.state;
    Driver u;u.analog=true;
    const double e=a.body.p.y-center;
    const double yaw=atan2(a.body.r.a.y,a.body.r.a.x);
    if(id==1||id==4)u.brake=a.body.p.x>=begin-(id==1?3.:-50.);
    if(id==2||id==6||id==7){
        double diff=recipes[id].speed/3.6-abs(g.car.speed());
        u.power=sat(.10+.4*diff+1.6*a.body.r.a.z);
        u.brake=sat(-.28*diff-.1);
        u.steer=-clamp(.17*e+1.35*yaw,-1.,1.);
    }
    if(id>=9){
        double diff=recipes[id].speed/3.6-g.car.speed();
        u.power=sat(.115+.56*diff+1.12*a.body.r.a.z);
        u.brake=sat(-.28*diff-.17);
        u.steer=-clamp(.19*e+1.38*yaw+.23*a.w.z,-.5,.5);
    }
    if(id>=17&&id<=19){
        // A reproducible driver for testing recovery, independent of the
        // actual game. Do not start correcting until 300 ms after a kick.
        double when=-1.;
        for(auto& k:a.shuttles.slides)if(k.strokes)when=max(k.when,when);
        u.steer=when<0.||a.clock-when<.30?0.:-clamp(.112*e+1.6*yaw+.38*a.w.z+.036*a.v.y,-1.,1.);
    }
    if(id==20){
        u.steer=0.;u.power=0.;u.brake=g.car.frame().p.x+spec::base>=begin;
    }else if(id==21||id==22){
        u.power=min(.35,sat((15.-g.car.speed())*.4+.1));
        u.brake=sat(.3*(g.car.speed()-16.));
    }
    return u;
}
} // namespace pg::builder::demo
