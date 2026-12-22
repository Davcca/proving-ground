#pragma once
#include "highlights.hpp"
#include "apron_example.hpp"
#include "soil_driver.hpp"
namespace pg::highlights::demo {
inline void line(Game& g,Kind k,int speed=0){
    auto q=goals[k];
    g.flags=Controls::Raw;
    g.setup=Setup{};
    if(k==Slide)g.flags|=Controls::NoTC|Controls::NoESC;
    if(k==Water)g.setup.road.weather=Weather::Downpour;
    if(preset(k)>=0){
        auto p=builder::preset(preset(k));if(speed)p.kmh=speed;
        builder::demo::stage(g,p);return;
    }
    std::optional<Suspension> kit;
    if(k==Float||k==Deck)kit=Suspension{Package::Raised,0};
    g.restart(Mode::Free,q.loc,true,speed?speed:q.kmh,97,0,kit,k==Stack?511:0);
}
inline int duration(Kind k){
    return std::array{4300,11200,5080,4270,4900,5780,3750,3850,2450,3090,4610,3670}[k];
}
inline Driver controls(const Game& g,Kind k,int t){
    Driver u{};u.analog=true;
    if(k==Snow)return soil::demo::controls(g,g.entryKmh);
    if(k==Strike)return apron::demo::controls(g);
    if(k==Loft||k==Stack)u.brake=k==Loft?g.car.state.markers.count!=0:g.car.state.bundles.touched!=0;
    if(k==Diagonal){
        auto pose=g.car.frame();
        double v=g.car.speed();
        u.steer=clamp(.24*pose.local({pose.p.x+6.+v*.54,start(g.loc).p.y,pose.p.z}).y*14./(9.+v*v*.46),-.82,.82);
        u.power=sat(.115+.30*(3.3-v));u.brake=sat(.16*(v-3.3-.28));
    }
    if(k==Slide)u.steer=t<625?0.:t<905?.79:t<1405?-.77:t<1950?.4:0.;
    if(k==Climb)u.power=1.;
    if(k==Water)u.power=.40;
    return u;
}
} // namespace pg::highlights::demo
