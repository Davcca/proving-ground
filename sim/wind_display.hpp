#pragma once
#include "game.hpp"
#include "blueprint.hpp"

namespace pg::builder {
// Inputs for the six animated Discover cards and the repeatable driving
// checks. Only read state available to the driver. This never runs on
// the player's car.
inline Driver windDisplay(const Game& g,int recipe){
    Driver u{.analog=true};
    const auto& a=g.car.state;
    if(recipe==30||recipe==31){
        u.brake=a.markers.count>0;
        return u;
    }
    const double e=a.body.p.y-center;
    const double yaw=atan2(a.body.r.a.y,a.body.r.a.x);
    double diff=recipes[recipe].speed/3.6-g.car.speed();
    u.power=sat(.115+.56*diff+1.12*a.body.r.a.z);
    u.brake=sat(-.28*diff-.17);
    u.steer=-clamp(.19*e+1.38*yaw+.23*a.w.z,-.5,.5);
    if(recipe==32){
        double when=-1.;
        for(auto& k:a.shuttles.slides)if(k.strokes)when=max(k.when,when);
        u.steer=when<0.||a.clock-when<.30?0.:-clamp(.112*e+1.6*yaw+.38*a.w.z+.036*a.v.y,-1.,1.);
    }
    return u;
}
}
