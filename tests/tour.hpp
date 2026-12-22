#pragma once
#include "apron_driver.hpp"
#include "works_driver.hpp"
#include "lane_driver.hpp"
#include <span>

namespace pg::timing {
struct Scene {
    Location loc;
    int length;
    bool rolling;
    int view=-1;
    int kmh=0;
    Weather sky=Weather::Clear;
    const char* description=nullptr;
    int custom=-1;
    bool reuse=false;
    auto label()const{return description?description:start(loc).label;}
    void stage(Game& g)const{
        g.setup.road.weather=sky;
        g.flags=Controls::Raw;
        if(reuse){
            if(!g.repeatBed())throw std::runtime_error("Previous pass produced no tracks");
        }else if(custom>=0)builder::demo::stage(g,builder::preset(custom));
        else if(apron::contains(loc))apron::demo::prepare(g,apron::index(loc));
        else if(works::contains(loc))works::test::stage(g,works::index(loc),kmh);
        else if(loop::contains(loc))
            g.restart(Mode::Free,loc,true,kmh,97,0,Suspension{Package::Raised,0});
        else g.restart(Mode::Free,loc,rolling,kmh);
    }
    Driver drive(Game& g,double t)const{
        const Car& c=g.car;
        if(custom>=0)return builder::demo::controls(g,custom);
        if(loc==Location::Loop)return follow(c,35.);
        if(apron::contains(loc))return apron::demo::controls(g);
        if(works::contains(loc))return works::test::drive(g);
        Driver u{};u.analog=true;
        if(loc==Location::Straight){
            if(sky==Weather::Downpour){u.power=t<6.?.36:0.;u.brake=t>7.;}
            else if(sky==Weather::Frost)u.brake=t>1.;
            else{u.power=t<12;u.brake=t>=12&&t<18;}
        }
        if(loc==Location::Ride)u.power=sat(.10+.139*(17-c.speed()));
        if(loc==Location::Wet){
            u.power=sat(.12+.099*(22-c.speed()));u.steer=.46*sin(2.27*t);
        }
        if(loc==Location::Garden||loc==Location::Articulation||loc==Location::Flight){
            auto r=c.frame();
            double v=c.speed(),desired=kmh/3.6;
            V target={r.p.x+6.+.54*v,start(loc).p.y,r.p.z};
            u.steer=clamp(.24*r.local(target).y*14./(9.+v*v*.46),-.82,.82);
            u.power=sat(.115+.30*(desired-v));
            u.brake=sat(.16*(v-desired-.28));
        }
        if(loc==Location::Pad){u.power=.59;u.steer=.31*sin(1.34*t);}
        if(loc==Location::Split)u.brake=t>1?1:0;
        if(loc==Location::Ditch||loc==Location::Ramp)u.power=t<3.2?.47:0;
        return u;
    }
};
// Keep the twelve original routes and their start conditions as an
// independent reference for changes to scheduling, rendering and physics.
inline constexpr Scene classic[]={
    {Location::Loop,155,false},{Location::Straight,20,false},{Location::Wet,16,true},
    {Location::Split,8,true},{Location::Ride,28,true},{Location::Curb,10,true},
    {Location::Wall,11,true},{Location::Offset,11,true},{Location::Pole,11,true},
    {Location::Ramp,11,true},{Location::Ditch,10,true},{Location::Target,9,true}
};
inline constexpr Scene tour[]={
    {Location::Wet,18,true,0,100,Weather::Downpour,"Pool slalom"},
    {Location::Straight,12,true,1,110,Weather::Downpour,"Rain cockpit"},
    {Location::Pad,12,true,0,44,Weather::Snow,"Snow circle"},
    {Location::Straight,8,true,1,84,Weather::Frost,"Ice stop"},
    {Location::Bowl,6,true,0,66},
    {Location::Garden,18,true,4,14},
    {Location::Articulation,16,true,0,12},
    {Location::Flight,8,true,0,79},
    {Location::Weightless,14,true,0,131},
    {Location::Keys,12,true,0,19},
    {Location::Catch,8,true,0,82},
    {Location::Offset,9,true,0},
    {Location::Pole,9,true,0}
};
constexpr Scene lane(int id,int seconds,int view){
    auto& r=builder::recipes[id];
    return {Location::Custom,seconds,true,view,r.speed,Weather::Clear,r.name,id};
}
inline constexpr Scene lanes[]={
    lane(0,14,0),lane(1,9,1),lane(2,64,4),lane(3,9,0),lane(4,7,1),
    lane(5,12,0),lane(6,32,1),lane(7,20,4),lane(8,13,0)
};
inline constexpr Scene beds[]={
    lane(9,25,0),{Location::Custom,25,true,1,24,Weather::Clear,"Second pass",9,true},
    lane(10,33,4),lane(11,21,0)
};
inline constexpr int durationTicks(std::span<const Scene> course){
    int n=0;for(auto& x:course)n+=500*x.length;
    return n;
}
static_assert(durationTicks(classic)==150000&&durationTicks(tour)==75000&&durationTicks(lanes)==90000&&durationTicks(beds)==52000);
} // namespace pg::timing
