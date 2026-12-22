#pragma once
#include "site.hpp"

namespace pg::kick {
// The guided plate extends under keepers at both edges. At rest the
// unbroken running surface has the same material as the rest of the bay.
// In a split test the joint travels with the moving sheet.
inline constexpr double entry=13.22,exit=15.78,width=3.74;
inline constexpr double strike=.205,hold=.27,clear=.21,reset=.82;
inline constexpr int stepMM=85;
constexpr int travelMM(const builder::Bay& b){
    return b.shape==builder::Shape::Kick?stepMM*b.level:0;
}
inline int slot(const builder::Track& track,V p){
    if(!track.near(p)||abs(p.y-builder::center)>width)return -1;
    int i=track.index(p.x);
    if(track.bays[i].shape!=builder::Shape::Kick)return -1;
    double x=p.x-(builder::begin+i*builder::length);
    return x>=entry&&x<exit?i:-1;
}
struct Phase {
    double offset=0.,speed=0.;
};
struct Stroke {
    double when=0.,last=0.,returning=0.;
    double front=0.,rear=0.,work=0.;
    uint32_t strokes=0,tires=0;
    Phase phase(int mm,double now)const;
    bool operator==(const Stroke&)const=default;
};
struct Bank {
    std::array<Stroke,builder::count> slides{};
    uint32_t used=0,active=0;
    bool operator==(const Bank&)const=default;
    bool valid(const Road&,double clock)const;
    void advance(double now);
    void contact(int id,int wheel,double normal,double along,double now);
    // Signed external work and lateral impulse are integrated using
    // contact force and plate motion, never a commanded yaw impulse.
    void react(int id,int wheel,double impulse,double speed){
        auto& q=slides[id];
        (wheel<2?q.front:q.rear)+=impulse;
        q.work+=impulse*speed;
    }
    Phase read(const builder::Track& track,int id,double now)const{
        return active&(1u<<id)?slides[id].phase(travelMM(track.bays[id]),now):Phase{};
    }
    bool supports(V p,double radius,double now)const;
    Surface pavement(const Road&,V p,double now)const;
    double velocity(const Road& road,V p,double now)const{
        if(!active)return 0.;
        int i=slot(road.track,p);
        return i<0?0.:read(road.track,i,now).speed;
    }
};
static_assert(sizeof(Stroke)==56&&sizeof(Bank)==456);
} // namespace pg::kick
