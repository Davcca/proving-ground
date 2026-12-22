#pragma once
#include "site.hpp"

namespace pg::rollers {
// Four independent flush belts. Addresses always refer to the car's
// left and right when facing east, even if it backs across the rig.
// Each long belt runs on a pair of drums below the pavement. An unset
// corner is rigid pavement. A belt keeps moving when the wheel leaves.
inline constexpr int positions=4*builder::count;
inline constexpr double halfLength=6.,inset=.14,inner=.16,outer=1.42;
inline constexpr double light=38.,heavy=152.;
inline constexpr int ballast=10;
inline constexpr int FL=1,FR=2,RL=4,RR=8;
inline constexpr int patterns[]={0,FL,RL,FL|RL,FL|RR,15-FL,15-RL,FL|FR,RL|RR,15,15};
constexpr int mask(int level){
    unsigned index=level<0?-level:level;
    if(index>=std::size(patterns))return 0;
    int m=patterns[index];
    return level<0?((m&5)<<1)|((m&10)>>1):m;
}
constexpr int mask(builder::Bay q){
    return q.shape==builder::Shape::Rollers?mask(q.level):0;
}
constexpr const char* name(int level){
    switch(level){
        case 1:return "Front left";case -1:return "Front right";
        case 2:return "Rear left";case -2:return "Rear right";
        case 3:return "Both left";case -3:return "Both right";
        case 4:return "FL + RR";case -4:return "FR + RL";
        case 5:return "All except FL";case -5:return "All except FR";
        case 6:return "All except RL";case -6:return "All except RR";
        case 7:return "Both front";case 8:return "Both rear";
        case 9:return "All four";case 10:return "All four · heavy";
    }
    return "None";
}
inline bool fitted(const builder::Track& track){
    if(track.enabled)for(auto& b:track.bays)if(mask(b))return true;
    return false;
}
inline bool stand(const builder::Track& track){return track.enabled&&mask(track.bays[0]);}
inline double mass(const builder::Track& track,int id){
    return track.bays[id/4].level==ballast?heavy:light;
}
inline int slot(const builder::Track& track,V p){
    if(!track.near(p))return -1;
    int i=track.index(p.x),m=mask(track.bays[i]);
    if(!m)return -1;
    double x=p.x-(builder::begin+(i+.5)*builder::length),y=p.y-builder::center;
    if(abs(y)<inner||abs(y)>outer||abs(x)<inset||abs(x)>inset+halfLength)return -1;
    int side=(x<0?2:0)+(y<0?1:0);
    return m&(1<<side)?4*i+side:-1;
}

struct Rotor {
    double speed=0.,travel=0.,peak=0.;
    double pending=0.,loss=0.,contact=0.;
    double energy(double m)const{return .5*m*speed*speed;}
    bool operator==(const Rotor&)const=default;
};
struct Bank {
    std::array<Rotor,positions> rotors{};
    uint32_t used=0,active=0;
    bool operator==(const Bank&)const=default;
    bool valid(const Road& road,double now)const;
    void advance(double h,const builder::Track& track);
    bool supports(V p,double radius)const;
    void react(int id,double impulse){
        if(!impulse||id<0)return;
        // The tire or other touching body receives +impulse. Stage the
        // equal and opposite impulse so that all strips and wheels see
        // the same pre-solve belt velocity, independent of solve order.
        rotors[id].pending-=impulse;
        active|=1u<<id;used|=1u<<id;
    }
    double velocity(int id)const{return id<0?0.:rotors[id].speed;}
};
struct Reading {
    double work=0.,loss=0.,peak=0.;
    std::array<double,4> speed{};
    explicit Reading(const Bank& bank,int bay=-1);
};
static_assert(positions==32&&sizeof(Bank)==48*positions+8);
} // namespace pg::rollers
