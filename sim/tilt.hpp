#pragma once
#include "site.hpp"

namespace pg::tilt {
// One generalized coordinate per independent bridge. All hinges run along
// world X. Positive pitch raises the far (+Y) end. The torsion spring
// rests just past the near stop, so the entry lip returns to the ground.
constexpr int lanes=5, count=20;
constexpr int first[]={0,1,3,6,18,count};
constexpr double track[]={1004.,1020.,1036.,1052.,1068.};
struct Deck {
    V pin{};
    V half{};
    double limit=0.,inertia=0.,spring=0.,damper=0.;
    double direction=1.;
    Pose pose(double q)const{return {pin,rx(direction*(limit+q))};}
    Pose shaft()const{return {{pin.x,pin.y,base().z},{}};}
    V base()const{return {half.x-.09,min(.25,.15*half.y),.5*(pin.z-half.z-.04)};}
    double potential(double q)const{return spring*q*(.5*q-.055*limit);}
    bool close(V p,double margin)const{
        return abs(p.x-pin.x)<=half.x+margin&&abs(p.y-pin.y)<=half.y+.02+margin&&
               p.z<=2.*(pin.z+half.z)+margin&&p.z>=-.32-margin;
    }
};
extern const std::array<Deck,count> decks;
inline bool bounds(V p,double d=0.){
    return abs(p.x-1036.)<=35.+d&&abs(p.y-198.)<=71.+d&&abs(p.z-1.95)<=2.35+d;
}
struct Motion {
    // q = 0 on the entry stop, -2*limit at the opposite stop.
    double q=0.,w=0.,load=0.,moment=0.,tap=0.;
    double damping=0.,stops=0.,received=0.;
    double impulse=0.,weight=0.;
    bool operator==(const Motion&)const=default;
    bool valid(const Deck&)const;
};
struct Contact {
    int plate=-1;
    double gap=1.e7;
    V normal=Z;
    bool face=false;
};
struct Bank {
    std::array<Motion,count> at{};
    uint32_t touched=0,closed=0;
    bool operator==(const Bank&)const=default;
    bool near(const Road& r,V p,double d=0.)const{
        return !closed&&archOpen(r)&&bounds(p,d);
    }
    bool valid(const Road&)const;
    void advance(double dt,double ratio=1.);
    double angle(int i)const{return decks[i].direction*(decks[i].limit+at[i].q);}
    Pose pose(int i)const{return decks[i].pose(at[i].q);}
    V velocity(int i,V point)const{
        if(i<0)return {};
        V arm=point-decks[i].pin;
        double speed=decks[i].direction*at[i].w;
        return {0.,-arm.z*speed,arm.y*speed};
    }
    // 'impulse' is applied to the other body. The equal and opposite
    // impulse loads the shaft. Reaction forces at its bearings do no work.
    void react(int i,V point,V impulse){
        if(i<0)return;
        touched|=uint32_t(1)<<i;
        auto& b=at[i];
        V arm=point-decks[i].pin;
        b.impulse-=decks[i].direction*(arm.y*impulse.z-arm.z*impulse.y);
        b.weight+=impulse.z;
    }
    // Exposed edges, underside and pivot pedestals are all solid. For
    // tread contact also require support under the particular tread band.
    bool query(V p,double reach,Contact&)const;
    bool present(V p,double reach)const;
    bool overlaps(Pose box,V half,double margin)const;
};
inline double inverseMass(int i,V point,V normal){
    if(i<0)return 0.;
    return sq(cross(point-decks[i].pin,normal).x)/decks[i].inertia;
}
}
