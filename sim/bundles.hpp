#pragma once
#include "site.hpp"
#include <bit>

// Five used tires lashed to one post at each end of a removable
// barrier. Each belt can move in the road plane. The straps shear,
// the gap around the retaining post closes, then the carcass folds.
// These are game parameters. No load or injury rating is implied.
namespace pg::bundles {
inline constexpr int layers=5,count=16;
inline constexpr double mass=31.,free=.157,limit=.335;
// The first two posts stand alone in the Quarry. A dock post is
// 1.94 m from the centre of a 2.44 m container. Deduct one tire radius.
constexpr int openPosts=2;
constexpr double radius=.570,wall=1.94-1.22-radius;
constexpr bool backed(int slot){return slot>=openPosts;}
constexpr double height=.252;
constexpr double z(int i){return (i-2)*height;}
struct Belt {
    V at{},v{};
    bool operator==(const Belt&)const=default;
};
struct Contact {
    V normal{};
    double gap=1.e6;
    int layer=-1;
};
struct Stack {
    std::array<Belt,layers> belts{};
    double work=0.,dissipated=0.,bottom=0.,peak=0.,quiet=0.;
    std::array<double,layers> travel{};
    bool operator==(const Stack&)const=default;
    double energy()const;
    Contact nearest(V relative,double reach=1.e6)const;
    // Ground-plane impulse on the obstacle. Its sign is opposite to
    // the impulse that has just been applied to the car or the wheel.
    void react(int i,V impulse,bool dock=false);
    bool step(double dt,bool dock=false);
    bool valid(bool dock=false)const;
};
struct Bank {
    std::array<Stack,count> stacks{};
    uint32_t touched=0,live=0;
    bool operator==(const Bank&)const=default;
    bool valid(const Road& road)const;
    void advance(double dt);
    void react(int slot,int layer,V impulse){
        if(!norm2(impulse.flat()))return;
        live|=uint32_t(1)<<slot;touched|=uint32_t(1)<<slot;
        stacks[slot].react(layer,impulse,backed(slot));
    }
    // The direction of a unit impulse ON this stack, in world space.
    double inverse(int slot,int layer,V axis)const;
    V velocity(int k,int i)const{return stacks[k].belts[i].v;}
    Object tier(const Object& o,int i)const{
        auto part=o;
        part.center+=stacks[o.bundle].belts[i].at+Z*z(i);
        part.half.z=height*.5;
        return part;
    }
};
// Distances are instantaneous maxima across the hit posts. Work is
// cumulative over every post. Empty stacks are skipped.
struct Reading {
    double lower=0.,middle=0.,upper=0.,shear=0.;
    double peak=0.,work=0.,stored=0.,damping=0.,stops=0.;
    explicit Reading(const Bank&);
};
}
