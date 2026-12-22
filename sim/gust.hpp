#pragma once
#include "lane.hpp"

namespace pg {
struct Site;
struct State;
struct Setup;
struct Car;
namespace gust {
using namespace builder;
// One closed bank of four fans along the outside edge of a 16 m bay.
// The outer faces, not the recessed moving blades, bound the solid.
constexpr V dimensions{12.8,1.42,3.2};
constexpr double outlet=4.64;
constexpr double revolutions=1.16; // turns per second at each 6 m/s step
constexpr int blades=9;
constexpr double middle(int i){return begin+length*(i+.5);}
constexpr V position(int i,int direction){
    return {middle(i),center-direction*(outlet+.5*dimensions.y),.5*dimensions.z};
}
void equip(Site&);
double velocity(const Track&,V point);
inline bool nearBank(const Track& t,V p,double margin=0.){
    return t.enabled&&p.x>=begin-margin&&p.x<end+margin&&abs(p.y-center)<14.+margin&&
           p.z<4.8+margin&&p.z>=-margin&&t.windy();
}
inline V local(const Track& t,V at){return nearBank(t,at)?Y*velocity(t,at):V{};}
// Increment over the existing still-air resistance. This leaves the
// ordinary rolling and impact models unchanged outside the outlet.
inline V pressureDelta(V v,V flow,double cdArea){
    return (v*norm(v)-(v-flow)*norm(v-flow))*(.602*cdArea);
}
struct Wind {
    V force{},moment{};
    double command=0,mean=0,front=0,rear=0;
};
Wind measure(const State&,const Setup&,V centerOfMass);
Wind measure(const Car&);
} // namespace gust
} // namespace pg
