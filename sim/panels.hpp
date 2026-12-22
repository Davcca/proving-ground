#pragma once
#include "crash.hpp"
namespace pg::parts {
// The shell and its still-attached unsprung masses react as a common
// rigid body during the instantaneous transfer of impulse. The existing
// suspension velocities are superposed, never discarded.
struct Carrier {
    Car& car;
    Pose frame;
    double mass;
    V com;
    M inverse;
    explicit Carrier(Car& c);
    V speed(V at)const{
        auto& a=car.state;
        return a.v+cross(a.body.r*a.w,at-a.body.p);
    }
    void apply(V at,V impulse,V torque={}){
        auto& a=car.state;
        V dw=inverse*(cross(at-com,impulse)+torque);
        a.v+=impulse/mass+cross(dw,a.body.p-com);
        a.w+=a.body.r.inv(dw);
    }
};
struct Body {
    Panel id;
    PanelMotion& m;
    const PanelDef& shape;
    double mass;
    M inverse;
    Body(Panel id,ImpactFrame& f):id(id),m(f.parts[int(id)]),shape(frameDef().parts[int(id)]),
        mass(panelMass(id)),inverse(m.pose.r*m.inverse*m.pose.r.transpose()){}
    V speed(V at)const{return m.v+cross(inverse*m.momentum,at-m.pose.p);}
    void apply(V at,V impulse,V torque={}){
        m.v+=impulse/mass;
        m.momentum+=cross(at-m.pose.p,impulse)+torque;
    }
    void turn(double dt);
};
constexpr double compliance(V r,V dir,M inv){
    V t=cross(r,dir);
    return dot(t,inv*t);
}
// The exhaustive mode is a differential check for the ground filter.
enum class Outline { Filtered, Exhaustive };
void step(Car&,double,Outline mode=Outline::Filtered);
void snap(State&,Panel,int);
} // namespace pg::parts
