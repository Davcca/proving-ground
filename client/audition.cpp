#include "audition.hpp"
namespace pg::audio {
Audition::Audition(Clip kind):clip(kind){
    switch(clip){
    case Brakes:car.station(Location::Split,true);break;
    case Slide:car.station(Location::Ice);break;
    case Ford:{
        auto& m=start(Location::Ford);
        // Begin on the flat approach after the six mud ridges.
        car.place({904.,m.p.y},m.yaw,10.8);
        break;}
    case Launch:car.station(Location::Straight);break;
    case Airflow:car.place(start(Location::Straight).p,0,38.);break;
    case Pole:car.place({1180.,229.60},0,14.);break;
    case Terrain:{
        auto& road=car.spec.road.track;
        road.enabled=1;
        // Two 90 mm loose shoulders. Each pair of tires makes fresh
        // tracks on its side while the other pair stays on pavement.
        road.bays[0]={builder::Shape::Flat,0,uint8_t(Surface::Snow),uint8_t(Surface::Dry),3};
        road.bays[1]={builder::Shape::Flat,0,uint8_t(Surface::Dry),uint8_t(Surface::Mud),3};
        car.place({builder::begin-2.9,builder::center},0.,7.1);
        break;}
    }
    mic.sample(car);
}
bool Audition::advance(double delta){
    elapsed+=max(0.,delta);
    if(elapsed>=ticks*spec::tick)return false;
    int target=clamp(int(elapsed/spec::tick+1.e-7),step,ticks);
    while(step<target){
        Controls u;
        u.flags=Controls::Raw|Controls::Coast;
        switch(clip){
        case Brakes:u.brake=step>=360;break;
        case Slide:u.flags|=Controls::NoTC;u.power=step>=175&&step<1690;u.brake=step>=1900;break;
        case Ford:u.power=.094;break;
        case Launch:u.flags=Controls::Raw;u.power=step>=75&&step<1540;break;
        case Airflow:if(step==560)u.flags|=Controls::FrontLeft;break;
        case Pole:break;
        case Terrain:
            u.power=sat(.044+.48*(7.1-car.speed()));
            u.steer=clamp(.19*(builder::center-car.state.body.p.y)-1.4*car.state.body.r.a.y,-.32,.32);
            break;
        }
        car.step(u);mic.sample(car);++step;
    }
    return true;
}
} // namespace pg::audio
