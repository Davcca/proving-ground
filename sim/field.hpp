#pragma once
#include "model.hpp"
namespace pg {
// Derived measurements only. Sampling follows solver ticks, including
// the short liftoff events between display frames. A missing wheel never
// counts as airborne time.
struct FieldStats {
    int airborne=0,peakLift=0,liftTicks=0,twoTicks=0,flightTicks=0,longest=0;
    double longestDistance=0,peakLoad=0,worstTravel=0,peakBank=0;
    double peakGrade=0,jumpSpeed=0,touchdownSpeed=0;
    V departed{},landed{};
    void sample(const Car& car){
        auto& a=car.state;
        airborne=0;
        bool detached=false;
        for(auto& wheel:a.wheels){
            if(wheel.detached){detached=true;continue;}
            airborne+=wheel.load<1.;
            peakLoad=max(peakLoad,wheel.load);worstTravel=max(worstTravel,abs(wheel.q));
        }
        auto& r=a.body.r;
        peakBank=max(peakBank,abs(std::atan2(r.b.z,r.c.z)));
        peakGrade=max(peakGrade,abs(r.a.z));
        if(detached||r.c.z<=.54){flightTicks=0;airborne=0;return;}
        peakLift=max(peakLift,airborne);
        liftTicks+=airborne>0;twoTicks+=airborne>=2;
        if(airborne==4){
            if(!flightTicks){departed=a.body.p;jumpSpeed=norm(a.v);}
            ++flightTicks;
        }else if(flightTicks){
            if(flightTicks>longest){
                longest=flightTicks;landed=a.body.p;longestDistance=gap(landed,departed);
                touchdownSpeed=norm(a.v);
            }
            flightTicks=0;
        }
    }
};
} // namespace pg
