#pragma once
#include "model.hpp"

namespace pg {
// A wheel can be below road speed even without a brake request. Use the
// same contact and actuator tests for the two displays and the pedals.
struct WheelIntervention {
    double contact,braking,relief,cut;
    bool powering;
    WheelIntervention(const State& a,int i){
        const auto& w=a.wheels[i];
        const auto& m=a.ev.motor[i/2];
        const auto& u=a.inputs;
        contact=w.detached?0.:smooth(80.,1600.,w.load);
        braking=u.enabled(Controls::NoABS)&&abs(a.pathSpeed)>2.?
            smooth(.02,.19,u.brake)*contact:0.;
        relief=braking*sat(1.-w.brake.absScale);
        powering=u.enabled(Controls::NoTC)&&a.ev.traction>0.&&
            m.requested*u.gear>0.&&m.permitted*u.gear>0.;
        cut=powering?sat(1.-m.tc)*smooth(.015,.18,u.power)*contact:0.;
    }
};
struct DriveInterventions {
    double relief=0.,cut=0.;
    bool regenLimited=false;
    explicit DriveInterventions(const State& a){
        for(int i=0;i<4;i++){
            WheelIntervention w(a,i);
            relief=max(relief,w.relief);
            cut=max(cut,w.cut);
        }
        if(a.ev.regenDemand>0.&&a.inputs.enabled(Controls::NoABS))
            for(auto& m:a.ev.motor)regenLimited|=m.tc<.99&&m.requested*a.inputs.gear<0.;
    }
};
} // namespace pg
