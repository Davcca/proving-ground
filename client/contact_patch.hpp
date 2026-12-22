#pragma once
#include "tirefeel.hpp"
#include <memory>
#include <algorithm>

namespace pg::art::patch {
// Bands in the solver run inside out on both sides. A view from
// behind needs the opposite order for the two left-hand wheels.
constexpr int lane(int wheel,int column){return 1+side(wheel)*(1-column);}
constexpr const char* edges[]={"Inner","Middle","Outer"};
constexpr const char* surfaces[]={"Dry","Wet","Slab","Paint","Slick","Gravel","Grass","Stone","Ice","Snow","Mud","Water","Rock"};
static_assert(std::size(surfaces)==int(Surface::Count));
// Allocate the rounding remainder to the largest fractional shares.
// A fully supported wheel should display 100% in total on both screens.
inline std::array<int,3> percentages(const Corner& wheel){
    std::array<int,3> result{};
    if(wheel.detached||wheel.load<1.)return result;
    double sum=0.;
    const auto& tread=wheel.tire.band;
    for(auto& b:tread)if(b.load>=.01)sum+=b.load;
    if(sum<=0.)return result;
    int left=100;
    std::array<double,3> fraction{};
    for(int k=0;k<3;k++){
        double amount=tread[k].load>=.01?100.*tread[k].load/sum:0.;
        left-=result[k]=int(amount);
        fraction[k]=amount-result[k];
    }
    for(;left>0;--left){
        auto it=std::max_element(fraction.begin(),fraction.end());
        ++result[it-fraction.begin()];*it=-1.;
    }
    return result;
}
struct Sample {
    const Band& data;
    int index;
    bool planted;
    double share=0.,capacity=0.,used=0.;
    V force{};
    Sample(const Corner& w,int wheel,int column)
        :data(w.tire.band[lane(wheel,column)]),index(lane(wheel,column)),
         planted(!w.detached&&w.load>=1.&&data.load>=.01){
        if(!planted)return;
        share=data.load/w.load;
        capacity=data.mu*data.load;
        // The tiny circle is in each tire's own frame. Positive x
        // is drive, positive y pushes the car to the left.
        if(capacity>1.e-6){
            force=V{-data.fy,-data.fx}/capacity;
            used=norm(force);
        }
    }
    const char* road()const{return planted?surfaces[int(data.surface)]:"–";}
};
inline bool pending(const Corner& w){
    const auto& b=w.tire.band;
    return !w.detached&&w.load>=1.&&b[0].load+b[1].load+b[2].load<.01;
}
// Run one isolated 2 ms step for the map. This includes the actual
// suspension geometry, camber and tire radius at this launch.
struct Preview {
    Setup spec{};
    Location where=Location::Count;
    double velocity=0.;
    int line=0;
    std::array<std::array<Band,3>,2> front{};
    void read(const Setup& config,Location l,int cm,double speed){
        if(where==l&&line==cm&&velocity==speed&&config==spec)return;
        spec=config;where=l;line=cm;velocity=speed;
        auto at=approachLine::approach(l,cm);
        auto car=std::make_unique<Car>(spec);
        car->place(at.p,at.yaw,speed);
        Controls u{};u.gear=1;u.flags=Controls::Raw|Controls::Coast;
        car->step(u);
        for(int i=0;i<2;++i)for(int j=0;j<3;j++)
            front[i][j]=car->state.wheels[i].tire.band[lane(i,j)];
    }
};
inline touch::TireReadout::Phase condition(const State& state){
    // Combined force can drop *after* breakaway. The status uses
    // the same slip, demand and trail signals as the controller.
    touch::TireReadout t;
    for(int i=0;i<4;i++){
        auto& w=state.wheels[i];t.add(w,i,touch::TireFeel(w));
    }
    return t.phase();
}
}
