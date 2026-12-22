#pragma once
#include "model.hpp"
#include <vector>
namespace pg {
struct Strike {
    int side=1;
    double height=.097, slope=.152, speed=60./3.6;
    double step=.002;
    bool driver=false;
};
struct Trial {
    Car before,intact,damaged;
    double peakLoad=0,minPressure=500,peakLinkN=0;
};
Trial strikeTest(const Strike& s);
enum class Match {Clean,Damage,Repaired,HotIntact,HotDamage};
Car matchCar(const Trial&,Match,V rear={0,0,0},bool siteRoad=false);
struct Pull {
    double offset=0,yaw=0,torque=0,toe=0,meanYaw=0,steer=0;
    std::vector<V> path;
};
Pull pull(Car car,int side,double dt,bool brake);
struct PoseSample {
    Pose pose;
    std::array<double,4> travel{},spin{},angle{},camber{};
    double velocity=0;
    constexpr bool operator==(const PoseSample&)const=default;
};
PoseSample sample(const Car&);
PoseSample blend(const PoseSample&,const PoseSample&,double t);
}
