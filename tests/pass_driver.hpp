#pragma once
#include "game.hpp"
#include "valley.hpp"
// Test driver. It only outputs left stick, right trigger and left
// trigger. Grade and corner radius come from the same road the player
// sees. It never writes to the car, the motion integrator or the clock.
namespace pg::alpine::test {
struct Pace {
    double lateral=4.7,braking=3.55,limit=43.;
};
constexpr Pace roadPace(Weather w){
    switch(w){
        case Weather::Rain:return {3.8,2.95,39.};
        case Weather::Downpour:return {2.8,2.09,31.};
        case Weather::Snow:return {1.19,.84,20.};
        case Weather::Frost:return {.44,.18,12.};
        default:return {};
    }
}
inline Driver controls(const Car& car,bool down,Pace pace){
    auto& l=pass();
    int way=down?-1:1;
    auto f=car.frame();
    auto h=l.locate(f.p);
    double v=max(0.,car.speed());
    double forward=5.+v*.41;
    auto target=l.at(h.s+way*forward);
    V aim=f.local(target.at);
    double turn=std::atan((spec::base+.0033*v*v)*(2.*aim.y/max(12.,norm2(aim.flat()))))/.54;
    double desired=pace.limit;
    for(double dist=-4.;dist<325.;dist+=5.){
        auto pt=l.at(h.s+way*dist);
        double curve=abs(pt.curve);
        double bank=pt.curve<0?pt.bank:-pt.bank;
        double g=max(.18,pace.lateral+bank*7.);
        desired=min(desired,sqrt(g/max(.0005,curve)+2.*pace.braking*max(0.,dist-13.)));
    }
    double diff=desired-v;
    auto grade=(target.at.z-l.at(h.s).at.z)/forward;
    double throttle=sat(.127+.12*diff+1.23*grade);
    double stop=sat(-.108*diff-.107-.62*grade);
    return {clamp(turn,-1.,1.),throttle,stop,0.,true};
}
} // namespace pg::alpine::test
