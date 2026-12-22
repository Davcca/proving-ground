#include "course.hpp"
#include "field.hpp"
#include "replay.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
using namespace pg;
namespace {
struct Demo {
    Location where;
    double target;
    double initial;
    double finish;
    int seconds;
    bool climb=false;
};
struct Trace {
    FieldStats stats;
    V end{};
    double height=-1.e6,damage=0,velocity=0;
    int moved=0;
    bool healthy=true;
};
Trace drive(const Demo& sample){
    auto c=std::make_unique<Car>();
    auto& m=start(sample.where);
    c->place(m.p,m.yaw,sample.initial);
    Trace trace;
    for(int tick=0;tick<sample.seconds*500;++tick){
        auto r=c->frame();auto p=r.p;double v=c->speed();
        if((p.x-sample.finish)*cos(m.yaw)>=0.)break;
        if(tick>2000&&v<.35)break;
        double steer=clamp(.24*r.local(V{p.x+cos(m.yaw)*(6+v*.54),m.p.y,p.z}).y*14./(9.+v*v*.46),-.82,.82);
        double power=sample.climb?1.:sat(.115+.30*(sample.target-v));
        double brake=sample.climb?0.:sat(.16*(v-sample.target-.28));
        c->step({steer,power,brake,0,1,Controls::Raw});
        trace.stats.sample(*c);
        trace.height=max(trace.height,p.z);
        if(!c->healthy()){trace.healthy=false;break;}
    }
    trace.moved=c->state.markers.count;trace.velocity=c->speed();trace.end=c->frame().p;trace.damage=c->damage();
    return trace;
}
}
int main(int argc,char** argv){
    fs::path dir=argc>1?argv[1]:"runs/field";fs::create_directories(dir);
    std::ofstream out(dir/"report.md");
    bool okay=true;
    auto check=[&](bool ok,const char* why){if(!ok){okay=false;std::cerr<<why<<"\n";}return ok?"Pass":"FAIL";};
    out<<"# Proving ground · elevation and grip\n\n";
    auto& map=site();
    bool paved=true,balanced=true;
    for(auto g:course::climbs)for(double x:{754.,795.,814.,861.,915.,949.}){
        if(abs(map.height(x,g.y())-map.height(x,310.))>1.e-9)balanced=false;
        for(int s:{-1,1}){
            Surface expect=g.start==Location::SplitGrade&&s>0?Surface::Ice:g.surface;
            if(map.surface(x,g.y()+s*.79)!=expect)paved=false;
        }
    }
    double slope=(map.height(830.,310.)-map.height(810.,310.))/20.;
    out<<"- "<<check(paved,"Lane material")<<" · All 72 tire samples have the intended material, including the split lane.\n";
    out<<"- "<<check(balanced&&abs(slope-.2)<1e-8,"Slope")<<" · Six lanes share a "<<slope*100<<"% grade and a "
       <<map.height(course::summit,310.)<<" m summit.\n";
    auto c=std::make_unique<Car>();
    int valid=0;
    for(int s=0;s<int(Location::Count);++s){
        auto l=Location(s);c->station(l,false);
        for(int n=0;n<200;n++)c->step({0.,0.,1.});
        bool clear=c->healthy()&&!c->state.markers.count&&c->damage()<.001&&c->state.shell.contact<1.&&norm(c->state.v)<.20;
        if(!clear)std::cerr<<start(l).label<<" rest damage "<<c->damage()<<" speed "<<norm(c->state.v)<<" N "<<c->state.shell.contact<<"\n";
        valid+=clear;
    }
    out<<"- "<<check(valid==int(Location::Count),"Rest starts")<<" · "<<valid<<" brake-held starts without contact damage.\n";
    out<<"\n## Drives at 500 Hz\n\nStandard car and assists. Power climbs use full throttle. The controlled dry and wet runs hold 50.4 km/h with the pedals. Other runs track the entry speed. "
       <<"Tire lift means at least one attached wheel carried less than 1 N. All four must be unloaded for a flight, measured until first touchdown. "
       <<"Distance is horizontal travel of the sprung center of mass during the longest uninterrupted flight. These are simulation checks.\n\n"
       <<"| Start | Entry km/h | End x (m) | Top (m) | Lift (s) | Two or more (s) | Flight (s) | Air (m) | Peak tire (kN) | Damage | Result |\n"
       <<"|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|\n";
    constexpr Demo cases[]={{Location::DryGrade,14,0,945,32},{Location::WetGrade,14,0,945,32},
        {Location::DryGrade,0,0,945,32,true},{Location::WetGrade,0,0,945,32,true},
        {Location::ShaleGrade,0,0,945,32,true},{Location::SnowGrade,0,0,945,36,true},
        {Location::IceGrade,0,0,945,32,true},{Location::IceGrade,0,16,945,32,true},{Location::SplitGrade,0,16,945,32,true},
        {Location::Descent,4,4,945,24},{Location::Garden,4,4,952,66},{Location::Articulation,3.3,3.3,952,99},
        {Location::Ruts,6,6,952,45},{Location::Rollers,10,10,952,30},{Location::ShortCourse,11,11,969,18},
        {Location::Ford,7,7,852,26},{Location::Width,13,13,1872,30},{Location::Flight,22,22,887,16},{Location::Gap,27,27,887,16}};
    out<<std::fixed<<std::setprecision(3);
    for(auto& d:cases){
        auto t=drive(d);auto& f=t.stats;
        bool ice=d.where==Location::IceGrade&&!d.initial;
        bool jump=d.climb&&(d.where==Location::DryGrade||d.where==Location::WetGrade);
        bool success=t.healthy&&!t.moved;
        if(jump)success&=f.longestDistance>40.&&t.damage>.18&&t.damage<=1.;
        else success&=t.damage<.18;
        if(!d.climb&&(d.where==Location::DryGrade||d.where==Location::WetGrade))
            success&=t.height>11.30&&f.longest<5&&t.damage<.01;
        if(ice)success&=t.end.x>803.&&t.end.x<course::summit-5&&t.velocity<.36;
        else success&=(t.end.x-d.finish)*cos(start(d.where).yaw)>=0.;
        if(d.climb&&!ice)success&=t.height>11.30;
        if(d.where==Location::Garden)success&=f.liftTicks>250&&f.worstTravel>.07;
        if(d.where==Location::Articulation)success&=f.twoTicks>1200&&t.damage<.01;
        if(d.where==Location::Rollers)success&=f.peakLift>=2;
        if(d.where==Location::Flight)success&=f.longest>120&&f.longestDistance>6.&&t.damage<.045;
        if(d.where==Location::Gap)success&=f.longest>300&&f.longestDistance>16.&&t.damage<.045;
        out<<"| "<<start(d.where).label<<(d.climb?" (power)":"")<<" | "<<3.6*d.initial<<" | "<<t.end.x<<" | "<<t.height<<" | "
           <<f.liftTicks*spec::tick<<" | "<<f.twoTicks*spec::tick<<" | "<<f.longest*spec::tick<<" | "<<f.longestDistance<<" | "
           <<f.peakLoad*.001<<" | "<<t.damage<<" | "<<check(success,start(d.where).label)<<" |\n";
    }
    out<<"\nThe ice run from rest is expected to lose momentum below the crest. The rolling approach must clear it. Full-power dry and wet climbs exercise the flight and impact solver. They must damage the car, while a controlled ascent must crest without sustained flight.\n";
    return okay?0:1;
}
