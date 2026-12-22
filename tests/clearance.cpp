// Compare the optional early rejection of elevated outline samples to
// exhaustive contact queries on exactly the same loose sheet and road.
#include "arch.hpp"
#include "bonnet.hpp"
#include "panels.hpp"
#include "recipes.hpp"
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <stdexcept>
using namespace pg;
using namespace pg::parts;
namespace {
struct Drop {
    const char* name;
    V point;
    Fixture fixture=Fixture::Site;
    bool crown=false;
    int lane=-1;
};
constexpr double gaps[]{-.012,-.0002,.006,.00749,.0075,.00751,.00949,.00951,.01049,.0105,.01051,.03,.24};
constexpr Panel sheets[]{Panel::LeftFront,Panel::RightRear,Panel::Hood,Panel::Nose,Panel::Tail,
    Panel::LeftWing,Panel::RightLight,Panel::LeftTail};
void release(Car& car,Panel id){
    auto& a=car.state;
    auto& f=a.shell.impactFrame;
    a.clock=1.;
    for(int j=0;j<mountsOn(id);j++)snap(a,id,j);
    f.waiting|=panelBit(id);
    advancePanels(car,.0002);
    auto& p=f.parts[int(id)];
    if(!p.moving||!p.free||p.pinned)throw std::runtime_error("Panel did not release "+std::to_string(int(id)));
}
}
int main(int argc,char** argv)try{
    if(argc!=2)return 2;
    std::filesystem::path dir=argv[1];
    std::filesystem::create_directories(dir);
    std::ofstream out(dir/"report.md");
    out<<"# Loose panel clearance\n\n"
       <<"Eight released assemblies, several angles and 13 offsets, including both sides of the "
       <<"7.5 mm edge and 3 mm guard. Each pose runs one 0.2 ms substep twice. "
       <<"The reference checks every eligible edge point. The table counts complete state matches and "
       <<"the subset that registered road or deck force.\n\n"
       <<"| Drop | Matches | Road or deck |\n|---|---:|---:|\n";
    auto pole=site().objects[2].center.flat();
    const Drop drops[]{
        {"Straight",{530,1050}},{"Ditch bottom",{1212,111.97}},
        {"Rollover edge",{1217,113.1}},{"Ditch end",{1220,112.3}},
        {"Runout",{1226,114.3}},{"Negative bump",{815.2,730.8}},
        {"Launch ramp",{1196,150}},{"Fixed curb",{1123.7,350.9}},
        {"Adjustable curb",{1124.2,390.9},Fixture::AdjustableCurb},
        {"Custom, level",{281.,390.},Fixture::Site,false,16},
        {"Custom, verge",{302.,394.},Fixture::Site,false,16},
        {"Custom, at the entry",{264.,390.},Fixture::Site,false,16},
        {"Custom, bank",{271.,390.},Fixture::Site,false,6},
        {"Custom, ledges",{302.,390.},Fixture::Site,false,2},
        {"Pole",pole},{"Perimeter",{.05,924.}},
        {"High Loop",arch::sections()[180].at,Fixture::Site,true},
        {"Lab plane",{-4.,2.},Fixture::Level},{"Lab slope",{3.,2.},Fixture::Incline}};
    auto seed=std::make_unique<Car>();
    auto fast=std::make_unique<Car>();
    auto ref=std::make_unique<Car>();
    int total=0,loaded=0;
    for(auto scene:drops){
        int count=0,touch=0;
        for(auto id:sheets){
            Road r;
            r.layout=scene.fixture;r.grade=.20;r.curbHeight=.18;
            if(scene.lane>=0)r.track=builder::recipes[scene.lane].track;
            seed->spec.road=r;
            seed->place({100.,1050.},0.);
            release(*seed,id);
            auto& shape=frameDef().parts[int(id)];
            for(int k=0;k<6;k++){
                auto& f=seed->state.shell.impactFrame;
                auto& m=f.parts[int(id)];
                if(k==3)for(int i:shape.nodes){
                    auto point=frameDef().patch[i].at;
                    f.point[i].displacement=V{.043*sin(8.*point.y),.023*sin(3.*point.z),.067*cos(6.*point.x)};
                }
                V origin=scene.point+V{.21*sin(k),.14*cos(k),0.};
                m.pose={origin,rz(1.37*k)*rx(.34*k)*ry(-.79*k)};
                double base=-1.e6;
                for(auto& q:shape.outline)if(f.shed[q.nodes[0]]==ImpactFrame::independent){
                    V x=q.position(f);
                    if(id==Panel::Hood)x.z+=HoodPoint(q.at).position(f);
                    V offset=m.pose.r*(x-m.center);
                    base=max(base,(scene.crown?origin.z+arch::depth:elevation(r,origin+offset))-offset.z);
                }
                if(base< -100.)throw std::runtime_error("Missing outline "+std::to_string(int(id)));
                for(double gap:gaps){
                    // A tiny incident velocity puts samples directly on either side of the cutoffs.
                    m.v={.17,-.23,-.001};m.momentum={};m.pose.p.z=base+gap;
                    *fast=*seed;*ref=*seed;
                    step(*fast,.0002);
                    step(*ref,.0002,Outline::Exhaustive);
                    if(!(fast->state==ref->state)||fast->massMask!=ref->massMask)
                        throw std::runtime_error(std::string(scene.name)+" panel "+std::to_string(int(id))+
                                                 " angle "+std::to_string(k)+" gap "+std::to_string(gap));
                    touch+=fast->state.shell.impactFrame.parts[int(id)].onGround!=0.;
                    ++count;
                }
            }
        }
        total+=count;loaded+=touch;
        out<<"| "<<scene.name<<" | "<<count<<" | "<<touch<<" |\n";
    }
    out<<"\n"<<total<<" matching states, "<<loaded<<" with support force. "
       <<"The [rollover replay](rollover.md) exercises the filter in a continuous drive.\n";
    if(!out||loaded<500||total<8000)throw std::runtime_error("Insufficient drop coverage");
    std::cout<<total<<" matching poses "<<loaded<<" on road or deck\n";
    return 0;
}catch(std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
