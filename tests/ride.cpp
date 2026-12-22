#include "model.hpp"
#include <iostream>
#include <filesystem>
#include <fstream>
#include <iomanip>
using namespace pg;
namespace fs=std::filesystem;
namespace {
void rig(Car& car,double dt,V applied={}){
    // Isolate normal loads and suspension. Roller dyno has frictionless horizontal bearings.
    auto& a=car.state;
    std::array<HubLoad,4> hubs{};
    BodyLoad load;
    load.add(a.body.r.inv(applied),a.body.r.inv(-Z*a.body.p.z));
    for(int i=0;i<4;i++){
        auto& w=a.wheels[i];auto& H=hubs[i];
        auto g=geometry(w,i,0);w.camber=g.camber;w.angle=g.yaw;
        H.r=g.point-car.sprung.center;H.tangent=g.tangent;
        V travel=H.tangent*w.dq;
        H.vel=a.body.r.inv(a.v)+cross(a.w,H.r)+travel;
        H.bias=cross(a.w,cross(a.w,H.r))+2*cross(a.w,travel)+g.curvature*sq(w.dq);
        H.suspension=w.spring=springForce(car,i,w.damperW,w.stop);
        tireContact(car,i,g,H,dt);
        H.force=a.body.r.inv(Z*w.load);H.moment={};
    }
    car.advanceBody(hubs,load,dt);
}
struct Result {double travel=0,impulse=0,pitch=0,roll=0,minN=1e9,maxN=0;};
Result bump(Fixture f,double dt,std::ostream *trace=nullptr){
    Setup s;s.load.driver=0;s.road.layout=f;s.drag=0;
    Car car(s);car.place({},0,10);
    auto& a=car.state;Result r;
    for(int n=0;n<int(std::round(3/dt));n++){
        rig(car,dt);
        auto &w=a.wheels[0];
        r.travel=max(r.travel,abs(w.q));r.impulse+=w.load*dt;
        r.pitch=max(r.pitch,abs(a.body.r.a.z));r.roll=max(r.roll,abs(a.body.r.b.z));
        r.minN=min(r.minN,w.load);r.maxN=max(r.maxN,w.load);
        if(trace)*trace<<n*dt<<','<<w.load<<','<<a.wheels[1].load<<','<<a.wheels[2].load<<','<<a.wheels[3].load<<','<<w.q<<','<<a.body.r.b.z<<','<<a.body.r.a.z<<"\n";
    }
    return r;
}
}
int main(int argc,char**argv){
    fs::path path=argc>1?argv[1]:"runs/ride";
    fs::create_directories(path);std::ofstream o(path/"report.md");
    o<<std::setprecision(7)<<"# P02 · Sprung and unsprung motion\n\nIsolated vertical-reaction fixture. Moments use actual hub coordinates after deflection. Loads in N.\n\n|Load|kg|FL|FR|RL|RR|Weight error %|Pitch moment Nm|Roll moment Nm|Front / rear datum mm|FL / RL toe °|FL / RL camber °|\n|---|---|---|---|---|---|---|---|---|---|---|---|\n";
    bool pass=true;
    for(int i=0;i<4;i++){
        Setup s;s.road.layout=Fixture::Level;s.load.driver=0;
        if(i==1)s.load.driver=75;
        if(i==2)s.load.driver=s.load.passenger=68;
        if(i==3)s.load={75,0,110,{-.31,-.42,.37}};
        Car car(s);auto& a=car.state;
        for(int j=0;j<8000;j++)rig(car,.0005);
        auto m=car.metrics();double total=0;V moment{};
        o<<"|"<<std::array{"Curb","Driver","Seats","Cargo"}[i]<<"|"<<m.mass;
        for(int k=0;k<4;k++){
            double f=a.wheels[k].load;total+=f;moment+=cross(car.hub(k)-m.center,Z*f);o<<"|"<<f;
        }
        auto datum=[&](double x){return (car.frame()*V{x,0,.152}).z*1000;};
        auto &fl=a.wheels[0],&rl=a.wheels[2];
        o<<"|"<<(total/m.mass/gravity-1)*100<<"|"<<moment.y<<"|"<<moment.x<<"|"<<datum(2.4)<<" / "<<datum(.5)
         <<"|"<<-fl.angle/deg<<" / "<<-rl.angle/deg<<"|"<<fl.camber/deg<<" / "<<rl.camber/deg<<"|\n";
        pass&=abs(total/m.mass/gravity-1)<.001 && norm(moment)<4 && car.healthy();
        if(i==0)pass&=abs(total*.5-fl.load-a.wheels[1].load)<2;
        if(i==1)pass&=fl.load>a.wheels[1].load && m.mass==1899;
        if(i==3)pass&=rl.load>fl.load;
    }
    o<<"\n|Excitation|Hz|FL peak mm|FL impulse N s|Peak roll °|Peak pitch °|Min / max FL N|\n|---|---|---|---|---|---|---|\n";
    for(Fixture mode:{Fixture::BothBump,Fixture::LeftBump}){
        Result last;
        for(int hz:{250,500,1000,2000,4000}){
            std::string label=mode==Fixture::BothBump?"Paired":"Left";
            std::ofstream trace(path/(label+std::to_string(hz)+".csv"));trace<<"s,FL_N,FR_N,RL_N,RR_N,travel_m,sin_roll,minus_sin_pitch\n";
            auto r=bump(mode,1./hz,&trace);
            o<<"|"<<label<<"|"<<hz<<"|"<<r.travel*1000<<"|"<<r.impulse<<"|"<<r.roll/deg<<"|"<<r.pitch/deg<<"|"<<r.minN<<" / "<<r.maxN<<"|\n";
            if(hz>=2000)pass&=abs(r.travel/last.travel-1)<.02 && abs(r.impulse/last.impulse-1)<.02;
            pass&=r.minN>=0 && r.pitch>.001 && r.maxN>6000 && (mode==Fixture::BothBump?r.roll<1e-8:r.roll>.001);
            last=r;
        }
    }
    Setup s;s.road.layout=Fixture::Level;s.load.driver=0;Car car(s);
    car.state.body.p.z+=.33;
    double air=0,peak=0;for(int n=0;n<10000;n++){
        rig(car,.0005);auto& w=car.state.wheels[0];
        if(!w.load)air+=.0005;
        peak=max(peak,w.load);
    }
    o<<"\nDrop from 330 mm. FL airborne "<<air<<" s, peak "<<peak<<" N, settled load "<<car.state.wheels[0].load<<" N.\n";
    pass&=air>.1 && peak>10000 && abs(car.state.wheels[0].load-spec::curbN)<1 && car.healthy();
    o<<"\n"<<(pass?"PASS":"FAIL")<<"\n";o.close();
    if(!pass)std::cerr<<std::ifstream(path/"report.md").rdbuf();
    return pass?0:1;
}
