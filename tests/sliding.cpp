#include "game.hpp"
#include <iostream>
#include <iomanip>
#include <fstream>
using namespace pg;
struct SlideResult {
    double slip=0,set=0,arm=0,peak=0,load=0,scuff=0,heat=0;
    bool ok=true;
};
SlideResult slide(int test,int dir,bool passenger,Surface road,double speed){
    Setup s;s.road.layout=Fixture::Level;s.load.passenger=passenger?75:0;s.road.constant=road;
    Car c(s);c.place({},0,speed);Response r;
    SlideResult result;
    for(int j=0;j<3200;j++){
        double t=j*spec::tick;
        Driver d{(t<2.1?1.:(t<3.6?-1.:.34))*dir,t<1.?.8:t<1.25?.0:1.,t>.83&&t<1?1.:0.,test==1&&t>.6&&t<1.28?1.:0.};
        auto u=r.shape(d,1,test==0?0:Controls::NoTC|Controls::NoESC|Controls::NoABS,c.speed());
        if(test==2){u.steer=sin(t*3)*dir*.38;u.brake=t>.62&&t<.98?1.:0.;}
        c.step(u);
        auto& a=c.state;
        if(norm(a.v)>8)result.slip=max(result.slip,abs(std::atan2(a.latSpeed,max(.01,abs(c.speed())))/deg));
        for(auto& w:a.wheels){
            auto& dam=w.damage;
            result.load=max(result.load,w.load);
            result.peak=max(result.peak,dam.peak);
            result.set=max(result.set,abs(dam.tie));
            result.arm=max({result.arm,norm(dam.mount),dam.buckle,dam.arm});
            result.scuff+=w.slipPower*spec::tick;
            result.heat=max(result.heat,w.tire.band[1].skin);
            result.ok&=!w.detached&&!w.tire.leak&&!w.tire.runout&&!dam.broken&&!dam.shaft&&!dam.camber&&!dam.damper&&!dam.work;
        }
        result.ok&=a.shell.contact==0&&a.ev.cut==0&&c.healthy();
    }
    result.ok&=result.set==0&&result.arm==0;
    return result;
}
int main(int argc,char** argv){
    fs::path dir=argc>1?argv[1]:"runs/sliding";fs::create_directories(dir);
    std::ofstream out(dir/"report.md");
    std::ofstream csv(dir/"slides.csv");
    out<<"# Slides and permanent alignment\n\nThe December 13 complaint was reproducible on flat ground. In the previous solver, combined braking and steering at 90 km/h with 75 kg in each front seat shortened one tie link by 3.34 mm. The load model assigned much of the lateral footprint force directly to the steering link. It also interpreted lateral slip speed as approach into an obstacle.\n\n";
    out<<"The revised solver uses the contact patch aligning moment, trail, scrub and instantaneous steering linkage leverage under normal driving. Edge and sidewall reactions, bottoming loads and impacts with solids have separate closing velocities. Only a physical approach can drive plastic set. Front link onset is estimated at 7.65 kN after separating those paths. This threshold is adjustable and is not an OEM measurement.\n\n";
    out<<"Sideslip below is measured at the sprung mass above 8 m/s. Both directions, with and without a passenger, on dry asphalt, wet asphalt and polished concrete. The maximums in each row can occur on different laps. See the [strike tests](p04.md) for positive controls.\n\n";
    out<<"|Input|Entry km/h|Cases|Peak sideslip °|Peak tire load kN|Peak link kN|Link set mm|Any link failure|Peak tread °C|\n|---|---:|---:|---:|---:|---:|---:|---|---:|\n"<<std::fixed<<std::setprecision(3);
    csv<<"case,kmh,dir,passenger,surface,slip_deg,normal_N,link_N,set_m,mount_m,slip_J,peak_C,pass\n";
    bool pass=true;int count=0,large=0;
    for(int test=0;test<3;test++)for(double speed:{14.,25.,39.}){
        SlideResult worst;
        for(auto road:{Surface::Dry,Surface::Wet,Surface::Polish})for(int dir:{-1,1})for(bool passenger:{false,true}){
            auto a=slide(test,dir,passenger,road,speed);
            csv<<test<<","<<speed*3.6<<","<<dir<<","<<passenger<<","<<material(road).name<<","<<a.slip<<","<<a.load<<","<<a.peak<<","<<a.set<<","<<a.arm<<","<<a.scuff<<","<<a.heat<<","<<a.ok<<"\n";
            count++;large+=a.slip>25;
            worst.slip=max(worst.slip,a.slip);worst.peak=max(worst.peak,a.peak);worst.load=max(worst.load,a.load);worst.set=max(worst.set,a.set);worst.heat=max(worst.heat,a.heat);
            worst.ok&=a.ok&&a.peak>50&&a.scuff>1000;
        }
        out<<"|"<<std::array{"Brake in turn, assists on","Handbrake slide","Steering reversal"}[test]<<"|"<<speed*3.6<<"|12|"<<worst.slip<<"|"<<worst.load*.001<<"|"<<worst.peak*.001<<"|"<<1e3*worst.set<<"|"<<(worst.ok?"None":"Check")<<"|"<<worst.heat<<"|\n";
        pass&=worst.ok;
    }
    auto hard=strikeTest({});auto soft=strikeTest({1,.045,.152,13.});
    auto from=[&](auto& trial){return 1e3*trial.damaged.state.wheels[0].damage.tie;};
    pass&=large>=12&&abs(from(hard))>.5&&from(soft)==0;
    out<<"\n"<<count<<" simulations, "<<large<<" reached over 25° of sideslip at speed. The 45 mm curb at 46.8 km/h left "<<from(soft)<<" mm set. The 97 mm curb at 60 km/h left "<<from(hard)<<" mm.\n\n"<<(pass?"PASS":"FAIL")<<"\n";
    return pass&&out.good()&&csv.good()?0:1;
}
