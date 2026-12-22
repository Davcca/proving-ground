#include "game.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
using namespace pg;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
bool close(double a,double b){return abs(a-b)<1.e-10;}
}
int main(int argc,char** argv){
    const fs::path dir=argc>1?argv[1]:"runs/steering";
    fs::create_directories(dir);
    try{
        std::ofstream csv(dir/"lock.csv");
        csv<<"mode,dir,kmh,first_command,first_lock_ms,lock_fraction,inside_deg,outside_deg,counterlock_ms,kick_Nm\n";
        Response response;
        auto raw=Controls::Raw;
        auto preset=std::make_unique<Game>();
        require(preset->flags&raw,"new game must default to direct control");
        for(double speed:{-17.,0.,25.,50.})for(bool wheel:{false,true})for(double angle:{-1.,-.505,-.005,0.,.042,.7,1.}){
            Driver d{angle,.01,.37,0.,true,wheel};
            auto c=response.shape(d,1,wheel?0u:uint32_t(raw),speed);
            require(c.steer==angle&&c.power==d.power&&c.brake==d.brake,"changed an analog input");
        }
        response.axisMin=-.95;response.axisCenter=.05;response.axisMax=.85;
        response.triggerFloor=.02;response.triggerMax=.88;response.brakeMax=.94;
        Driver mixed{.45,.45,.48,0.,true};
        auto v=response.shape(mixed,1,raw,35.);
        require(close(v.steer,.5)&&close(v.power,.5)&&close(v.brake,.5),"rescale axes independently");
        mixed.steer=-.95;
        require(close(response.shape(mixed,1,raw,18.).steer,-1.),"left stop on calibrated input");
        mixed.steer=.85;
        require(close(response.shape(mixed,1,raw,18.).steer,1.),"right stop on calibrated input");
        mixed.keysSteer=true;mixed.steer=0.;
        v=response.shape(mixed,1,raw,40.);
        require(!v.steer&&close(v.power,.5)&&close(v.brake,.5),"keys cannot offset steering or change pedal calibration");
        int worst=0,returning=0,cases=0;
        double minimum=1.,maxTorque=0;
        for(bool shaped:{false,true})for(int sign:{-1,1})for(double speed:{0,25,50,90,120,165}){
            Car c;c.spec.road.layout=Fixture::Level;c.place({},0,speed/3.6);
            const auto& a=c.state;
            Response r;r.speedSteer=shaped;
            Driver d{double(sign),1.,0.,0.,true};
            double stop=1.,first=0.,inside=0.,outside=0.,peak=0.;
            int start=0,flip=0;
            for(int n=0;n<1000;n++){
                if(n==500)d.steer=-sign;
                auto u=r.shape(d,1,shaped?0u:uint32_t(raw),c.speed());
                c.step(u);
                if(!n)first=a.inputs.steer;
                if(!shaped)require(a.inputs.steer==d.steer&&a.inputs.power==1.,"command lag at speed or full power");
                double ratio=a.rack.travel*d.steer/spec::rackLimit;
                require(abs(ratio)<=1.00000001,"rack beyond limit");
                if(n<500&&ratio>=.999999&&!start)start=2*(n+1);
                if(n>=500&&ratio>=.999999&&!flip)flip=2*(n-499);
                if((n>=235&&n<500)||n>=940)stop=min(stop,ratio);
                if(n==499){
                    inside=sign*a.wheels[sign<0].angle/deg;
                    outside=sign*a.wheels[sign>0].angle/deg;
                }
                peak=max(peak,abs(a.rack.kick));
            }
            csv<<(shaped?"shaped":"direct")<<","<<sign<<","<<speed<<","<<first<<","<<start<<","<<stop
               <<","<<inside<<","<<outside<<","<<flip<<","<<peak<<"\n";
            require(start&&start<=(shaped?470:390)&&flip&&flip<=(shaped?880:725),"lock delay");
            require(stop>.999999,"lost rack travel at speed or on countersteer");
            require(inside>38.&&inside<43.&&outside>28.&&outside<33.,"front wheel angle");
            require(a.wheels[0].damage.tie==0.&&a.wheels[1].damage.tie==0.&&c.healthy(),"steering damaged on level road");
            maxTorque=max(maxTorque,peak);
            if(!shaped){worst=max(worst,start);returning=max(returning,flip);}
            minimum=min(minimum,stop);cases++;
        }
        require(maxTorque>.3,"lost steering feedback");
        std::ofstream out(dir/"report.md");
        out<<"# Steering\n\n"<<cases<<" full-power runs, both directions, 0 to 165 km/h. The minimum held travel was "
           <<std::fixed<<std::setprecision(3)<<100*minimum<<"%. Direct mode reached full lock from center within "
           <<worst<<" ms, and the opposite stop within "<<returning<<" ms. Both triggers and intermediate steering inputs were also checked on the first tick.\n\nPASS\n";
        std::cout<<cases<<" cases, "<<worst<<" ms / "<<returning<<" ms, held "<<100*minimum<<"%\n";
    }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
