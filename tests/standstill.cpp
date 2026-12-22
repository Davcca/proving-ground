#include "model.hpp"
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
using namespace pg;
namespace fs=std::filesystem;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
struct Stop {
    double threshold=0,furthest=0,rebound=0,back=0,late=0,spin=0,shear=0,rest=0,returned=0;
};
Stop run(Car& car,Surface material,double speed,bool absOn,double dt,std::ostream* trace=nullptr){
    car.spec.road.layout=Fixture::Level;car.spec.road.constant=material;
    car.place({},0.,speed);
    auto& a=car.state;
    double start=a.body.p.x;
    int direction=sign(speed);
    Controls u{0,0,1,0,direction,Controls::Raw};
    if(!absOn)u.flags|=Controls::NoABS;
    Stop result;
    while(a.clock<16.){
        car.step(u,dt);
        require(car.healthy(),"invalid car in braking manoeuvre");
        double v=direction*car.speed();
        double x=direction*(a.body.p.x-start);
        result.furthest=max(result.furthest,x);
        result.rebound=max(result.rebound,result.furthest-x);
        result.back=max(result.back,-v);
        if(!result.threshold&&v<.085)result.threshold=a.clock;
        double since=result.threshold?a.clock-result.threshold:-1.;
        double shear=0.,power=0.,belt=0.;
        for(auto& wheel:a.wheels){
            double tread=wheel.omega*wheel.re;
            belt=max(belt,abs(tread));
            power+=wheel.fx*(wheel.surfaceSpeed-tread);
            for(auto& band:wheel.tire.band){
                shear=max(shear,abs(band.sx));
                require(norm2(V{band.fx,band.fy})<=sq(band.load*band.mu)+1.e-6,"friction limit exceeded");
            }
        }
        if(v<.5)result.returned+=max(0.,power)*dt;
        if(v<.15)result.shear=max(result.shear,shear);
        if(since>.30){
            result.late=max(result.late,abs(v));result.spin=max(result.spin,belt);
        }
        if(since>.85)result.rest=max(result.rest,abs(v));
        if(trace)*trace<<a.clock<<','<<v<<','<<x<<','<<car.frame().p.x<<','<<belt<<','<<shear
                      <<','<<asin(a.body.r.a.z)/deg<<','<<a.ev.antilock<<','<<power<<'\n';
        if(since>=1.2)break;
    }
    require(result.threshold>0&&a.clock-result.threshold>=1.,"failed to come to rest");
    return result;
}
}
int main(int argc,char** argv){
    fs::path dir=argc>1?argv[1]:"runs/stop";fs::create_directories(dir);
    std::ofstream out(dir/"report.md"),csv(dir/"stops.csv"),example(dir/"wet.csv");
    csv<<"surface,start_m_s,abs,slow_s,peak_x_m,return_mm,back_m_s,late_m_s,spin_m_s,shear_mm,rest_m_s,returned_J\n";
    example<<"s,m_s,distance_m,body_origin_x_m,peak_belt_m_s,peak_tread_shear_m,pitch_deg,abs,net_patch_power_W\n";
    out<<"# Braking through zero speed\n\n"
       <<"Full pedal on level ground with default load and tires. Each run continues for 1.2 s after "
       <<"the first crossing of 0.085 m/s. The return distance includes the pitch of the sprung body. "
       <<"Late speed starts 300 ms after the crossing. Tread shear is measured below 0.15 m/s.\n\n"
       <<"|Surface|Start km/h|ABS|Distance m|Return mm|Backward m/s|Late m/s|Shear mm|\n"
       <<"|---|---:|---|---:|---:|---:|---:|---:|\n"<<std::fixed<<std::setprecision(3);
    try{
        auto car=std::make_unique<Car>();int count=0;
        Stop worst{};
        for(auto mat:{Surface::Wet,Surface::Dry,Surface::Ice,Surface::Gravel,Surface::Concrete})
        for(double speed:{20.,4.,.7,-6.})for(bool absOn:{true,false}){
            if(mat==Surface::Ice&&speed>8.)continue;
            auto a=run(*car,mat,speed,absOn,spec::tick,mat==Surface::Wet&&speed==20.&&absOn?&example:nullptr);
            ++count;
            csv<<material(mat).name<<','<<speed<<','<<absOn<<','<<a.threshold<<','<<a.furthest<<','<<a.rebound*1000
               <<','<<a.back<<','<<a.late<<','<<a.spin<<','<<a.shear*1000<<','<<a.rest<<','<<a.returned<<'\n';
            if(speed==20.||(mat==Surface::Ice&&speed==4.))
                out<<"|"<<material(mat).name<<"|"<<3.6*speed<<"|"<<(absOn?"On":"Off")<<"|"<<a.furthest
                   <<"|"<<1000*a.rebound<<"|"<<a.back<<"|"<<a.late<<"|"<<1000*a.shear<<"|\n";
            worst.rebound=max(worst.rebound,a.rebound);worst.rest=max(worst.rest,a.rest);
            worst.returned=max(worst.returned,a.returned);
            require(a.rebound<.05&&a.back<.24&&a.shear<.016,"excess elastic recoil");
            require(a.late<.08&&a.rest<.025&&a.spin<.04,"sustained motion after stop");
            require(a.returned<40.,"excess work on vehicle and wheels after reaching walking speed");
        }
        out<<"\nOver "<<count<<" stops including reverse and parking speeds, maximum body return was "
           <<1000.*worst.rebound<<" mm. Peak speed after 850 ms was "<<worst.rest<<" m/s. "
           <<"Integrating positive net longitudinal patch power below 0.5 m/s gave at most "
           <<worst.returned<<" J returned to the body and wheels.\n\n";
        double distance=0,rebound=0;
        for(auto mat:{Surface::Dry,Surface::Wet,Surface::Ice})for(double speed:{4.,-4.}){
            auto coarse=run(*car,mat,speed,true,spec::tick);
            auto fine=run(*car,mat,speed,true,.00025);
            distance=max(distance,abs(coarse.furthest-fine.furthest));
            rebound=max(rebound,abs(coarse.rebound-fine.rebound));
        }
        out<<"Changing the outer step from 2 ms to 0.25 ms for six stops from ±4 m/s changed "
           <<"stopping distance by at most "<<distance*1000<<" mm and return by "<<rebound*1000<<" mm.\n\n";
        require(rebound<.008&&distance<.09,"stop did not converge");
        out<<"PASS\n";std::cout<<"standing tests passed\n";
    }catch(const std::exception& e){out<<"\nFAIL  "<<e.what()<<"\n";std::cerr<<e.what()<<"\n";return 1;}
}
