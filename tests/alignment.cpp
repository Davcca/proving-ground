#include "game.hpp"
#include <iostream>
#include <fstream>
#include <iomanip>
using namespace pg;
int main(int argc,char** argv){
    fs::path dir=argc>1?argv[1]:"runs/alignment";fs::create_directories(dir);
    std::ofstream out(dir/"report.md");
    out<<std::fixed<<std::setprecision(4);
    out<<"# Alignment and tracking\n\n";
    out<<"The 2024+ [service alignment specification](https://service.tesla.com/docs/Model3/ServiceManual/2024/en-us/GUID-0E6A27EF-310C-4287-809B-CAD939F95581.html) supplies the angular bands listed in the [plan](../MASTER.md#reference-car). Nominally unloaded and a modeled 75 kg in each front seat are the calibration cases. The exact ballast placement is an assumption. Toe-in is positive per wheel. Height change is relative to the model's unloaded body datum.\n\n";
    out<<"|Payload|Corner|Spring travel mm|Height change mm|Camber °|Toe °|\n|---|---|---:|---:|---:|---:|\n";
    bool pass=true;
    for(int k=0;k<4;k++){
        Setup s;s.road.layout=Fixture::Level;s.load.driver=k==0?0:75;s.load.passenger=k>1?75:0;if(k==3)s.load.ballast=100;
        Car c(s);for(int i=0;i<1500;i++)c.step({});
        int i=0;
        for(auto& w:c.state.wheels){
            double toe=-side(i)*w.angle/deg,cam=w.camber/deg;
            double offset=(c.frame()*hub0(i)).z-hub0(i).z;
            out<<"|"<<std::array{"Unloaded","Driver","Two seats","Two seats + 100 kg"}[k]<<"|"<<wheelName(i)<<"|"<<w.q*1e3<<"|"<<offset*1e3<<"|"<<cam<<"|"<<toe<<"|\n";
            if(k==0||k==2){
                double targetCam=front(i)?(k?-.50:-.30):(k?-1.:-.90);
                double targetToe=front(i)?(k?-.05:.06):(k?.20:.18);
                pass&=abs(cam-targetCam)<=(front(i)?.45:1.)&&abs(toe-targetToe)<=(k?.15:.05);
            }
            i++;
        }
    }
    out<<"\n"<<(pass?"PASS":"FAIL")<<" within the unloaded and two-seat camber and toe bands. The cargo case is a sensitivity probe. Positive bump travel with high cargo loads can produce rear toe-out.\n\n";
    out<<"## Open-loop straight drive\n\nNo steering correction. Distance measured at the rear axle. The original model with 357 and 372 mm tie spans drifted 9.49 m during a 401 m straight launch and left the sprint lane. Swapping the driver to the passenger seat reversed it. The first pivot-height candidate gave less drift but −0.068° rear toe with both seats occupied, outside the +0.20° ± 0.15° band. The retained spans of 432 and 230 mm are effective kinematic parameters. Rack travel was adjusted from 77.35 to 78.95 mm to restore the curb circle. These quantities have no direct measurements.\n\n";
    out<<"|Case|100 m|200 m|300 m|400 m|Speed km/h|\n|---|---:|---:|---:|---:|---:|\n";
    std::ofstream trace(dir/"tracking.csv");
    trace<<"trial,t_s,distance_m,offset_m,kmh,yaw_deg,front_mean_deg,rear_mean_deg,rack_m\n";
    double signs=0;
    for(int mode=0;mode<6;mode++){
        Setup s;s.road.layout=Fixture::Level;
        double v=mode==1?40:mode==2?19:0;
        if(mode==3||mode==4)s.load.driver=0;
        if(mode==4||mode==5)s.load.passenger=75;
        Car c(s);c.place({},0,v);Response r;
        out<<"|"<<std::array{"Full power","Neutral coast","Light pedal","Empty","Passenger only","Two seats"}[mode];
        int j=0;
        for(int i=1;i<=20000&&j<4;i++){
            Driver d{0,mode==1?0.:mode==2?.117:1.};
            c.step(r.shape(d,mode==1?0:1,0,c.speed()));
            auto& w=c.state.wheels;auto a=c.frame();
            if(i%20==0)trace<<mode<<","<<c.state.clock<<","<<a.p.x<<","<<a.p.y<<","<<c.speed()*3.6<<","<<angle(a.r.a)/deg<<","<<(w[0].angle+w[1].angle)*.5/deg<<","<<(w[2].angle+w[3].angle)*.5/deg<<","<<c.state.rack.travel<<"\n";
            if(a.p.x>=(j+1)*100){
                if(abs(a.p.y)>1.5)pass=false;
                if((mode==3||mode==5)&&abs(a.p.y)>.0001)pass=false;
                j++;out<<"|"<<a.p.y;
            }
        }
        pass&=j==4;
        if(mode==0||mode==4)signs+=c.frame().p.y;
        out<<"|"<<c.speed()*3.6<<"|\n";
    }
    pass&=abs(signs)<.002;
    out<<"\n"<<(pass?"PASS":"FAIL")<<" within 1.5 m at each marker, centered under symmetric load, mirrored to 2 mm with the seat swapped. These are engineering checks on dry flat ground.\n";
    return (out.good()&&pass)?0:1;
}
