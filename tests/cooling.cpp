#include "launch.hpp"
#include "game.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
using namespace pg;
namespace {
bool rigid(){
    auto& d=frameDef();
    Cooler core;
    Cooler::Grid p;
    for(int q=0;q<200;q++){
        Pose r{{81.2,71.8,1.337},rx(.041*q)*rz(.421*q)*ry(.017*q)};
        for(int i=0;i<int(p.size());++i){
            auto& g=d.patch[d.cooling+i];
            if(g.zone!=Zone::Cooling)return false;
            p[i]=r*g.at;
        }
        core.inspect(p);
    }
    return core.damage()==0.&&core.bow<1.e-10&&core.strain<1.e-10&&core.rack<1.e-10&&core.valid();
}
// Test the heat ledger with the electrical machine stationary, no load
// except auxiliaries, and a hot loop losing liquid. The six drive-unit
// stores, pack, remaining coolant and outflow are included.
double heat(const Car& car){
    const auto& a=car.state;
    auto& core=a.shell.cooler;auto& ev=a.ev;
    double air=car.spec.road.air;
    double e=(ev.coolant-air)*core.capacity()+(ev.pack-air)*431000.+core.lostHeat;
    for(int j:{0,1}){
        auto& m=ev.motor[j];
        e+=(m.temp-air)*(j?49200:41700)+(m.inverter-air)*8900+(m.oil-air)*16800;
    }
    return e;
}
bool recovery(Cooler jammed,double& error){
    auto vehicle=std::make_unique<Car>();auto& c=*vehicle;
    c.station(Location::Pits);
    auto& a=c.state;
    a.ev.coolant=51.;a.ev.pack=42.;a.inputs.steer=1.;
    auto& core=a.shell.cooler;
    core=jammed;
    double before=heat(c),out=0.;
    double drainTime=2*Cooler::volume/(.62*core.hole*sqrt(2*(39000./Cooler::density+gravity*.31)));
    double expected=sq(max(0.,sqrt(core.fill)-40/drainTime));
    const double h=spec::tick;
    for(int n=0;n<20000;n++){
        transmit(c,h);
        out+=a.ev.cooling*h;
        if(n<1000)rackStep(c,h);
        double loss=heat(c)-before+out-a.ev.heatJ;
        error=max(error,abs(loss));
        if(!core.valid())return false;
    }
    if(abs(core.fill-expected)>1.e-9||error>1.e-4||a.rack.travel<.999*spec::rackLimit)return false;
    core.drain(drainTime,51.,20.,true);
    if(core.fill||core.flow)return false;
    core.fill=std::numeric_limits<double>::quiet_NaN();
    if(c.healthy())return false;
    c.renew(true);
    a.wheels[0].damage.arm=.7;
    rackStep(c,h);
    return c.healthy()&&core==Cooler{}&&a.rack.travel<.72*spec::rackLimit;
}
struct Case {ImpactCase kind;double speed,aim;bool jam,leak;};
}
int main(int argc,char** argv){
    fs::path dir=argc>1?argv[1]:"runs/cooling";fs::create_directories(dir);
    std::ofstream out(dir/"report.md");
    out<<"# Heat exchanger\n\n";
    bool pass=rigid();
    using K=ImpactCase;
    Case cases[]={{K::Side,32,0,false,false},{K::Rear,72,0,false,false},{K::HeadOn,12,0,false,false},
        {K::HeadOn,25,0,false,false},{K::HeadOn,30,0,true,true},{K::HeadOn,50,0,true,true},
        {K::HeadOn,80,.8,false,false},{K::Wall,20,0,false,false},{K::Wall,50,0,true,true},{K::MPDB,50,0,true,true}};
    out<<"| Test | km/h | Aim m | Tube strain % | Bow mm | Fan | Blocked % | Opening mm² | Liquid loss mL/s | First leak ms |\n"
        "|---|---:|---:|---:|---:|---|---:|---:|---:|---:|\n"<<std::fixed<<std::setprecision(2);
    Cooler broken;
    auto vehicle=std::make_unique<Car>();
    auto& c=*vehicle;auto& core=c.state.shell.cooler;
    for(auto test:cases){
        Launch task{test.kind,test.speed,test.aim};task.position(c);
        double at=0,first=0;
        auto initial=std::make_unique<State>();
        for(int n=0;n<256;n++){
            if(n==46)*initial=c.state;
            auto last=core;
            c.step(Launch::neutral);
            if(!first&&c.state.shell.contact)first=c.state.clock;
            if(core.hole>0&&!at)at=c.state.clock;
            pass&=core.valid()&&core.fill<=last.fill&&core.hole>=last.hole&&core.blockage>=last.blockage;
        }
        out<<"| "<<task.title()<<" | "<<test.speed<<" | "<<test.aim<<" | "<<core.strain*100.<<" | "<<core.bow*1000
            <<" | "<<(core.jammed?"Seized":"Free")<<" | "<<core.blockage*100<<" | "<<core.hole*1.e6<<" | "
            <<core.flow*1.e6<<" | ";
        if(at)out<<(at-first)*1000.;else out<<"—";
        out<<" |\n";
        pass&=c.healthy()&&bool(core.jammed)==test.jam&&(core.hole>0)==test.leak&&first>0;
        if(test.kind==K::HeadOn&&test.speed==50){
            broken=core;
            auto hash=c.hash();
            c.state=*initial;
            for(int n=46;n<256;n++)c.step(Launch::neutral);
            pass&=c.hash()==hash&&core==broken;
        }
    }
    auto coarse=broken,fine=broken;
    coarse.drain(60,55,20,false);
    for(int k=0;k<30000;k++)fine.drain(spec::tick,55,20,false);
    pass&=abs(fine.fill-coarse.fill)<1.e-9&&abs(fine.lostHeat-coarse.lostHeat)<1.e-5;
    double error=0;
    pass&=recovery(broken,error);
    out<<"\nThe heat ledger includes remaining coolant, lost fluid, pack, machines, oil, inverters, "
        "ohmic losses and air exchange. Maximum absolute error in 40 seconds was "<<std::scientific<<error<<" J. "
        "Additional checks cover a rigid translation and rotation, an off-centre miss, a 60-second tow step, "
        "rewind, invalid fill, repair and rack travel with intact and bent links.\n\n"
        "The hole and fan thresholds are estimated. The effective head and opening describe a simplified common loop.\n\n"
        <<(pass?"PASS":"FAIL")<<"\n";
    out.close();std::cout<<std::ifstream(dir/"report.md").rdbuf();return !pass;
}
