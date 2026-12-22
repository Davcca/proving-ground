#include "dyno.hpp"
#include "haptics.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>

using namespace pg;
namespace d=pg::dyno;
namespace fs=std::filesystem;
static void check(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}

struct Trial {
    double dc=0.,shaft=0.,wheel=0.,energy=0.,hundred=0.,velocity=0.,regen=0.,heating=0.,score=0.,pull=0.,stroke=0.,peak=0.;
    std::array<double,2> motors{};
    std::array<double,touch::Count> signals{};
    int samples=0;
};
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"runs/dyno";
        fs::create_directories(dir);
        std::ofstream out(dir/"report.md");
        out<<std::fixed<<std::setprecision(3);
        out<<"# Four linked belts\n\nA separate car on four tension-only ties. Except where noted, 1,900 kg total equivalent inertia, "
             "80% charge, battery at 25 °C and both motors. Test speeds are surface speeds. Each peak is the highest complete "
             "100 ms average of its own channel. The three peaks can occur at different speeds.\n\n"
             "| Sweep | 0–100 s | Peak km/h | Pack kW | Shaft kW | Belts kW | Pull kN | Net Wh | Recovered Wh | Slip heat kJ | Tie peak kN |\n"
             "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n";
        auto car=std::make_unique<Car>();auto& c=*car;
        auto& a=c.state;
        d::Run r;
        double gap=0.,diff=0.,dx=0.,peak=0.,err=0.;
        int count=0;
        auto test=[&](d::Setup s,std::string name,int driver=0){
            r.reset(c,{},s);
            Trial result;double integral=0.,pull=0.,energy=0.;
            touch::Pickup pickup;pickup.sample(c);
            check(!r.ticks()&&r.stats.first100==-1&&r.stats.limitAt==-1&&!a.drums.used&&r.stage==d::Stage::Ready,"Stand not reset");
            double power=1.,brake=0.;
            for(int i=0;i<d::Run::limit+2;i++){
                if(s.mode==d::Mode::Hold&&i%50==0&&driver){
                    double error=r.targetAt(r.holdAt())-r.rig.speed*3.6;
                    power=sat(.185+r.gradeAt(r.holdAt())*.012+.10*error);
                    brake=sat(-.04*error-.21);
                }
                if(!r.step(c,power,brake))break;
                auto& q=r.samples.back();auto& w=r.rig;
                ++count;
                check(a.drums.valid(c.spec.road,a.clock)&&r.stage!=d::Stage::Stopped,"Shaft or restraint failure");
                check(q.kmh<=(s.mode==d::Mode::Hold?265.:s.speed+.001)&&q.kmh>-3.,"Passive speed limit");
                check(w.absorbed>=0.&&w.resistance>=0.&&q.load>=-1.e-7,"Stand injected power");
                check(q.stored>=0.&&s.mass>=4*rollers::heavy&&abs(q.clock-r.ticks()*spec::tick)<1.e-6,"Clock or inertia");
                for(int j=0;j<4;j++){
                    auto& side=a.drums.rotors[j];
                    check(abs(side.speed+w.speed)<1.e-6&&abs(side.travel+w.travel)<1.e-6,"Broken coupling");
                    check(w.ties[j].tension>=0.&&w.ties[j].rest>0.&&w.ties[j].tension<60000.,"Tie limits");
                }
                double t=norm(c.frame().p-V{rollerStart,builder::center,0.});
                result.stroke=max(result.stroke,abs(c.frame().p.x-rollerStart));result.peak=max(result.peak,q.restraint);
                check(t<.5&&result.stroke<.18,"Car departed the stand");
                pickup.sample(c);auto signal=pickup.take();
                for(auto& wheel:signal.tires)for(int j=0;j<touch::Count;++j)
                    result.signals[j]=max(result.signals[j],double(wheel.level[j]));
                for(int j=0;j<2;j++){
                    result.motors[j]=max(result.motors[j],q.motor[j]);
                    check(abs(q.motor[j]-.001*q.torque[j]*q.rpm[j]/spec::rpm)<1.e-6,"Motor power disagrees with shaft speed and torque");
                }
                gap=max(gap,abs(w.energy-w.kinetic()-w.absorbed-w.resistance));
                integral+=spec::tick*q.contact*1000.;energy+=spec::tick*q.load*1000.;
                pull+=spec::tick*q.pull;
                diff=max({diff,abs(integral-w.energy),abs(energy-w.absorbed-w.resistance),abs(pull-w.impulse)});
                if(r.ticks()>=d::Run::window&&i%59==0){
                    double mean=0.;
                    for(int j=0;j<d::Run::window;++j)mean+=r.samples[i-j].contact/d::Run::window;
                    err=max(err,abs(mean-q.contactMean));
                }
            }
            check(r.stage==d::Stage::Finish&&c.damage()==0.,"Incomplete or damaged car");
            auto& m=r.stats;auto& history=r.samples;
            check(abs(m.net*1000.-(a.ev.usedJ-a.ev.recoveredJ-a.ev.heatJ))<1.e-4,"Battery history drift");
            check(abs(m.shaft*1000.-r.rig.shaftJ)<1.e-4&&abs(m.tireHeat*1000.-r.rig.slipJ)<1.e-4,"Shaft or slip integration drift");
            auto& peakSample=history.at(m.topWheel);
            check(m.topWheel>=d::Run::window-1&&m.topShaft>=d::Run::window-1&&m.topPack>=d::Run::window-1,"Partial rolling average");
            for(int i=d::Run::window-1;i<r.ticks();++i){
                auto& q=history[i];
                check(q.contactMean<=peakSample.contactMean&&q.packMean<=history[m.topPack].packMean&&
                    q.shaftMean<=history[m.topShaft].shaftMean&&q.forceMean<=history[m.topForce].forceMean,"Missed a higher peak");
            }
            for(int j=1;j<=r.crossed();++j){
                int first=r.crossing[j];
                check(first>0&&history[first-1].kmh<j-1.e-6&&history[first].kmh>=j-1.e-6,"First speed crossing");
            }
            if(m.first100>=0)check(m.first100==r.crossing[100]+1&&m.first100>1&&history[m.first100-1].kmh>=100.-1.e-6&&history[m.first100-2].kmh<100.,"First crossing");
            result.samples=r.ticks();
            result.velocity=m.peakSpeed;result.hundred=m.first100*spec::tick;result.score=r.score();
            result.dc=history[m.topPack].packMean;result.shaft=history[m.topShaft].shaftMean;result.wheel=peakSample.contactMean;
            result.pull=history[m.topForce].forceMean*.001;
            result.energy=m.net/3.6;result.regen=m.returned/3.6;result.heating=m.tireHeat;
            dx=max(dx,result.stroke);peak=max(peak,result.peak);
            if(s.mode==d::Mode::Sweep){
                out<<"| "<<name<<" | ";if(m.first100>0)out<<result.hundred;else out<<"—";
                out<<" | "<<m.peakSpeed<<" | "<<result.dc<<" | "<<result.shaft<<" | "<<result.wheel<<" | "<<result.pull<<" | "
                   <<result.energy<<" | "<<result.regen<<" | "<<result.heating<<" | "<<result.peak*.001<<" |\n"<<std::flush;
                if(r.settled<100)std::cerr<<name<<"  "<<r.ticks()*.002<<"  "<<r.rig.speed<<"  "<<a.pathSpeed<<"  "<<r.settled<<"\n";
                check(r.settled>=100&&abs(r.rig.speed)<.025,"Stand did not settle");
            }
            return result;
        };
        auto stock=test({},"Stock");
        check(stock.hundred>3.9&&stock.hundred<4.2&&stock.dc>stock.shaft&&stock.shaft>stock.wheel&&stock.wheel>290.,"Baseline power");
        check(stock.signals[touch::Valve]>.1&&stock.signals[touch::ShaftHz]>100.&&stock.signals[touch::Regen]>.05,"No ABS, motor or regeneration signal");
        auto data=dir/"sample.csv";
        std::error_code e;fs::remove(data,e);
        check(r.csv(data)&&!r.csv(data),"Export did not protect an existing file");
        std::ifstream in(data);std::string line;int rows=0;
        while(std::getline(in,line)){
            check(std::count(line.begin(),line.end(),',')==43,"Missing telemetry channel");
            ++rows;
        }
        check(rows==stock.samples+1,"Truncated telemetry");
        auto exact=r.samples;
        auto hash=c.hash();
        d::Setup s;
        s.motors=Motors::Front;auto f=test(s,"Front only");
        s.motors=Motors::Rear;auto b=test(s,"Rear only");
        check(f.motors[1]==0.&&b.motors[0]==0.&&f.hundred>b.hundred&&b.hundred>stock.hundred,"Inactive motor produces power");
        s={};s.mass=608;auto light=test(s,"Bare drums");
        s.mass=5000;auto heavy=test(s,"5,000 kg");
        check(light.hundred<stock.hundred&&heavy.hundred>stock.hundred&&r.stats.limitAt<0,"Inertia did not change the sweep");
        s={};s.grade=20;auto uphill=test(s,"20% grade");
        check(uphill.hundred>stock.hundred&&uphill.energy>stock.energy,"Road load missing");
        s={};s.charge=5;auto low=test(s,"5% battery");
        s.charge=100;auto full=test(s,"100% battery");
        check(full.hundred<stock.hundred&&low.hundred>7.&&full.regen<stock.regen,"No battery effect");
        s={};s.pack=-20;auto cold=test(s,"−20 °C battery");
        check(cold.dc<stock.dc*.6,"Cold limit missing");
        s={};s.regen=false;s.abs=false;s.traction=false;
        auto slide=test(s,"Free coast, ABS and TC off");
        check(slide.signals[touch::Valve]==0.&&slide.heating>stock.heating,"Slip and brake signals");
        s={};s.speed=40;test(s,"40 km/h limit");
        s.speed=200;test(s,"200 km/h limit");
        s={};s.mode=d::Mode::Manual;s.speed=100;
        auto manual=test(s,"");
        check(manual.samples==d::Run::limit&&manual.velocity<=100.001&&r.rig.absorbed>2.e7,"120 s limit or loading");
        s={};s.mode=d::Mode::Hold;
        auto missed=test(s,"");auto held=test(s,"",1);
        check(missed.score<5.&&held.score>85.&&r.stats.inBand+r.stats.miss==d::Run::holdTicks,"Pedal challenge");
        test({},"Stock repeat");
        check(exact==r.samples&&hash==c.hash(),"Reset did not repeat the trace");
        check(gap<.0001&&diff<.0001&&err<.0001,"Energy budget");
        out<<"\n## Manual tests\n\nHolding full power with the load brake set to 100 km/h ran for "<<manual.samples*spec::tick
           <<" s. In Hold the line a driver adjusting once per 100 ms spent "<<held.score<<"% of the 20 seconds within 2 km/h, versus "
           <<missed.score<<"% at constant full power.\n\nAcross "<<count<<" samples, peak tension was "<<peak*.001
           <<" kN. The greatest longitudinal excursion was "<<dx*1000.<<" mm. The largest difference between belt work and the sum of "
             "kinetic energy, load brake and passive losses was "<<std::scientific<<gap
           <<" J. The repeats agreed at every time step, including the final car hash.\n";
        std::cout<<count<<" samples, "<<gap<<" J, "<<diff<<" integral, "<<err<<" average\n";
    }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    return 0;
}
