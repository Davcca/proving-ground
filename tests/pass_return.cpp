#include "pass_driver.hpp"
#include "weather.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>

using namespace pg;
using namespace pg::alpine;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}

// The public road widens at the summit. Follow a physical teardrop
// through the turning circle, using only the ordinary steering and
// pedal inputs. The arc starts 14 m short of the end of the survey.
struct Turn {
    static constexpr double radius=8.5,base=-14.;
    double s=0.;
    std::vector<V> line;
    Turn(){
        for(double x=-112.;x<base;x+=.2)
            line.push_back({x,-radius*smooth(-72.,-21.,x)});
        for(int k=0;k<144;++k){
            double t=k*pi/144.;
            line.push_back({base+radius*sin(t),-radius*cos(t)});
        }
        for(double x=base;x>=-121.;x-=.2)
            line.push_back({x,radius*smooth(-72.,-21.,x)});
    }
    Driver drive(const Car& car,double corner){
        auto f=car.frame();
        auto p=f.p.flat()-upper;
        int i=int(s);
        while(i+1<int(line.size())&&norm2(line[i+1]-p)<=norm2(line[i]-p))++i;
        s=i;
        auto aim=line[min(i+24,int(line.size())-1)]-p;
        double v=car.speed();
        double curve=2.*dot(aim,f.r.b)/max(10.,norm2(aim));
        double turn=std::atan((spec::base+.0033*v*v)*curve)/.54;
        // Leave margin for steering slew at the entry to the arc.
        double diff=corner-v;
        return {clamp(turn,-1.,1.),sat(.12+.18*diff),sat(-.14*diff-.1),0.,true};
    }
};
}
int main(int argc,char** argv){
    try{
        require(argc>=2,"pass-return directory [weather]");
        fs::path dir=argv[1];
        fs::create_directories(dir);
        auto sky=argc>2?Weather(std::stoi(argv[2])):Weather::Clear;
        require(sky<Weather::Frost,"Use dry, rain, downpour or snow");
        auto owner=std::make_unique<Game>(dir);Game& g=*owner;
        auto& car=g.car;
        auto& road=pass();
        g.setup.initialSOC=.65;
        g.setup.road.weather=sky;
        g.restart(Mode::Free,Location::NorthPass);
        auto pace=test::roadPace(sky);
        int phase=0,clocks=0;
        bool live=false,sawTurn=false;
        double metres=0.,hot=0.,maxGap=0.,previousWear=0.,previousSOC=.65;
        double corner=sqrt(7.5*pace.lateral*.76);
        Turn turn;
        std::ofstream log(dir/"round.csv");
        log<<"seconds,phase,s,dx,dy,mps,gap,steer,power,brake,disc_c,soc,wear,status,sector\n";
        std::array<double,2> time{},energy{},heat{},endSOC{};
        for(int k=0;k<750000;++k){
            auto f=car.frame();
            auto fix=road.locate(f.p);
            auto remain=road.length()-fix.s;
            auto p=f.p.flat()-upper;
            if(phase==0&&remain<100.)phase=1;
            if(phase==1&&f.r.a.x<-.92&&remain>85.)phase=2;
            auto approach=pace;
            if(phase==0)approach.limit=min(pace.limit,sqrt(sq(corner)+max(0.,remain-91.)*2.*pace.braking*1.22));
            auto input=phase==1?turn.drive(car,corner):test::controls(car,phase!=0,approach);
            auto& race=g.summit;
            auto& a=car.state;
            if(k%250==0){
                log<<k*spec::tick<<','<<phase<<','<<fix.s<<','<<p.x<<','<<p.y<<','<<car.speed()<<','<<fix.gap<<','
                   <<input.steer<<','<<input.power<<','<<input.brake<<','<<hot<<','<<a.ev.soc<<','<<previousWear<<','
                   <<int(race.result)<<','<<race.cleared<<'\n';
                if(k%50000==0||(phase==1&&k%1000==0))
                    std::cerr<<k*spec::tick<<" s | "<<phase<<" | "<<fix.s<<" | "<<p.x<<" "<<p.y<<" | "<<car.speed()<<" m/s\n";
            }
            require(fix.gap<road.halfWidth(fix.s),"Ran wide on the return");
            if(phase==1){
                maxGap=max(maxGap,fix.gap);
                if(f.r.a.y>.98)sawTurn=true;
            }
            g.tick(input);
            require(car.healthy()&&car.damage()<.001,"Damage on the return");
            double wear=0.;
            for(auto& wheel:a.wheels){
                wear+=wheel.tire.totalWear;
                hot=max(hot,wheel.brake.rotor);
            }
            require(wear>=previousWear&&abs(a.ev.soc-previousSOC)<.0001,"Lost thermal or tire state");
            previousWear=wear;previousSOC=a.ev.soc;
            metres+=norm(a.v)*spec::tick;
            if(!live&&race.running()){
                require(race.down==(clocks==1)&&race.cleared==0&&race.seconds<=spec::tick,"Unexpected start");
                live=true;
            }
            if(live&&!race.running()){
                require(race.finished()&&race.persisted&&race.card.valid()&&race.cleared==sectors,"Missing sector");
                live=false;
                time[clocks]=race.seconds;energy[clocks]=race.net;heat[clocks]=race.hot;endSOC[clocks]=a.ev.soc*100.;
                if(++clocks==2)break;
            }
        }
        log.close();require(bool(log),"No telemetry");
        require(clocks==2&&phase==2&&sawTurn&&maxGap>7.&&metres>17500.&&metres<18200.&&previousWear>0.,"Incomplete tour");
        require(car.state.tick==uint64_t(g.run.size()+g.run.offset()),"Lost motion history");
        Log records;
        require(records.load(dir)&&records.best==g.mountains.best,"Round trip score missing");
        auto hash=car.hash();
        auto track=dir/"round.pgr";
        require(g.run.save(track),"Save failed");
        Recording session;
        require(session.load(track)&&session.size()==g.run.size(),"Read failed");
        auto copy=std::make_unique<Car>(car.spec);
        session.seek(*copy,session.size());
        require(copy->hash()==hash,"Round trip reload diverged");
        std::ofstream report(dir/"result.md");
        report<<std::fixed<<std::setprecision(3);
        report<<"| "<<weather::name(sky)<<" | "<<time[0]<<" | "<<time[1]<<" | "<<energy[0]<<" | "<<energy[1]
              <<" | "<<endSOC[0]<<" | "<<endSOC[1]<<" | "<<heat[0]<<" | "<<heat[1]<<" | "<<metres
              <<" | "<<car.state.tick<<" | "<<session.size()<<" | "<<hash<<" |\n";
        report.close();require(bool(report),"Could not write result");
        return 0;
    }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
