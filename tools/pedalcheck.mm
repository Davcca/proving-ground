// Optional silent transport benchmark. Records only relative host times.
// Actuator motion and scanout are outside the measured interval.
#import <GameController/GameController.h>
#include "pilot.hpp"
#include "puck.hpp"
#include "driveclock.hpp"
#include <chrono>
#include <fstream>
#include <iostream>
#include <stdexcept>
using namespace pg;
using namespace pg::art;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
void idle(){
    require(![NSRunningApplication runningApplicationsWithBundleIdentifier:@"local.pg.provingground"].count,
            "The game is open. Leave its controller alone.");
}
using Clock=std::chrono::steady_clock;
double now(){return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();}
void wait(double dt){if(dt>0.)CFRunLoopRunInMode(kCFRunLoopDefaultMode,dt,false);}
struct Hit{
    int tick=0;
    touch::Cue kind=touch::Cue::None;
    double posted=0.,packet=0.;
};
constexpr int ticks=1000;
void prepare(Pilot& p,int side){
    p.gamepad=p.usingPad=true;
    p.launch(Mode::Free,Location::Straight,true);
    auto& car=p.game.car;
    car.spec.road.layout=Fixture::Level;
    car.spec.road.constant=side?Surface::Ice:Surface::Wet;
    car.place({},0.,side?0.:20.);
    p.game.flags=Controls::Raw;
    p.device={0.,double(side),double(!side),0.,true};
    p.feel.pickup.sample(car);
}
double percentile(std::vector<double> x,double q){
    if(x.empty())return -1.;
    std::sort(x.begin(),x.end());
    return x[size_t((x.size()-1)*q+.5)];
}
void trial(touch::Puck& link,std::ostream& out,int n,int side,bool pulse,double phase){
    idle();
    std::vector<Hit> hits;
    auto reference=std::make_unique<Pilot>();
    prepare(*reference,side);
    for(int k=1;k<=ticks;k++){
        reference->step(reference->device);
        auto cue=reference->feel.pickup.take().pedals[side];
        if(cue)hits.push_back({k,cue.kind});
    }
    require(hits.size()>=10,"No useful intervention trace");
    auto p=std::make_unique<Pilot>();
    prepare(*p,side);
    // Warm up both grips with muted PCM so startup is a separate test.
    touch::Scene quiet;
    quiet.tires[side].level[touch::Tread]=.1;
    for(int k=0;k<8;++k){link.play(quiet);wait(.012);}
    auto status=link.status();
    require(status.mode==touch::Mode::Running&&status.hasAxes(),"No active Puck");
    auto startStats=status.stats;
    auto count=startStats.testStroke[side].count;
    size_t posted=0;
    auto check=[&]{
        auto s=link.status();
        auto stamp=s.stats.testStroke[side];
        if(stamp.count==count)return;
        require(stamp.count==count+1&&posted>0,"Cannot identify the stroke");
        ++count;
        auto& event=hits[posted-1];
        require(!event.packet&&stamp.when>=event.posted&&stamp.when-event.posted<.050,"Wrong packet order");
        event.packet=stamp.when;
    };
    double origin=now(),end=origin+ticks*spec::tick;
    DriveClock schedule{origin,origin};
    // Sample the interval between a physics event and a display callback.
    // Reverse the phase sweep for the timer to vary their relative timing.
    double screenOrigin=origin-phase/60.;
    double timerOrigin=origin-(phase>0.?1.-phase:0.)*DriveClock::period;
    double next=screenOrigin+1./60.,timer=timerOrigin+DriveClock::period;
    double previous=origin;
    for(int k=0;previous<end&&k<10000;k++)@autoreleasepool{
        if(!(k%36))idle();
        wait(std::min(end,pulse?std::min(next,timer):next)-now());
        auto sample=now();
        if(sample+1.e-7<std::min(end,pulse?std::min(next,timer):next))continue;
        check();
        bool draw=sample>=next;
        if(draw)next=screenOrigin+(1.+std::floor((sample-screenOrigin)*60.))/60.;
        if(timer<=sample)timer=timerOrigin+(1.+std::floor((sample-timerOrigin)/DriveClock::period))*DriveClock::period;
        if(!draw&&sample<end&&!schedule.heartbeat(sample))continue;
        previous=std::min(end,sample);
        p->tick(schedule.consume(previous),pulse);
        auto scene=p->feel.pickup.take();
        if(auto cue=scene.pedals[side]){
            require(posted<hits.size(),"Extra cue");
            auto& e=hits[posted++];
            require(e.kind==cue.kind&&e.tick<=p->game.run.size(),"Physics ordering mismatch");
            e.posted=now();
        }
        scene.scale(p->config.tactile);
        link.play(scene);
        if(draw)schedule.draw(sample);
    }
    wait(.032);check();
    link.stop();wait(.085);
    auto stopStats=link.status().stats;
    require(posted==hits.size()&&p->game.car.hash()==reference->game.car.hash(),"Driving result changed");
    require(stopStats.testStroke[1-side].count==startStats.testStroke[1-side].count,"Crossed to other grip");
    std::vector<double> delays;
    for(auto& e:hits){
        double ready=e.tick*spec::tick;
        out<<n<<','<<side<<','<<pulse<<','<<phase<<','<<e.tick<<','<<int(e.kind)<<','<<(e.posted-origin-ready)*1e3<<',';
        if(e.packet){
            delays.push_back((e.packet-origin-ready)*1e3);
            out<<(e.packet-e.posted)*1e3<<','<<delays.back();
        }else out<<',';
        out<<'\n';
    }
    out.flush();
    std::cout<<(side?"RT":"LT")<<" "<<(pulse?"4 ms ":"draw ")<<delays.size()<<"/"<<hits.size()
             <<", paired "<<stopStats.paired-startStats.paired<<", losses "<<stopStats.drops-startStats.drops
             <<", median "<<percentile(delays,.5)<<", p95 "<<percentile(delays,.95)<<" ms\n"<<std::flush;
    require(delays.size()>=hits.size()-1&&stopStats.writeErrors==startStats.writeErrors,"Missing strikes");
}
}
int main(int argc,char** argv){
    @autoreleasepool{
        try{
            idle();
            (void)GCController.controllers;
            touch::Puck link(touch::Puck::Output::SilentCheck);
            for(int i=0;i<100&&!link.status().direct();i++)wait(.02);
            require(link.status().direct(),"No Steam Controller");
            fs::path dir=argc>1?argv[1]:"runs/pedal-latency";
            fs::create_directories(dir);
            std::ofstream out(dir/"cue.csv");
            out<<"run,right,heartbeat,phase,tick,cue,tick_to_post_ms,post_to_write_ms,tick_to_write_ms\n";
            int blocks=argc>2?std::clamp(atoi(argv[2]),1,12):4;
            bool aligned=argc>3&&std::string(argv[3])=="--aligned";
            for(int i=0;i<blocks;i++)for(int j=0;j<2;j++)for(int k=0;k<2;k++){
                trial(link,out,i+1,(i+j)%2,(k+j+i/2)%2!=0,aligned?0.:(i+.5)/blocks);
            }
            return 0;
        }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
    }
}
