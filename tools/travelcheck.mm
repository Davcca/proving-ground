// Optional silent transport test. A scripted finger and the actual
// response of the simulated car compete for the same grip. The USB
// layer substitutes silence for all grip and trackpad output.
#import <AppKit/AppKit.h>
#import <GameController/GameController.h>
#include "puck.hpp"
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <vector>

using namespace pg;
using namespace pg::touch;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
void idle(){
    require(![NSRunningApplication runningApplicationsWithBundleIdentifier:@"local.pg.provingground"].count,
            "The game is open. Leave its controller alone.");
}
double now(){
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}
void wait(double dt){if(dt>0.)CFRunLoopRunInMode(kCFRunLoopDefaultMode,dt,false);}
struct Trial {
    int side,span,lift,stop=0,onset=0;
    bool station;
    std::vector<Scene> frames;
    Trial(int index,int ms,bool site,int release):side(index),span(ms),lift(release),station(site){
        auto car=std::make_unique<Car>();
        if(station)car->station(side?Location::Ice:Location::Wet,!side);
        else{
            car->spec.road.layout=Fixture::Level;
            car->spec.road.constant=side?Surface::Ice:Surface::Wet;
            car->place({},0.,side?0.:20.);
        }
        Trigger finger;finger.update(0.,false,1.);
        Pickup pickup;pickup.sample(*car);pickup.take();
        for(int k=2;k<=240;k+=2){
            double x=lift&&k>=lift?0.:sat(double(k/4*4)/span);
            car->step({0.,side?x:0.,side?0.:x,0.,1,Controls::Raw});
            pickup.sample(*car);
            if(k%4)continue;
            auto scene=pickup.take();
            auto edge=finger.update(x,x>=.994,1.+k*.001);
            scene.travel[side]=edge;scene.scale({});
            if(edge.kind==Cue::Stop)stop=k;
            if(scene.pedals[side]&&!onset)onset=k;
            frames.push_back(scene);
        }
        require(stop&&onset,"Missing stimulus");
    }
};
struct Observation {
    double stop=0.,onset=0.,lift=0.;
    Cue kind=Cue::None;
    int late=0;
};
Observation run(Puck& link,std::ostream& out,const Trial& t){
    idle();
    Scene quiet;quiet.tires[2].level[Tread]=.01;
    for(int k=0;k<8;++k){link.play(quiet);wait(.012);}
    auto state=link.status();
    require(state.mode==Mode::Running&&state.hasAxes(),"No active receiver");
    int side=t.side;
    auto count=state.stats.testStroke[side].count;
    auto paired=state.stats.paired,skipped=state.stats.unpaired;
    auto other=state.stats.testStroke[1-side].count;
    Observation r;
    double start=now(),down=0.,cut=0.;
    auto collect=[&]{
        auto current=link.status().stats;
        auto event=current.testStroke[side];
        require(current.testStroke[1-side].count==other,"Wrong grip");
        if(event.count==count)return;
        require(event.count==count+1,"Cannot distinguish consecutive strokes");
        ++count;
        if(event.kind==Cue::Stop){
            require(!r.stop&&down&&event.when>=down,"Out of order stop");
            r.stop=event.when;
        }
        if(Tap{event.kind,1.}.intervention()){
            if(!r.onset){
                require(cut&&event.when>=cut,"Out of order intervention");
                r.onset=event.when;r.kind=event.kind;
            }
            if(r.lift&&event.when>=r.lift)++r.late;
        }
    };
    int k=0;
    for(auto& frame:t.frames){
        k+=4;
        wait(start+k*.001-now());
        collect();
        auto at=now();
        if(k==t.stop)down=at;
        if(k==t.onset)cut=at;
        if(k==t.lift)r.lift=at;
        link.play(frame);
    }
    for(int j=0;j<8;++j){wait(.004);collect();}
    auto stats=link.status().stats;
    out<<side<<','<<t.span<<','<<t.station<<','<<t.lift<<','<<t.stop<<','<<t.onset<<','
       <<int(r.kind)<<','<<(r.stop?(r.stop-down)*1000.:-1.)<<','<<(r.onset?(r.onset-cut)*1000.:-1.)
       <<','<<r.late<<','<<stats.paired-paired<<','<<stats.unpaired-skipped<<'\n';
    out.flush();
    return r;
}
}
int main(int argc,char** argv){
    @autoreleasepool{
        try{
            idle();
            auto dir=std::filesystem::path(argc>1?argv[1]:"runs/travel-check");
            std::filesystem::create_directories(dir);
            std::ofstream out(dir/"events.csv");
            require(bool(out),"No output file");
            out<<"rt,pull_ms,track,lift_ms,stop_ms,action_ms,first_action,stop_to_usb_ms,action_to_usb_ms,late,paired,skipped\n";
            std::vector<Trial> set;
            for(bool site:{false,true})for(int ms:{4,12,24,40,52,64,80,96})for(int side:{0,1})
                set.emplace_back(side,ms,site,0);
            for(int j=0;j<8;j++){
                set.emplace_back(0,64,false,92+4*(j%3));
                set.emplace_back(1,24,false,48+4*(j%3));
            }
            idle();
            (void)GCController.controllers;
            Puck link(Puck::Output::SilentCheck);
            for(int i=0;i<100&&!link.status().direct();++i)wait(.02);
            require(link.status().direct(),"No single active Steam Controller");
            int stops=0,pulls=0,first=0,late=0;
            for(auto& test:set){
                auto r=run(link,out,test);
                stops+=r.stop>0.;
                if(!test.lift){++pulls;first+=r.kind==(test.side?Cue::Reduce:Cue::Dump);}
                late+=r.late;
            }
            link.stop();wait(.15);
            auto state=link.status();
            auto& m=state.stats;
            std::cout<<"stops "<<stops<<"/"<<set.size()<<", first actions "<<first<<"/"<<pulls
                     <<", quick lifts "<<int(set.size())-pulls<<", late "<<late<<", paired "<<m.paired
                     <<", skipped "<<m.unpaired<<", stereo "<<m.packets<<", starts "<<m.starts
                     <<", stops "<<m.stops<<", accepted "<<m.acks<<", ended "<<m.ends
                     <<", drops "<<m.drops<<", errors "<<m.writeErrors<<", over "<<m.overruns<<'\n';
            require(stops==int(set.size())&&first==pulls&&!late,"Missed stop, onset or cancellation");
            require(m.starts&&state.mode==Mode::Ready&&m.starts==m.stops&&m.acks==m.starts*2&&m.ends==m.acks&&
                    !m.writeErrors&&!m.drops&&!m.overruns&&!m.rejected,"Stream interrupted");
            std::cout<<"PASS\n";
        }catch(std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
    }
}
