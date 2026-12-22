#include "game.hpp"
#include "variation.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
using namespace pg;
namespace v=pg::variation;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
}
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"runs/variation";
        fs::create_directories(dir);
        std::ofstream out(dir/"report.md");
        out<<"# Repeating recorded inputs\n\nAll measurements below come from the game. A is the original run. B changes one setting, preserves every shaped input, and is verified against a second integration from its own checkpoints. "
             "A replays independently and must match its original final state. The results are simulation comparisons, not measurements of a real car.\n\n";
        auto parent=std::make_unique<Game>();
        auto& g=*parent;
        auto output=std::make_unique<Recording>(),load=std::make_unique<Recording>();
        auto check=std::make_unique<Car>();
        v::Source source;
        int presets=0;
        for(int i=0;i<int(Location::Count);++i){
            auto loc=Location(i);
            for(int speed:{0,1,16,101,200}){
                g.restart(Mode::Free,loc,speed>0,speed);
                auto initial=g.car.hash();
                require(abs(norm(g.car.state.v)*3.6-speed)<1.e-7,"Incorrect initial road speed");
                for(auto& wheel:g.car.state.wheels)
                    require(abs(wheel.omega*wheel.re*3.6-speed)<1.e-7,"Inconsistent road wheel speed");
                for(int j=0;j<20;j++)g.tick({});
                require(g.loc==loc&&g.car.healthy()&&g.run.size()==20,"Launch invalid");
                source.read(g.run,g.label());
                require(source.fresh&&abs(source.original(v::EntrySpeed)-speed)<1.e-7,"Unrecognized fresh car");
                g.reset();
                require(g.car.hash()==initial&&g.entryKmh==speed,"Custom speed lost on retry");
                ++presets;
            }
        }
        g.tow();
        require(!g.entryKmh&&!g.flying,"A tow kept the old speed");
        g.reset();
        require(norm2(g.car.state.v)<1.e-12,"The pit retry must be stationary");
        for(int i=0;i<series::count;i++){
            g.restart(Mode::Free,Location::Gap,true,177);
            g.startTrial(i);
            auto& t=series::task(i);
            require(!g.entryKmh&&abs(norm(g.car.state.v)-t.speed)<1.e-7,"Custom speed entered a challenge");
            g.tick({0.,.75,0.,0.,true});
            source.read(g.run,g.label());
            require(source.fresh,"Trial launch reconstruction");
            g.reset();
            require(!g.entryKmh&&abs(norm(g.car.state.v)-t.speed)<1.e-7,"Changed challenge retry");
        }
        out<<presets<<" custom starts across "<<int(Location::Count)
           <<" stations, including 1 and 200 km/h, restored the original start on retry. "
           <<series::count<<" challenges use their scheduled speeds after a custom drive.\n\n"
           <<"| Station | Setting | A | B | Peak gap m | Peak slip A / B m/s | Peak tire load A / B kN | Stop A / B m | Peak body force A / B kN |\n"
             "|---|---|---:|---:|---:|---:|---:|---:|---:|\n"<<std::fixed<<std::setprecision(2);
        int sequence=0;
        auto prepare=[&](Location loc,int count,bool rolling){
            g.flags=Controls::Raw;
            g.restart(Mode::Free,loc,rolling);
            for(int i=0;i<count;++i){
                Driver u{};u.analog=true;
                if(loc==Location::Ice)u.power=1.;
                if(loc==Location::Split&&i>=100)u.brake=1.;
                g.tick(u);
            }
            source.read(g.run,g.label());require(source.fresh,"Missing original start");
        };
        auto test=[&](v::Factor f,double value,bool report=true){
            auto reference=g.car.hash();
            v::StudyResult result;
            library::Progress progress;
            auto status=v::run(source,{f,value},g.run,*output,result,progress);
            require(status==v::Status::Ready,"Variant did not finish");
            require(g.car.hash()==reference&&result.original==reference,"Original changed");
            require(output->verify()==-1&&output->size()==g.run.size(),"Variant replay failed");
            output->seek(*check,output->size());
            require(result.modified==check->hash(),"Variant hash mismatch");
            require(progress.done==progress.total&&progress.total==g.run.size(),"Wrong progress");
            for(int i=0;i<g.run.size();i++){
                auto a=g.run.applied(i),b=output->applied(i);
                auto& d=v::dial(f);
                if(d.bit){
                    a.flags&=~d.bit;
                    if((value>.5)==(f==v::Chill))a.flags|=d.bit;
                }
                if(f==v::Puncture&&i==source.event)a.flags|=Controls::failure(int(value));
                require(a==b,"Unexpected input change");
            }
            auto& focus=result.focus;
            double change=0.;
            for(int i=1;i<=g.run.size();++i){
                auto a=g.run.channels(i,focus.group),b=output->channels(i,focus.group);
                for(int j=0;j<(focus.group==telemetry::Strike?1:4);++j)
                    change=max(change,abs(double(a[j])-b[j]));
            }
            require(change==focus.difference&&focus.tick<=g.run.size()&&focus.tick>=0,"Graph difference search");
            if(change>0.)require(abs(double(g.run.channels(focus.tick,focus.group)[focus.channel])-
                    output->channels(focus.tick,focus.group)[focus.channel])==change,"Wrong graph time or wheel");
            if(!report)return result;
            ++sequence;
            auto& a=result.a;auto& b=result.b;
            auto field=[&](double x){if(x<0)out<<"—";else out<<x;};
            out<<"| "<<start(g.loc).label<<" | "<<v::dial(f).name<<" | "<<source.original(f)<<" | "<<value
               <<" | "<<result.separation<<" | "<<a.peakSpin<<" / "<<b.peakSpin<<" | "<<a.field.peakLoad*.001<<" / "
               <<b.field.peakLoad*.001<<" | ";
            field(a.stop);out<<" / ";field(b.stop);
            out<<" | "<<a.force<<" / "<<b.force<<" |\n";out.flush();
            return result;
        };
        prepare(Location::Ice,2000,false);
        for(int i=0;i<v::Count;i++){
            auto f=v::Factor(i);
            if(v::timing(f)){require(!source.available(f),"Constant inputs offer no timing experiment");continue;}
            if(f==v::LineOffset){require(!source.available(f),"No offset for the ice circle");continue;}
            if(f==v::LaneShape){require(!source.available(f),"No custom sections on the ice circle");continue;}
            if(f==v::TargetMass){require(!source.available(f),"No loose target on the ice circle");continue;}
            if(f==v::TireStacks){require(!source.available(f),"No post in the circle");continue;}
            if(f==v::Metering){require(!source.available(f),"Deck damping unavailable away from The Works");continue;}
            if(f==v::Curb){require(!source.available(f),"Curb unavailable away from the test insert");continue;}
            if(f==v::ABS||f==v::Strength||f==v::Dampers||f==v::EntrySpeed)continue;
            auto result=test(f,source.suggested(f));
            if(f==v::TC)require(result.a.peakSpin<5&&result.b.peakSpin>40&&result.a.cut>0&&result.b.cut==0,
                                 "TC-off run must change solved tire speed");
        }
        auto same=test(v::Pressure,source.original(v::Pressure),false);
        require(same.separation==0&&same.original==same.modified&&same.focus.difference==0,"Identical settings failed to match");
        prepare(Location::Split,4100,true);
        auto stop=test(v::ABS,0);
        require(stop.a.stop>5&&stop.b.stop>stop.a.stop+1&&stop.a.relief>0&&stop.b.relief==0,"Split grip control");
        require(stop.focus.group==telemetry::Spin&&stop.b.stopTime>0.&&stop.a.stopTime>0.,"Braking measurements");
        require(output->save(dir/"split.pgr")&&load->load(dir/"split.pgr")&&load->verify()==-1,
                "Variant file failed");
        load->seek(*check,load->size());require(check->hash()==stop.modified,"Variant disk hash");
        prepare(Location::Curb,4900,true);
        require(source.available(v::Curb)&&source.original(v::Curb)==97.&&source.suggested(v::Curb)==0.,"Curb approach");
        auto curb=test(v::Curb,0.);
        require(curb.a.tie[0]<-.5&&!curb.b.tie[0]&&curb.a.toe[0]<-.1&&curb.b.toe[0]>.05&&
            curb.focus.group==telemetry::Toe&&curb.focus.difference>.2,"Flush lane and bent link");
        prepare(Location::Rollers,3100,true);
        test(v::Dampers,65);
        prepare(Location::Pole,4640,true);
        auto strike=test(v::Strength,80);
        require(strike.a.force>100&&abs(strike.a.force-strike.b.force)>10&&strike.b.crush>strike.a.crush,
                "Body yield effect");
        auto speed=test(v::EntrySpeed,60);
        require(speed.b.firstHit>=0&&speed.b.firstHit<speed.a.firstHit&&speed.separation>5.,"Impact timing");
        out<<"\n"<<sequence<<" variants. Every input and every end state passed. The "
              "pressure control with no change matched exactly. An ABS-off file reloaded with its own final checksum. "
              "A dash indicates no complete braking interval. The test begins at a pedal demand of 10% or more "
              "above 3 m/s and stops at 1 km/h. The paths are measured at the sprung center of mass. "
              "Gap uses horizontal separation of the two rear-axle reference points.\n\n";
        // Setup faults can be dormant while parked. These files have a
        // valid data checksum and must still fail before replacing a run.
        auto present=load->finalHash();
        for(int i=0;i<4;i++){
            g.run.seek(*check,0);
            if(i==0)check->spec.stiffness=0.;
            if(i==1)check->spec.initialSOC=1.5;
            if(i==2)check->spec.road.pavement=std::numeric_limits<double>::quiet_NaN();
            if(i==3)check->spec.packC=std::numeric_limits<double>::infinity();
            output->begin(*check);
            require(output->save(dir/"invalid.pgr")&&!load->load(dir/"invalid.pgr")&&
                    load->finalHash()==present,"Invalid setup replaced the previous drive");
        }
        fs::remove(dir/"invalid.pgr");
        out<<"Four invalid starting setups were rejected before changing the loaded drive. ";
        auto prior=g.car.hash();
        g.run.seek(*check,1300);
        load->begin(*check);
        for(int i=1300;i<1520;i++)load->record(*check,g.run.applied(i));
        source.read(*load,g.label());
        require(!source.fresh&&!source.available(v::Pressure)&&source.available(v::TC),"Warm start guard");
        v::StudyResult result;library::Progress progress;
        require(v::run(source,{v::Pressure,210},*load,*output,result,progress)==v::Status::Unavailable,"Unsafe rebalancing");
        progress.cancel=true;
        require(v::run(source,{v::TC,1},*load,*output,result,progress)==v::Status::Cancelled,"Cancel");
        progress.cancel=false;
        require(v::run(source,{v::Wind,std::numeric_limits<double>::quiet_NaN()},*load,*output,result,progress)==v::Status::Unavailable,"Nonfinite input");
        require(v::run(source,{v::TC,1},*load,*output,result,progress)==v::Status::Ready&&
                result.original==result.modified&&g.car.hash()==prior,"Warm control identity");
        out<<"A checkpoint taken mid-drive keeps its existing chassis, temperatures and damage. "
             "Changing the original pressure there is unavailable. Cancelling a test leaves its source untouched.\n";
        std::cout<<"Variation checks passed\n";
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
