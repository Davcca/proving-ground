// Run actual pedal travel and car interventions through one 4 kHz
// mixer. No operating-system controller, display or USB access.
#include "haptics.hpp"
#include "triton.hpp"
#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <vector>

using namespace pg;
using namespace pg::touch;
namespace fs=std::filesystem;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
struct Update { Tap physical{};Scene view{}; };
struct Pull {
    int side,duration,lift,stop=0,onset=0,pre=0;
    bool curved,station;
    std::vector<Update> at;
    Pull(int pedal,int span,bool shaped,bool site,int release=0):
        side(pedal),duration(span),lift(release),curved(shaped),station(site),at(lift?231:1241){
        Trigger finger;
        auto vehicle=std::make_unique<Car>();
        if(station)vehicle->station(side?Location::Ice:Location::Wet,!side);
        else{
            vehicle->spec.road.layout=Fixture::Level;
            vehicle->spec.road.constant=side?Surface::Ice:Surface::Wet;
            vehicle->place({},0.,side?0.:20.);
        }
        Pickup obs;
        obs.sample(*vehicle);obs.take();
        finger.update(0.,false,1.);
        bool coast=station&&!side;
        for(int k=2;k<int(at.size());k+=2){
            double x=lift&&k>=lift?0.:sat(double(k/4*4)/duration);
            if(curved)x=smooth(0.,1.,x);
            auto& out=at[k];
            if(!(k%4)){
                if(!pre&&x>=.018)pre=k;
                out.physical=finger.update(x,x>=.994,1.+k*.001);
                out.physical.gain*=Settings{}.triggerGain();
                if(out.physical.kind==Cue::Stop)stop=k;
            }
            if(x>.03)coast=false;
            uint32_t flags=Controls::Raw;
            if(coast)flags|=Controls::Coast;
            vehicle->step({0.,side?x:0.,side?0.:x,0.,1,flags});
            obs.sample(*vehicle);out.view=obs.take();
            if(out.view.pedals[side]&&!onset)onset=k;
        }
    }
};

enum Clock { Running, Starting, DrawOnly };
struct Result {
    int pressed=0,published=0,first=0,minGap=2000;
    int late=0,wrongSide=0;
    Cue kind=Cue::None;
};
Result run(const Pull& t,Clock clock,int phase){
    int side=t.side;
    Synth s;
    Scene held;
    // The test clock advances by 0.25 ms. Read 250 Hz, solve at
    // 500 Hz and submit 31 samples at a time. Starting models a
    // 12 ms wake-up and two short intervals to prime the receiver.
    bool cold=clock==Starting;
    int packet=(cold?(t.pre+12)*4:0)+phase;
    int streams=0,lastWire=-2000,publish=16,callbacks=0;
    Result r;
    int finish=4*(int(t.at.size())-1);
    for(int q=0;q<finish;++q){
        if(q&&!(q%8)){
            auto& next=t.at[q/4];
            if(next.physical)s.trigger(side,next.physical);
            held.combine(next.view);
        }
        if(q==publish){
            if(held.pedals[side]&&!r.published)r.published=q;
            held.scale({});s.feed(held);held={};
            ++callbacks;
            publish=clock==DrawOnly?16+(callbacks*200+1)/3:publish+16;
        }
        if(q!=packet)continue;
        Samples block[triton::block];
        s.render(block,triton::block);
        if(s.urgent(1-side))++r.wrongSide;
        if(s.urgent(side)){
            auto hit=s.display().pedals[side];
            if(hit.kind==Cue::Stop)r.pressed=q;
            if(hit.intervention()){
                if(!r.first){r.first=q;r.kind=hit.kind;}
                r.minGap=std::min(r.minGap,streams*triton::block-lastWire);
                if(t.lift&&q>=4*t.lift)++r.late;
            }
            lastWire=streams*triton::block;
            s.takePad(side);
        }
        for(int j=0;j<2;++j)if(s.frontHit(j))s.takePad(j);
        ++streams;
        packet+=cold&&streams<3?9:triton::block;
    }
    return r;
}
struct Record {
    std::vector<double> travel,delay;
    int pulls=0,missing=0,seat=0,lifts=0,ghosts=0,wrong=0;
    double gap=999.;
    void add(const Pull& t,const Result& r){
        wrong+=r.wrongSide;
        gap=std::min(gap,r.minGap*.25);
        if(t.lift){++lifts;ghosts+=r.late;return;}
        ++pulls;
        if(!t.stop||!r.pressed||r.pressed<t.stop*4)++seat;
        if(!r.published||!r.first||r.first<r.published||r.kind!=(t.side?Cue::Reduce:Cue::Dump))++missing;
        travel.push_back(r.pressed*.25-t.stop);
        delay.push_back(r.first*.25-t.onset);
    }
    bool ok()const{
        return pulls&&lifts&&!missing&&!wrong&&!seat&&!ghosts&&gap>=53.&&
               *std::max_element(delay.begin(),delay.end())<=84.&&
               *std::max_element(travel.begin(),travel.end())<=24.;
    }
};
double p95(std::vector<double> a){
    std::sort(a.begin(),a.end());return a[std::ceil(.95*a.size())-1];
}
} // namespace
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"runs/trigger-timing";
        fs::create_directories(dir);
        std::ofstream out(dir/"pulls.csv");
        out<<"station,side,ramp_ms,curved,lift_ms,clock,phase_ms,stop_ms,stop_packet_ms,"
             "first_ms,publish_ms,first_packet_ms,kind,gap_ms,after_lift,wrong_side\n";
        Record score[2][2];
        auto exercise=[&](const Pull& t){
            if(t.lift&&(!t.onset||t.onset>=t.lift))return;
            require(t.onset>0,"No intervention from car");
            for(Clock clock:{Running,Starting,DrawOnly})for(int phase=0;phase<31;phase+=4){
                auto r=run(t,clock,phase);
                score[t.station][t.side].add(t,r);
                out<<t.station<<','<<t.side<<','<<t.duration<<','<<t.curved<<','<<t.lift<<','<<clock<<','
                   <<phase*.25<<','<<t.stop<<','<<r.pressed*.25<<','<<t.onset<<','<<r.published*.25<<','
                   <<r.first*.25<<','<<int(r.kind)<<','<<r.minGap*.25<<','<<r.late<<','<<r.wrongSide<<'\n';
            }
        };
        for(bool site:{false,true})for(int side:{0,1}){
            for(int ms:{4,12,24,40,52,64,80,96,120,164,204,256,320,404,512,712})
                for(bool curve:{false,true})exercise({side,ms,curve,site});
            for(int ms:{4,24,52,80,120})for(int drop=side?28:80;drop<=(side?160:196);drop+=4)
                exercise({side,ms,false,site,drop});
        }
        std::ofstream report(dir/"report.md");
        report<<"# First pedal intervention after a squeeze\n\n"
              <<"Each run uses one 250 Hz trigger, the 500 Hz car and a 4 kHz grip stream. "
              <<"We start with a running stream, model a cold start and also try 60 Hz publication. "
              <<"Eight offsets change the phase of the 31-sample packets. Sixteen pull durations from 4 to 712 ms "
              <<"use linear and eased travel. No physical actuator is connected to this test.\n\n"
              <<"|Surface|Input|Full pulls|Missed stops|Missed first actions|Stop p95 ms|Action p95 ms|Worst ms|Min gap ms|Quick lifts|Late taps|Wrong side|\n"
              <<"|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n";
        bool passed=true;
        for(int site:{0,1})for(int side:{0,1}){
            auto& w=score[site][side];
            report<<'|'<<(site?"Track":"Level")<<'|'<<(side?"RT ice":"LT wet")<<'|'<<w.pulls<<'|'<<w.seat
                  <<'|'<<w.missing<<'|'<<p95(w.travel)<<'|'<<p95(w.delay)<<'|'
                  <<*std::max_element(w.delay.begin(),w.delay.end())<<'|'<<w.gap<<'|'<<w.lifts<<'|'<<w.ghosts
                  <<'|'<<w.wrong<<"|\n";
            passed&=w.ok();
        }
        report<<"\nStop delay runs from the physical threshold crossing to the start of its command packet. "
              <<"Action delay starts with the first simulated ABS pressure release or torque cut. "
              <<"The brake test starts at 72 km/h on the level fixture and 100 km/h on the wet straight. "
              <<"Both ice launches begin from rest. The minimum gap is measured on the actuator sample clock "
              <<"from a preceding stroke to an intervention. Quick lifts release after the first simulated action. "
              <<"A new intervention starting on or after release counts as late. An existing pulse completes its return.\n\n"
              <<(passed?"PASS":"FAIL")<<"\n";
        require(bool(out)&&bool(report),"Cannot write timing results");
        require(passed,"Trigger timing check failed");
    }catch(std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
