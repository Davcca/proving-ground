#include "game.hpp"
#include <iostream>
#include <fstream>
#include <chrono>
#include <iomanip>
using namespace pg;
int main(int argc,char** argv){
    fs::path dir=argc>1?argv[1]:"runs/comparison";
    fs::create_directories(dir);
    std::ofstream out(dir/"report.md");
    out<<"# Curb reconstruction and steering test\n\nNeutral coast at 60 km/h, symmetric mass. Driver inputs and scores remain separate from this controlled run.\n\n";
    bool ok=true;
    auto check=[&](bool result,const char* text){
        out<<"- "<<(result?"PASS":"FAIL")<<"  "<<text<<"\n";
        if(!result)std::cerr<<"FAIL "<<text<<"\n";
        ok&=result;
    };
    Game g;g.restart(Mode::Compare,Location::Straight);
    auto hash=g.car.hash();
    check(g.blind()&&!g.reference(),"No reference during blind runs");
    g.revealComparison();
    const auto& t=g.test();auto& bench=*g.study;
    auto& l=bench.lines;
    check(l[Comparison::Bypass].endHash==t.intact.hash(),"Recreated the flush branch from the pre-contact save");
    check(l[Comparison::StrikeRun].endHash==t.damaged.hash(),"Recreated the curb branch exactly");
    constexpr const char* labels[]={"Flush","Curb","History, intact","History, bent","Matched, intact","Matched, bent","Link restored"};
    out<<"\n|Branch|Ticks|End lateral m|Peak FL kN|End link mm|End toe °|End kPa|End tread °C|\n|---|---:|---:|---:|---:|---:|---:|---:|\n"<<std::fixed<<std::setprecision(5);
    bool same=true,finite=true;
    for(int k=0;k<Comparison::Count;k++){
        auto& branch=l[k];
        same&=branch.endHash==branch.restore(branch.end()).hash();
        for(int i=0;i<branch.end();i+=59){
            auto& o=branch.data[i];
            same&=sample(branch.restore(i))==o.pose;
            finite&=std::isfinite(o.offset+o.fy+o.load+o.yawMoment+o.temperature);
        }
        auto& q=branch.data.back();
        out<<"|"<<labels[k]<<"|"<<branch.end()<<"|"<<q.offset<<"|"<<branch.data[branch.peak()].load*.001
           <<"|"<<q.link<<"|"<<q.toe<<"|"<<q.pressure<<"|"<<q.temperature<<"|\n";
    }
    out<<"\nExtra drift removed by the single-link repair is "<<100*bench.recovery()<<"%.\n\n";
    check(same&&finite,"Restore of intermediate poses and final hashes on all seven branches");
    check(bench.recovery()>.9,"Restoring the link removes over 90% of extra lateral displacement");
    auto& on=l[Comparison::ColdBent].keys[0];
    auto& off=l[Comparison::ColdClean].keys[0];
    bool tires=true;
    for(int i=0;i<4;i++)tires&=on.wheels[i].tire==off.wheels[i].tire;
    check(tires,"Matched runs start with identical tire states");
    bench.active=true;
    check(g.shown().state.wheels[0].load==t.peakLoad&&g.reference().has_value(),"Cursor starts at measured peak load with a ghost");
    for(int stage=0;stage<4;stage++){
        bench.select(stage);bench.seek(21);bench.playing=true;
        for(int step=0;step<40;step++)bench.advance(.017);
        same&=bench.index>21;
        bench.seek(bench.right().end());
        same&=!bench.playing;
    }
    bench.active=false;
    check(same&&g.car.hash()==hash&&g.shown().hash()==hash,"Playback and cursor movements leave the live car untouched");
    int id=g.bentCar();g.swapTrial();
    check(id==g.bentCar(),"A/B identity remains stable across swaps");
    out<<"\n"<<(ok?"PASS":"FAIL")<<"\n";
    return !ok;
}
