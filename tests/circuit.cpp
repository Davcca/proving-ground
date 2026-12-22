#include "game.hpp"
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
using namespace pg;
using Segment=circuit::Section;
namespace {
void require(bool ok,std::string what){
    if(!ok)throw std::runtime_error(std::move(what));
}
using Hashes=std::array<uint64_t,circuit::gates+1>;
Controls input(const Car& car,double goal){
    auto d=follow(car,goal);
    return {d.steer,d.power,d.brake,d.park,1,Controls::Raw};
}
Hashes lap(Game& g,double speed,int wait){
    require(g.mode==Mode::Lap&&!g.drill,"Begin lap");
    Hashes hashes{};
    for(int i=0;i<wait;i++)g.advance({});
    require(!g.progress.running&&!g.timing.actual[0].reached(),"Idle time started the lap");
    hashes[0]=g.car.hash();
    for(int i=0;i<110000&&!g.progress.result.ended;i++){
        auto gate=g.progress.gate;
        g.advance(input(g.car,speed));
        if(g.timing.actual[gate].ticks==g.progress.ticks)hashes[gate]=g.car.hash();
    }
    require(g.progress.result.ended&&g.progress.result.valid&&g.timing.recent==24,"Lap finish");
    for(int i=0;i<=24;i++)require(hashes[i]&&g.timing.actual[i].position==wait+g.timing.actual[i].ticks,"Gate index");
    require(g.timing.lineTrace.size()>2500,"Lap speed measurements");
    return hashes;
}
std::string readFile(fs::path file){
    std::ifstream in(file,std::ios::binary);
    return {std::istreambuf_iterator<char>(in),{}};
}
}
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"runs/circuit";
        fs::create_directories(dir);
        auto profile=dir/("test-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
        auto file=profile/("best-"+std::to_string(spec::version)+"-1.pgg");
        std::ofstream out(dir/"report.md");
        out<<std::fixed<<std::setprecision(3)<<"# Timed circuit and gate practice\n\n";
        auto check=[&](bool ok,const char* why){require(ok,why);out<<"- "<<why<<".\n";out.flush();};
        auto owner=std::make_unique<Game>(profile);
        auto& g=*owner;
        g.setup.coldKPa=281;
        g.restart(Mode::Lap,Location::Loop);
        constexpr int idle=2137;
        auto hashes=lap(g,31.,idle);
        auto record=readFile(file);
        int ticks=g.progress.ticks;
        auto splits=g.timing.actual;
        out<<site().length<<" m, "<<ticks<<" timed ticks ("<<ticks*spec::tick<<" s). "
           <<idle*spec::tick<<" s of stationary input before launch. The reference driver uses steering and pedals only.\n\n";
        check(g.progress.result.newBest&&!record.empty()&&g.timing.path.empty(),"First 24-gate lap saves a ghost without comparing the lap to itself");
        check(g.timing.actual[24].position==g.run.size()&&g.run.size()==idle+ticks,"The start excludes the idle time but the recording keeps it");
        check(!g.practice({-1,8})&&!g.practice({0,0})&&!g.practice({21,4})&&!g.practice({24,1})&&
              !g.practice({0,24})&&!g.drill&&g.car.hash()==hashes[24],"Invalid and out-of-range sections cannot replace a lap");
        int exact=0;
        for(int width:{8,4,1})for(int gate=0;gate<24;gate+=width){
            Segment s{gate,width};
            require(g.practice(s)&&g.drill&&g.progress.gate==gate+1&&g.timing.staged,"Stage gate "+std::to_string(gate));
            require(g.car.hash()==hashes[gate]&&g.run.size()==0,"Exact launch state at gate "+std::to_string(gate));
            require(!g.best.empty()&&!g.timing.path.empty()&&
              circuit::duration(g.timing.reference,s)==circuit::duration(splits,s),"Segment target");
            require(g.best.frames[0]==g.drill->run.poseAt(splits[gate].position+1),"Reference phase");
            for(int i=0;i<24;i++)g.tick({.steer=1.});
            require(g.timing.staged&&g.car.hash()==hashes[gate]&&g.run.size()==0&&!g.progress.running,"Staged car moved");
            exact++;
        }
        check(exact==33&&g.sections.size()==33,"Each of the 33 starts restores the exact state and stays frozen while you steer");
        out<<"\n| Gates | Launch speed (km/h) | Time (s) | First state | Last state |\n|---|---:|---:|---:|---:|\n";
        for(Segment s:{Segment{0,8},Segment{8,8},Segment{16,8},Segment{20,4},Segment{23,1}}){
            require(g.practice(s),"Restage");
            auto origin=g.car.hash();
            auto& base=g.drill->run;
            int skip=splits[s.first].position;
            int total=circuit::duration(splits,s);
            // Releasing with the coast action accepts a completely neutral
            // first command if that was what the player originally did.
            g.timing.staged=false;
            for(int k=0;k<total;k++){
                if(g.progress.result.ended)throw std::runtime_error("Segment ended early");
                int gate=g.progress.gate;
                g.advance(base.applied(skip+k));
                if(g.timing.actual[gate].ticks==g.progress.ticks)
                    require(g.car.hash()==hashes[gate],"Intermediate state mismatch");
            }
            require(g.progress.result.valid&&g.progress.result.ended&&!g.progress.result.newBest&&
                    g.car.hash()==hashes[s.last()]&&g.timing.delta.available&&abs(g.timing.delta.seconds)<1.e-9&&
                    g.timing.actual[s.last()].position==total&&g.progress.ticks==total,"Segment clock or final state mismatch");
            out<<"| "<<s.first+1<<"–"<<s.last()<<" | "<<3.6*splits[s.first].speed<<" | "
               <<g.progress.result.seconds<<" | "<<origin<<" | "<<g.car.hash()<<" |\n";
            g.advance({.power=1});
            require(g.run.size()==total&&g.car.hash()==hashes[s.last()],"Scored car kept moving");
        }
        out<<"\n";
        check(g.sections.size()==33,"All three sectors and two shorter sections reproduce every original crossing on the same physics tick and match the original car hashes");
        g.reset();
        check(g.drill&&g.timing.staged&&g.car.hash()==hashes[23],"Retry restores the final gate, including tire and battery state");
        g.advance({.brake=.13});
        check(!g.timing.staged&&g.progress.ticks==1&&g.run.size()==1,"A braking start begins immediately");
        g.reset();
        for(int i=0;i<9000&&!g.progress.result.ended;++i)g.advance(input(g.car,40.));
        int fast=g.progress.ticks;
        auto faster=g.car.hash();
        check(g.progress.result.valid&&g.progress.result.ended&&g.progress.result.newBest&&
            fast<circuit::duration(splits,{23,1}),"Beating the final section updates only the practice target");
        g.review(true);g.seek(g.run.size());
        check(g.reviewing&&g.shown().hash()==faster&&!g.returnToLap(),"Replay keeps the practice car separate");
        g.review(false);
        check(g.returnToLap()&&!g.drill&&g.run.size()==ticks+idle&&g.progress.result.valid&&g.progress.result.ended&&
            g.car.hash()==hashes[24]&&g.best.seconds==ticks*spec::tick,"Return restores the original result, finish state and lap recording");
        check(g.practice({23,1})&&g.timing.reference[24].ticks==fast&&g.best.seconds==fast*spec::tick,"A faster practice target survives a visit to lap results");
        g.reset();
        for(int i=0;i<9000&&!g.progress.result.ended;++i)g.advance(input(g.car,25.));
        check(g.progress.result.valid&&g.progress.result.ended&&!g.progress.result.newBest&&g.progress.ticks>fast&&
              g.timing.delta.seconds>0&&g.best.seconds==fast*spec::tick,"Slower finish shows a positive gap and keeps the quicker target");
        check(g.returnToLap()&&readFile(file)==record,"Full-lap best file is byte-identical after all practice attempts");
        g.restart(Mode::Lap,Location::Loop);
        int crossingError=0;
        for(int i=0;i<=24;i++){
            int t=g.timing.reference[i].ticks;
            require(t>=0,"Missing ghost gate");
            crossingError=max(crossingError,std::abs(t-splits[i].ticks));
        }
        out<<"\nThe recovered 25 Hz ghost crosses all gate planes within "<<crossingError<<" tick(s) of the recorded 500 Hz events.\n\n";
        check(crossingError<=2&&g.sections.empty()&&!g.drill,"Fresh lap reads an existing ghost and clears all temporary practice targets");
        auto second=lap(g,35.,idle+111);
        check(g.progress.result.newBest&&g.progress.ticks<ticks&&g.ghost.seconds==ticks*spec::tick&&
              g.timing.delta.available&&g.timing.delta.seconds<0&&readFile(file)!=record,
              "The improving lap compares against the previous record even at the finish");
        g.review(true);
        g.seek(idle);
        check(!g.reference(),"No moving reference is drawn during the idle prefix");
        int ghostTick=10000;
        g.seek(idle+111+ghostTick+1);
        auto other=g.reference();
        check(other&&*other==g.ghost.at(ghostTick*spec::tick),"Replay synchronizes the previous best to the exact launch after a different wait");
        g.review(false);
        g.restart(Mode::Lap,Location::Loop);
        for(int i=0;i<6500&&!g.progress.result.ended;i++)g.tick({-.84,1});
        check(!g.progress.result.valid&&g.progress.result.ended&&g.practice({0,8})&&g.best.empty()&&!g.startsAt({8,8}),
              "Missed course allows practice of a reachable start without inventing target times");
        g.timing.staged=false;
        for(int i=0;i<30000&&!g.progress.result.ended;i++)g.advance(input(g.car,35.));
        check(g.progress.result.valid&&g.progress.result.newBest&&g.progress.result.ended&&g.car.hash()!=second.back()&&
              g.returnToLap()&&!g.progress.result.valid,"Finishing that sector cannot convert the abandoned lap to a success");
        g.practice({0,8});g.advance({.power=1.});g.advance({.power=1.});
        g.review(true);g.seek(1);g.resumeFromHere();
        check(g.mode==Mode::Free&&!g.drill&&g.sections.empty()&&!g.timing.staged,"Taking over the replay retires the exercise");
        circuit::Clock test;
        Ghost bad;
        check(bad.load(file),"Best record reload");
        bad.frames[4].pose.p.x=std::numeric_limits<double>::quiet_NaN();
        test.begin(bad);
        check(test.path.empty(),"Nonfinite poses cannot enter the course lookup");
        test.actual[0]={0,-2};
        check(!test.available({0,1},g.run),"Discarded checkpoints do not jump to the earliest retained frame");
        fs::remove_all(profile);
        if(!out)throw std::runtime_error("Writing circuit report");
        std::cout<<"Timed circuit and practice passed\n";
    }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
