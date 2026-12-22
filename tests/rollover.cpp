#include "contactworker.hpp"
#include "game.hpp"
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>

using namespace pg;
using Worker=detail::ContactWorker;

namespace {
using Clock=std::chrono::steady_clock;
constexpr int steps=5000;
struct Window {int first,length;};
// Selected from an earlier profile. Do not select different windows for
// the two schedules or carry unpaid time between disjoint measurements.
constexpr Window windows[]={{2344,89},{3081,82},{2568,72},{3535,75}};

void measure(const Game& game,const fs::path& out,int repetitions){
    std::ofstream log(out/"windows.csv");
    log<<"repetition,first_tick,ticks,parallel,microseconds_per_tick,peak_ms,worker_jobs\n";
    auto source=std::make_unique<Car>();
    auto result=std::make_unique<Car>();
    auto pass=std::make_unique<Car>();
    for(auto window:windows){
        int end=window.first+window.length;
        Worker::inlineOnly=true;
        game.run.seek(*source,window.first);
        game.run.seek(*result,end);
        for(int r=-1;r<repetitions;++r)for(int j=0;j<2;++j){
            Worker::inlineOnly=(r+1+j)%2==0;
            *pass=*source;
            double total=0.,debt=0.,peak=0.;
            auto previous=Worker::submissions;
            for(int i=window.first;i<end;i++){
                auto begin=Clock::now();
                game.run.play(*pass,i);
                double us=std::chrono::duration<double,std::micro>(Clock::now()-begin).count();
                total+=us;
                debt=max(0.,debt+us-1.e6*spec::tick);
                peak=max(debt,peak);
            }
            if(!(pass->state==result->state)||pass->hash()!=result->hash())
                throw std::runtime_error("state mismatch at "+std::to_string(end));
            if(r>=0)log<<r<<','<<window.first<<','<<window.length<<','<<int(!Worker::inlineOnly)<<','
                       <<total/window.length<<','<<peak*.001<<','<<Worker::submissions-previous<<'\n';
        }
    }
    if(!log)throw std::runtime_error("cannot write timing samples");
}
}

int main(int argc,char** argv)try{
    if(argc<2||argc>3)return 2;
    fs::path out=argv[1];
    fs::create_directories(out);
    auto drive=std::make_unique<Game>();
    drive->restart(Mode::Free,Location::Ditch,true);
    drive->flags=Controls::Raw;
    auto reference=std::make_unique<Car>(drive->car);
    auto start=Worker::submissions,reclaimed=Worker::reclaims;
    unsigned long substeps=0;
    double lowest=1.;
    for(int k=0;k<steps;k++){
        Worker::inlineOnly=false;
        drive->tick({0.,k<1600?.47:0.,0.,0.,true});
        auto before=Worker::submissions;
        Worker::inlineOnly=true;
        drive->run.play(*reference,k);
        auto& current=drive->car.state;
        if(before!=Worker::submissions||!(current==reference->state)||
           drive->car.massMask!=reference->massMask)
            throw std::runtime_error("different result at tick "+std::to_string(k+1));
        lowest=min(lowest,current.body.r.c.z);
        substeps+=current.substeps;
    }
    auto jobs=Worker::submissions-start;
    if(!jobs||lowest>-.5||drive->run.size()!=steps||drive->car.hash()!=reference->hash())
        throw std::runtime_error("incomplete rollover or hash mismatch");
    std::ofstream report(out/"report.md");
    report<<"# Rollover replay\n\nPASS\n\n"
        <<"The rolling ditch entry uses 47% throttle for 3.2 s, then coasts to 10 s. "
        <<"A second car plays each recorded command with the material worker disabled. "
        <<"All "<<steps<<" complete physics states matched after their respective 2 ms ticks.\n\n"
        <<"The drive used "<<substeps<<" substeps and "<<jobs<<" scheduled material passes, of which "
        <<Worker::reclaims-reclaimed<<" returned to the calling thread. "
        <<"The minimum dot product between vehicle up and world up was "<<lowest<<". "
        <<"Final state "<<std::hex<<drive->car.hash()<<".\n";
    if(!report)throw std::runtime_error("cannot write report");
    if(argc==3)measure(*drive,out,clamp(std::stoi(argv[2]),1,50));
    std::cout<<"Rollover matched for "<<steps<<" ticks with "<<jobs<<" scheduled passes\n";
    return 0;
}catch(std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
