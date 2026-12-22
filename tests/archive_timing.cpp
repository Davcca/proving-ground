// Optional wall-clock and exact-seek check for an existing recording.
// Supply one or more .pgr files. No profile, drive or settings are written.
#include "game.hpp"
#include <algorithm>
#include <chrono>
#include <iomanip>
#include <iostream>

using namespace pg;
namespace {
using Clock=std::chrono::steady_clock;
double elapsed(Clock::time_point start){return std::chrono::duration<double>(Clock::now()-start).count();}
void probe(const char* file){
    auto g=std::make_unique<Game>();
    auto start=Clock::now();
    if(!g->loadSlot(file)||g->run.size()==0)throw std::runtime_error("Empty or invalid recording");
    double open=elapsed(start);
    auto hash=g->car.hash();
    if(hash!=g->run.finalHash())throw std::runtime_error("Opening diverged");
    g->reviewing=true;
    int end=g->run.size();
    struct Sample {int tick;uint64_t hash;};
    std::array<Sample,240> points;
    std::array<double,points.size()> times;
    for(size_t i=0;i<points.size();i++){
        auto& p=points[i];
        p.tick=int((i+1)*5378179ull%unsigned(end));
        start=Clock::now();
        g->seek(p.tick);
        times[i]=1.e3*elapsed(start);
        p.hash=g->replay.hash();
    }
    // Linear playback uses only the first uncompressed state and the
    // controls. Every jump may start from a different compressed snapshot.
    auto c=std::make_unique<Car>();
    g->run.seek(*c,0);
    std::sort(points.begin(),points.end(),[](auto& a,auto& b){return a.tick<b.tick;});
    int cursor=0;
    for(auto p:points){
        while(cursor<p.tick)g->run.play(*c,cursor++);
        if(c->hash()!=p.hash)throw std::runtime_error("Divergent jump to tick "+std::to_string(p.tick));
    }
    while(cursor<end)g->run.play(*c,cursor++);
    if(c->hash()!=hash)throw std::runtime_error("Final playback diverged");
    std::sort(times.begin(),times.end());
    std::cout<<fs::path(file).filename().string()<<" | "<<end<<" | "<<open<<" | "<<times[120]
             <<" | "<<times[228]<<" | "<<times.back()<<" | "<<std::hex<<hash<<std::dec
             <<" | "<<points.size()<<" matched"<<std::endl;
}
}
int main(int argc,char** argv){
    if(argc<2){std::cerr<<"Usage: archive-timing file.pgr [file.pgr ...]\n";return 2;}
    std::cout<<"Recording | Steps | Open s | Median ms | p95 ms | Max ms | Final hash | Jumps\n"
             <<std::fixed<<std::setprecision(3);
    for(int i=1;i<argc;i++){
        try{probe(argv[i]);}
        catch(std::exception& e){std::cerr<<argv[i]<<" "<<e.what()<<"\n";return 1;}
    }
    return 0;
}
