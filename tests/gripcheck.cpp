// No output device. Replay the timestamps, irregular sampling and the
// three signed axes a Puck sends in each full state report.
#include "gripcheck.hpp"
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <string>
#include <vector>
#include <stdexcept>
using namespace pg;
using namespace pg::touch;
namespace fs=std::filesystem;
using Phase=GripResult::Phase;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
struct Fixture {
    GripCheck check;
    uint32_t base=0xffe00000u;
    void sample(double time,V mg,double delay=0.){
        std::array<uint8_t,54> bytes{0x42};
        auto word=[&](int i,int x){bytes[i]=uint8_t(x);bytes[i+1]=uint8_t(uint16_t(x)>>8);};
        uint32_t stamp=base+uint32_t(std::llround(time*1.e6));
        word(30,stamp&65535);word(32,stamp>>16);
        word(34,std::lround(16.384*mg.x));
        word(36,std::lround(16.384*mg.y));
        word(38,std::lround(16.384*mg.z));
        check.sample(time+delay,bytes);
    }
};
void order(){
    int count[2][3][2]{};
    for(int k=0;k<GripResult::total;k+=2){
        auto first=GripCheck::step(k),second=GripCheck::step(k+1);
        require(first.cue==second.cue&&first.crisp!=second.crisp&&first.side==second.side,"unmatched click pair");
        int kind=first.cue==Cue::Takeup?0:first.cue==Cue::Stop?1:2;
        if(kind==2)require(first.cue==(first.side?Cue::Reduce:Cue::Dump),"wrong pedal");
        count[first.side][kind][first.crisp]++;
    }
    for(auto& hand:count)for(auto& kind:hand)for(int n:kind)require(n==1,"unbalanced order");
}
enum class Test { Still, Silent, Motion, Background, Gap, Tilt, Patchy, HalfRate, Intermittent, SparseHit, Unpaired };
GripResult simulate(Test test){
    Fixture f;
    auto& q=f.check;
    q.begin(83,0.,1.5);
    require(!q.ready(.4)&&q.gain()==GripCheck::strength,"settle window or gain");
    int n=0;
    for(int i=1;i<=2000&&q.result.running();++i){
        double now=i*.004;
        if(test==Test::Gap&&i>=216&&i<247)continue;
        bool half=test==Test::HalfRate||(test==Test::Intermittent&&i%60<27);
        if(test==Test::SparseHit&&i>150&&(i-150)%75>=10&&(i-150)%75<15)continue;
        V a{0.,0.,1000.};
        if(test==Test::Motion)a.x=75*sin(now*40.);
        if(test==Test::Background)a.x=10.*(i%2?1.:-1.);
        if(test==Test::Tilt)a=V{1000.,0.,0.}+V{0.,0.,4.}*now;
        if(n){
            auto s=GripCheck::step(n-1);
            double since=now-(.60+.30*(n-1));
            bool quiet=test==Test::Silent||(test==Test::Unpaired&&s.crisp)||
                       (test==Test::Patchy&&n<=6&&s.crisp);
            if(!quiet){
                double initial=(s.crisp?26.:16.)+2*s.side;
                double tail=(s.crisp?5.:11.)+s.side;
                double tap=since>.029&&since<.065?initial:since>.065&&since<.124?tail:0.;
                a.y+=(i%2?1.:-1.)*tap;
            }
        }
        if(!half||!(i%2)){
            f.sample(now,a,i%13==0?.003:0.);
            if(i%9==0)f.sample(now,{1000.,200.,-500.}); // intentionally bad duplicate
        }
        bool due=i>=150&&(i-150)%75==0&&n<GripResult::total;
        if(due&&q.result.running()){
            require(q.ready(now),"did not arm on time");
            q.written(now);++n;
            require(!q.ready(now+.01),"repeated a pulse");
        }else q.ready(now);
    }
    if(test==Test::Gap)require(q.result.phase==Phase::Interrupted,"did not abort on report gap");
    else require(q.result.phase==Phase::Complete&&q.result.count==24&&!q.gain(),"lost pulse or retained gain");
    return q.result;
}
void controls(){
    GripCheck q;
    q.begin(0,0.,1.);require(!q.result.running(),"probe without session");
    q.begin(4,0.,0.);require(!q.result.running(),"probe bypassed mute");
    q.begin(1,0.,1.);
    std::array<uint8_t,54> bytes{0x47};
    for(int j=0;j<110;++j){
        q.sample(.005*j,bytes);
        bytes[0]=0x42;q.sample(.005*j,std::span<const uint8_t>(bytes).first(50));
        bytes[0]=0x47;
    }
    require(!q.ready(.61)&&!q.result.running(),"wrong report type accepted");
    q.begin(15,0.,.75);q.cancel();
    require(q.result.phase==Phase::Interrupted&&!q.ready(1.)&&!q.gain(),"active after cancel");
    for(auto test:{Test::Still,Test::Tilt,Test::Patchy,Test::HalfRate,Test::Intermittent}){
        auto valid=simulate(test);
        for(int i=0;i<2;++i){
            auto& h=valid.hands[i];
            require(h.usable()&&h.accepted==(test==Test::Patchy?5-i:6),"valid pair count");
            for(int k=0;k<2;k++){
                auto m=h.profile[k];
                require(abs(m.initial-(k?26.:16.)-2*i)<.15,"bad early RMS");
                require(abs(m.tail-(k?5.:11.)-i)<.15,"bad residual RMS");
            }
        }
    }
    for(auto test:{Test::Silent,Test::Motion,Test::Background,Test::Gap,Test::SparseHit,Test::Unpaired}){
        auto result=simulate(test);
        for(auto& h:result.hands)require(!h.usable(),"noisy or unpaired data accepted");
    }
}
} // namespace
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"runs/gripcheck";
        fs::create_directories(dir);
        std::ofstream out(dir/"report.md");
        order();controls();
        out<<"# In-hand grip comparison checks\n\n"
           <<"The synthetic Puck stream covered both click orders for each side and all three actions. "
           <<"The measured initial and late acceleration of each profile stayed within 0.15 milli-g of the generated signal. "
           <<"The same check passed through 4 ms and 8 ms sampling, changes between them, timestamp wrap, "
           <<"duplicate frames, a slow change in orientation, "
           <<"and the loss of one or two matched pairs. Muting, constant motion, background chatter and "
           <<"loss of the peak samples and a missing half of every pair produced no comparison. A 124 ms sensor gap interrupted the exercise.\n\n"
           <<"This checks the analysis. It cannot measure perception or the response of a player's hand.\n";
        if(!out)throw std::runtime_error("report failed");
        std::cout<<"Grip comparison checks passed\n";
    }catch(std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
