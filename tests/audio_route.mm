// Optional on-device check. The publisher always sends zero master gain.
// Neither the input device nor the Mac's route or volume is changed.
#import <Foundation/Foundation.h>
#include "playback.hpp"
#include <chrono>
#include <thread>
#include <iostream>
#include <iomanip>
#include <stdexcept>
using namespace pg::audio;
namespace {
using Clock=std::chrono::steady_clock;
double now(){return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();}
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
template<typename Predicate> void wait(Predicate ready,const char* why){
    double deadline=now()+5.;
    while(!ready()){
        if(now()>deadline)throw std::runtime_error(why);
        @autoreleasepool{
            [NSRunLoop.currentRunLoop runUntilDate:[NSDate dateWithTimeIntervalSinceNow:.003]];
        }
    }
}
void test(){
    double t0=now();
    Playback out;
    auto stats=[&]{return out.status();};
    double longest=0.;
    auto request=[&](bool on){
        double t=now();
        out.update(on,t);
        longest=std::max(longest,now()-t);
        if(on)out.synth().publish({});
        else require(!stats().rendering,"A stale start reopened the gate");
    };
    wait([&]{return stats().ready;},"No output available for the silent test");
    require(!stats().rendering&&!stats().buffers&&!stats().starts,"Active on the title screen");
    std::cout<<"Graph prepared in "<<1.e3*(now()-t0)<<" ms, no active buffers.\n";
    for(int i=0;i<6;i++){
        auto first=stats();
        double begin=now();
        if(i==2)out.routeChanged();
        request(true);
        wait([&]{return stats().rendering&&stats().buffers>first.buffers;},"Output did not start");
        double initial=now()-begin;
        wait([&]{return stats().buffers>=first.buffers+8;},"Callback stopped");
        if(i==2)require(stats().connections>first.connections,"Format change while paused was ignored");
        if(i==3){
            auto live=stats();
            out.routeChanged();
            require(!stats().rendering,"A route change left the old callback active");
            for(int j=0;j<2048;j++)request(true);
            require(!stats().rendering||stats().connections>live.connections,"Previous graph still audible");
            wait([&]{return stats().connections>live.connections&&stats().buffers>=live.buffers+8;},
                 "No restart after configuration change");
            require(stats().starts==live.starts+1&&stats().connections==live.connections+1,
                    "Repeated updates queued additional route restarts");
        }
        if(i==4)for(int j=0;j<20;j++){request(false);request(true);}
        auto before=stats().pauses;
        request(false);
        wait([&]{return stats().pauses>before;},"Output did not pause");
        auto last=stats();
        std::this_thread::sleep_for(std::chrono::milliseconds(62));
        require(stats().buffers==last.buffers&&!stats().rendering,"Buffer published after pause");
        std::cout<<"Start "<<i+1<<" first callback "<<initial*1.e3<<" ms. Paused at "
                 <<last.buffers<<" buffers and "<<last.connections<<" connection(s).\n";
    }
    {
        Playback early;
        early.update(true,now());
        early.suspend();
        require(!early.status().rendering,"Lost an immediate suspension");
    }
    {
        Playback closing;
        closing.update(true,now());
    }
    require(!stats().failed&&stats().starts>=7&&stats().connections>=3,"Missed a route");
    std::cout<<"Longest foreground start or pause call "<<1.e3*longest<<" ms.\nPASS\n";
}
}
int main(){
    @autoreleasepool{
        try{std::cout<<std::fixed<<std::setprecision(3);test();return 0;}
        catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
}
