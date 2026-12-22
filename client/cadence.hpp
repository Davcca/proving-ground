#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <mutex>

namespace pg::art {
// A request for the earliest presentation in Metal's host time domain.
// Work never waits on the CPU. Input, tire feedback and the simulation
// still sample the actual clock. The off-screen renderer never uses this.
struct Cadence {
    double next=0.,interval=0.;
    double request(double now,int target,int hz,bool timed){
        if(!timed||target<=0||hz<=0){*this={};return 0.;}
        // MTKView usually picks the nearest whole number of refreshes.
        // On a variable-rate screen follow the callbacks, resynchronizing
        // after any large phase error, skipped draw or monitor switch.
        double step=std::max(1.,std::round(double(hz)/target))/hz;
        const double phase=now-next;
        if(!next||step!=interval||std::abs(phase)>std::min(.0055,.33*step))next=now;
        else next+=std::clamp(.15*phase,-.00009,.00009);
        interval=step;
        // Limit the hold at 30 Hz and on a slow screen. At 120 Hz
        // budget less than one requested frame, even on a 60 Hz panel.
        const double lead=std::min({.0145,.85*step,.87/target});
        const double when=std::clamp(next+lead,now,now+std::min(.017,1./target));
        next+=step;
        return when;
    }
};

// Read by the UI. Late frames remain in the distribution. A timestamp of
// zero (drawable never shown) cannot contribute a made-up short interval.
struct DisplayReading {
    double fps=0.,p95=0.,medianAge=0.;
    static constexpr int bars=54;
    std::array<double,bars> ms{};
    int count=0;
};
class DisplayHistory {
    std::mutex guard;
    struct Entry { double ms,age; };
    static constexpr int length=120;
    std::array<Entry,length> entries{};
    double previous=0.;
    int pos=0,used=0;
public:
    void finish(double sample,double displayed){
        if(!(sample>0.&&displayed>=sample&&std::isfinite(displayed)))return;
        std::lock_guard lock(guard);
        if(displayed<=previous)return;
        if(previous){
            entries[pos]={(displayed-previous)*1000.,(displayed-sample)*1000.};
            pos=(pos+1)%length;used=std::min(length,used+1);
        }
        previous=displayed;
    }
    DisplayReading read(double now){
        std::array<Entry,length> saved;
        int n,first;
        {
            std::lock_guard lock(guard);
            if(used<10||now-previous>.35)return {};
            saved=entries;n=used;first=(pos+length-used)%length;
        }
        DisplayReading result;
        std::array<double,length> times{},age{};
        double total=0.;
        for(int i=0;i<n;++i){
            auto e=saved[(first+i)%length];
            times[i]=e.ms;age[i]=e.age;total+=e.ms;
            if(i>=n-result.bars)result.ms[result.count++]=e.ms;
        }
        std::sort(times.begin(),times.begin()+n);
        std::sort(age.begin(),age.begin()+n);
        result.fps=n*1000./total;
        result.p95=times[int((n-1)*.95)];
        result.medianAge=age[(n-1)/2];
        return result;
    }
};
}
