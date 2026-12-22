// Manual silent loopback. This tool never sends a nonzero sample.
#import <Foundation/Foundation.h>
#import <AppKit/AppKit.h>
#import <GameController/GameController.h>
#include "puck.hpp"
#include <iostream>
#include <iomanip>
#include <string_view>
using namespace pg::touch;
namespace {
bool playing(){
    return [NSRunningApplication runningApplicationsWithBundleIdentifier:@"local.pg.provingground"].count>0;
}
void wait(double dt){if(dt>0)CFRunLoopRunInMode(kCFRunLoopDefaultMode,dt,false);}
void report(const Status& live){
    auto& s=live.stats;
    std::cout<<std::fixed<<std::setprecision(3)<<"state "<<int(live.mode)<<" slots "<<s.slots<<" frames "<<s.inputs
        <<" start "<<s.starts<<" stop "<<s.stops<<" accepted "<<s.acks<<" rejected "<<s.rejected<<" ends "<<s.ends
        <<" stereo "<<s.packets<<" pad "<<s.tones<<" hi "<<s.high<<" low "<<s.low<<" over "<<s.overruns
        <<" lost "<<s.drops<<" late "<<s.late<<" err "<<s.writeErrors<<" code "<<std::hex<<s.lastError<<std::dec
        <<" avg_ms "<<s.averageWrite*1e3<<" max_ms "<<s.longestWrite*1e3<<" gap_ms "<<s.largestGap*1e3
        <<" period_ms "<<(s.lastWrite-s.firstWrite)*1000./std::max(1.,double(s.packets)-1.)
        <<" paired "<<s.paired<<" skipped "<<s.unpaired<<" lag_ms "<<s.meanAccentLag*1e3
        <<" shifted "<<s.shifted<<" shifted_mean_ms "<<s.meanShiftedLag*1e3
        <<" immediate_max_ms "<<s.maxImmediateLag*1e3
        <<" max_lag_ms "<<s.maxAccentLag*1e3<<" recovered "<<s.recovered
        <<" recovery_gap_ms "<<s.recoveryGap*1e3
        <<" openings "<<s.openings<<" first_to_third_ms "<<s.meanOpening*1e3
        <<" longest_opening_ms "<<s.maxOpening*1e3<<std::endl;
}
}
int main(int argc,char** argv){
    @autoreleasepool{
        if(playing()){std::cerr<<"Game open, skipping controller check\n";return 2;}
        int frames=argc>1?std::clamp(atoi(argv[1]),30,7200):480;
        bool interrupt=argc>2&&std::string_view(argv[2])=="--interrupt";
        (void)GCController.controllers;
        Puck link(interrupt?Puck::Output::SilentGapCheck:Puck::Output::SilentCheck);
        for(int i=0;i<100&&!link.status().direct();i++)wait(.018);
        auto state=link.status();
        report(state);
        if(!state.direct()){std::cerr<<"No single active Steam Controller USB interface\n";return 2;}
        double start=CFAbsoluteTimeGetCurrent();
        uint64_t expected=0,stale=0,fallback=0;
        for(int i=0;i<frames;i++){
            if(!(i%12)&&playing()){link.stop();return 2;}
            int t=i%480;
            auto scene=exercise(t/60.,(t-1)/60.);
            scene.scale({});
            for(auto& pedal:scene.pedals)if(pedal)++expected;
            link.play(scene);
            wait(start+(i+1)/60.-CFAbsoluteTimeGetCurrent());
            auto status=link.status();
            if(!status.hasAxes())++stale;
            if(status.mode==Mode::Fallback)++fallback;
            if(i%120==119)report(link.status());
        }
        link.stop();
        wait(.18);
        auto after=link.status();
        report(after);
        auto& m=after.stats;
        std::cout<<"Stale input frames "<<stale<<", fallback frames "<<fallback<<'\n';
        if(!m.packets||m.acks<2||m.writeErrors||m.rejected||m.overruns||after.mode!=Mode::Ready||m.stops!=m.starts)return 1;
        if(interrupt){
            if(m.drops!=1||m.recovered!=1||m.recoveryGap>.15||m.packets<=120||fallback||stale)return 1;
        }else if(m.drops||stale||fallback)return 1;
        if(!state.wired&&m.openings!=m.starts)return 1;
        // Count scheduled taps, so changing the cadence in the preview
        // doesn't invalidate the transport check. Late accents must be
        // skipped once the measured timing window has passed.
        std::cout<<"Requested "<<expected<<" accents, paired "<<m.paired<<", skipped "<<m.unpaired<<'\n';
        std::cout<<"Timed accents "<<m.shaped<<", offset ms mean "<<m.meanShapedLag*1000
                 <<", max "<<m.maxShapedLag*1000<<", postponed "<<m.postponed<<", expired "<<m.expired<<'\n';
        std::cout<<"Front accents "<<m.wheelPaired<<", shifted "<<m.wheelShifted<<", skipped "<<m.wheelSkipped
                 <<", delay ms avg "<<m.meanWheelLag*1000<<", max "<<m.maxWheelLag*1000<<'\n';
        if(frames>=480&&(!m.wheelPaired||m.maxWheelLag>triton::Accent::latest(true)||
                         (state.wired&&m.wheelShifted)))return 1;
        if(frames>=480&&(!expected||m.paired*100<expected*95||m.paired+m.unpaired>expected||
                         m.maxImmediateLag>triton::Accent::latest(false)||
                         m.maxAccentLag>triton::Accent::latest(true)||
                         (state.wired?m.shifted!=0:m.shifted*10<expected*9)))return 1;
        // Repeat a short scene, then withhold host updates, as if a
        // window operation stalled before it could deliver focus loss.
        for(int i=0;i<27;i++){link.play(exercise(4.+i/60.,4.+(i-1)/60.));wait(1./60.);}
        wait(.18);
        auto stalled=link.status();report(stalled);
        if(stalled.mode!=Mode::Ready||stalled.stats.stops!=m.stops+1||stalled.stats.starts!=m.starts+1)return 1;
        std::cout<<"Silent transport, explicit stop and watchdog pass\n";
    }
}
