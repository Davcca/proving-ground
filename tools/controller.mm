// Optional Mac hardware check. There are no calls to a non-muted output
// path and no writes to the driver's preferences, replays or game state.
#include "pilot.hpp"
#include "tactile.hpp"
#include "gamepad.hpp"
#include <iostream>
using namespace pg;
using namespace pg::art;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
void wait(double dt){if(dt>0)CFRunLoopRunInMode(kCFRunLoopDefaultMode,dt,false);}
bool playing(){
    for(NSRunningApplication* app in [NSRunningApplication runningApplicationsWithBundleIdentifier:@"local.pg.provingground"])
        if(!app.terminated)return true;
    return false;
}
}
int main(int argc,char** argv){
    @autoreleasepool{
        [NSApplication sharedApplication];
        fs::path dir=argc>1?argv[1]:"runs/pad-ui";fs::create_directories(dir);
        try{
            Tactile io(touch::Puck::Output::SilentCheck);
            auto pilot=std::make_unique<Pilot>();auto& p=*pilot;
            p.config.mute=true;
            GCController* controller=nil;
            for(int i=0;i<80&&!controller;i++){
                for(GCController* gc in GCController.controllers)
                    if(gc.extendedGamepad&&[gc.vendorName localizedCaseInsensitiveContainsString:@"Steam Controller"])controller=gc;
                wait(.015);
            }
            if(!controller){std::cout<<"Steam Controller not detected\n";return 2;}
            p.controller=controller.vendorName.UTF8String;p.gamepad=true;
            io.bind(controller);
            for(int i=0;i<80&&!io.status().direct();i++)wait(.02);
            require(io.status().direct(),"No Steam Controller slot");
            auto profile=controller.extendedGamepad;
            std::cout<<p.controller<<", "<<io.status().stats.slots<<" interfaces"
                <<", Options "<<(profile.buttonOptions!=nil)<<", Menu "<<(profile.buttonMenu!=nil)
                <<", L3 "<<(profile.leftThumbstickButton!=nil)<<", R3 "<<(profile.rightThumbstickButton!=nil)<<'\n';
            // A PNG encode on the main thread can outlast the output
            // watchdog. Hold the small set of raw frames until focus
            // loss has stopped the device. Timing runs omit rendering.
            bool timing=argc>2&&std::string(argv[2])=="--timing";
            std::unique_ptr<Renderer> renderer;
            std::vector<std::pair<std::string,Bitmap>> captures;
            double longestCapture=0.;
            if(!timing)renderer=std::make_unique<Renderer>(MTLCreateSystemDefaultDevice(),"client/road.metal");
            auto view=[&](std::string title){
                if(!renderer)return;
                @autoreleasepool{
                    double start=CFAbsoluteTimeGetCurrent();
                    auto frame=p.frame(16./9.);
                    p.present(*renderer,1440,810);
                    captures.emplace_back(title,renderer->capture(p.game,frame,1440,810));
                    longestCapture=std::max(longestCapture,CFAbsoluteTimeGetCurrent()-start);
                }
            };
            // The input sent to the preview is synthetic. The Puck
            // supplies the real transport, feedback flags and timing.
            int pedal=-1,frames=0,covered=0;
            double steer=0.;
            double oldest=0.;
            Gamepad pad;
            using B=PadKey;
            auto press=[&](B button){
                PadState sample;
                pad.apply(p,sample);
                sample[button]=true;pad.apply(p,sample);
                sample[button]=false;pad.apply(p,sample);
            };
            auto update=[&](){
                if(playing()){io.stop();throw std::runtime_error("Game in use, ending silent controller check");}
                PadState input;
                input.brake=pedal==0;input.power=pedal==1;
                pad.apply(p,input);
                io.read(p);
                if(p.screen==Screen::Drive){
                    p.device.analog=true;
                    frames++;
                    if(auto last=p.axes.at(0.)){
                        oldest=std::max(oldest,p.axes.readAt-last->when);
                        if(p.axes.at(.016))covered++;
                    }
                }
                if(pedal>=0){
                    // This exercise substitutes recorded commands only
                    // after verifying the receiver's history above.
                    p.axes.readAt=0.;
                    p.device.brake=pedal==0;
                    p.device.power=pedal==1;
                    p.device.steer=steer;
                }
                p.tick(1./60.);io.run(p,p.live());
            };
            auto run=[&](int n){
                auto time=CFAbsoluteTimeGetCurrent();
                for(int i=0;i<n;++i){
                    update();
                    wait(time+(i+1)/60.-CFAbsoluteTimeGetCurrent());
                }
            };
            press(B::Options);
            press(B::X);io.read(p);
            require(p.screen==Screen::Settings&&p.page==3&&p.feel.steam&&p.feel.routes==4,"Wrong feedback route");
            view("haptics");
            if(playing()){std::cout<<"Gameplay in progress, no actuator test\n";return 2;}
            press(B::X);run(36);
            require(io.status().mode==touch::Mode::Running,"Mode while in settings");
            view("check-grips");
            run(36);view("check-touch");
            run(46);
            press(B::X);run(7);
            require(io.status().mode==touch::Mode::Ready,"settings test cancelled");
            auto intact=p.game.car.hash();
            for(int side:{0,1}){
                auto initial=io.status().stats;
                pedal=side;run(62);
                auto ticks=p.feel.trial.ticks;
                bool start=p.config.tactile.crisp;
                press(B::R3);run(74);
                require(start!=p.config.tactile.crisp&&p.feel.trial.ticks>ticks,"profile change interrupted pedal");
                require(p.feel.trial.side==side&&io.status().mode==touch::Mode::Running,"pedal test inactive");
                view(side?"ice-launch":"wet-stop");
                run(100);
                auto now=io.status().stats;
                require(p.feel.trial.complete()&&now.paired>=initial.paired+(side?36:16),"missing pedal cues");
                const auto& flags=p.feel.trial.pulse;
                auto cues=std::count(flags.begin(),flags.end(),true);
                auto grip=now.testStroke[side].count-initial.testStroke[side].count;
                auto crisp=now.testStroke[side].crisp-initial.testStroke[side].crisp;
                std::cout<<(side?"Ice launch":"Wet stop")<<", km/h "<<p.feel.trial.speed*3.6
                         <<", cues "<<cues<<", paired "<<now.paired-initial.paired
                         <<", Crisp "<<crisp<<", Classic "<<grip-crisp
                         <<", skipped "<<now.unpaired-initial.unpaired<<std::endl;
                if(timing){
                    require(cues==(side?48:20),"pedal intervention changed");
                    require(crisp>0&&crisp<grip&&grip==uint64_t(cues),"grip profile switch");
                    require(now.paired-initial.paired+now.unpaired-initial.unpaired==uint64_t(cues),
                            "pedal cues missing from the stream");
                }
                pedal=2;run(28);
                require(p.feel.trial.side<0&&io.status().mode==touch::Mode::Ready,"pedal test did not stop");
            }
            bool complete=true;
            for(int side:{0,1}){
                auto initial=io.status().stats;
                pedal=side;steer=-1.;run(52);
                require(p.feel.trial.rack<-.99999,"right stop in preview");
                steer=1.;run(58);
                require(p.feel.trial.rack>.99999,"left stop in preview");
                view(side?"throttle-and-steering":"brake-and-steering");
                steer=-1.;run(57);
                require(p.feel.trial.rack<-.99999,"return to right stop in preview");
                steer=1.;run(70);
                require(p.feel.trial.rack>.99999&&p.feel.trial.complete(),"final preview stop");
                auto now=io.status().stats;
                const auto& flags=p.feel.trial.pulse;
                auto cues=std::count(flags.begin(),flags.end(),true);
                auto left=now.testLock[0]-initial.testLock[0],right=now.testLock[1]-initial.testLock[1];
                auto strokes=now.testStroke[side].count-initial.testStroke[side].count;
                std::cout<<(side?"Ice":"Wet")<<" turns, locks L/R "<<left<<"/"<<right
                         <<", wheel accents "<<now.wheelPaired-initial.wheelPaired
                         <<", requested "<<cues<<", received "<<now.testStroke[side].received-initial.testStroke[side].received
                         <<", grips "<<strokes<<", paired "<<now.paired-initial.paired
                         <<", held one packet "<<now.testStroke[side].deferred-initial.testStroke[side].deferred
                         <<", last suppressed at "<<now.testStroke[side].suppressedAt*.25<<" ms"
                         <<", skipped "<<now.unpaired-initial.unpaired<<std::endl;
                if(timing){
                    require(left==2&&right==2,"missing lock in the output stream");
                    complete&=strokes==uint64_t(cues)&&strokes>0;
                    require(now.paired-initial.paired+now.unpaired-initial.unpaired==strokes,"missing pedal accent");
                }
                pedal=2;steer=0.;run(28);
                require(p.feel.trial.side<0&&io.status().mode==touch::Mode::Ready,"corner test did not stop");
            }
            if(p.feel.sensor){
                auto before=io.status().stats;
                press(B::L3);run(4);
                require(p.feel.check.phase==touch::GripResult::Phase::Ready&&io.status().mode==touch::Mode::Ready,
                        "opening grip comparison wrote to the controller");
                press(B::X);run(41);
                require(p.feel.check.running(),"no comparison");
                press(B::X);run(8);
                require(!p.feel.check.running()&&io.status().mode==touch::Mode::Ready,"comparison did not cancel");
                before=io.status().stats;
                press(B::X);run(454);
                auto& check=p.feel.check;
                require(check.phase==touch::GripResult::Phase::Complete&&check.count==touch::GripResult::total,
                        "incomplete silent comparison");
                auto after=io.status().stats;
                for(int s=0;s<2;s++){
                    require(after.testStroke[s].count-before.testStroke[s].count==12,"missing comparison event");
                    require(after.testStroke[s].crisp-before.testStroke[s].crisp==6,"uneven profiles");
                    require(!check.hands[s].usable(),"silent commands measured as real clicks");
                }
                std::cout<<"Grip comparison, "<<check.count<<" scheduled silent strokes, "
                         <<check.hands[0].accepted<<"/"<<check.hands[1].accepted<<" clean pairs"<<std::endl;
                press(B::B);run(8);
                require(!p.feel.check.open()&&p.screen==Screen::Settings,"grip check exit");
            }
            press(B::Down);press(B::Down);run(5);
            require(p.cursor==touch::Tires&&p.feel.trial.tires,"wrong tire trial row");
            view("tire-guide");
            for(int side:{0,1}){
                pedal=side;
                auto before=io.status().stats;
                run(163);
                auto after=io.status().stats;
                auto span=p.feel.trial.slip;
                require(p.feel.trial.condition==(side?touch::TireReadout::Spin:touch::TireReadout::Front),
                        "wrong tire state on the controller preview");
                require(p.feel.trial.side==side&&p.feel.trial.tires&&span>(side?35.:1.8)&&
                        io.status().mode==touch::Mode::Running&&after.packets>before.packets+50,
                        "no tire output in setup");
                require(after.testStroke[side].count==before.testStroke[side].count,"false pedal event in tire test");
                std::cout<<(side?"Wheelspin":"Dry corner")<<" preview, "<<span<<" m/s, "
                         <<after.packets-before.packets<<" samples of stereo output, "
                         <<after.tones-before.tones<<" trackpad commands"<<std::endl;
                view(side?"tire-spin":"tire-corner");
                pedal=2;run(28);
                require(p.feel.trial.side<0&&io.status().mode==touch::Mode::Ready,"tire trial did not stop");
            }
            require(p.game.car.hash()==intact,"pedal test changed live vehicle");
            require(complete,"intervention missing while steering");
            press(B::B);
            for(int side:{0,1}){
                p.launch(pg::Mode::Free,side?Location::Ice:Location::Wet,!side);
                p.config.view=1;
                p.usingPad=true;
                pedal=side;steer=side?-1.:0.;
                press(B::L3);run(44);
                if(side)steer=1.;
                press(B::R3);run(47);
                require(p.monitor&&p.monitor->native&&p.monitor->silent,"missing silent USB display");
                auto& trace=p.monitor->trace;
                int active=0,unexpected=0,total=0,dots=0;
                bool crisp=false,classic=false;
                for(auto& col:trace.plot())if(col.at){
                    active+=col.side[side].pedal!=touch::Cue::None;
                    unexpected+=col.side[1-side].pedal!=touch::Cue::None;
                    dots+=col.side[side].pad;
                    total+=col.side[side].high>0.f||col.side[side].low<0.f;
                    crisp|=col.crisp;classic|=!col.crisp;
                }
                auto& a=p.game.car.state;
                std::cout<<(side?"Ice":"Wet")<<" monitor, records "<<trace.size<<", nonzero bins "<<total
                         <<", pedal starts "<<active<<", opposite starts "<<unexpected<<", pad bins "<<dots
                         <<", intervention "<<p.feel.pickup.demand(side)<<", rack "<<a.rack.travel/spec::rackLimit
                         <<", both profiles "<<(crisp&&classic)<<std::endl;
                require(active>=5&&total>=80&&dots>=3&&!unexpected&&crisp&&classic,"USB monitor missed pedal data");
                require((side?a.inputs.power:a.inputs.brake)==1.&&(!side||a.rack.travel>.99999*spec::rackLimit),
                        "profile switch changed the driving input");
                view(side?"live-ice":"live-brake");
                press(B::L3);
                require(!p.monitor,"trace retained after close");
                press(B::Menu);run(9);
            }
            {
                auto flags=p.game.flags;
                p.game.flags|=Controls::NoTC;
                p.launch(pg::Mode::Free,Location::Ice,false);
                p.usingPad=true;pedal=1;steer=0.;
                press(B::L3);run(106);
                require(p.monitor&&p.monitor->native&&p.monitor->silent,"missing wheelspin display");
                int occupied[2]{},actions=0,dots=0;
                for(auto& col:p.monitor->trace.plot())if(col.at){
                    for(int i=0;i<2;++i){
                        auto& h=col.side[i];
                        occupied[i]+=h.high>.17||h.low<-.17;
                        actions+=h.pedal>=touch::Cue::Dump;
                        dots+=h.pad;
                    }
                }
                require(!p.game.car.state.inputs.enabled(Controls::NoTC)&&!p.feel.pickup.demand(1),
                        "missing TC off flag");
                std::cout<<"TC off at full RT, left/right active bins "<<occupied[0]<<"/"<<occupied[1]
                         <<", trackpads "<<dots<<", pedal interventions "<<actions<<std::endl;
                require(occupied[0]>28&&occupied[1]>28&&dots>8&&!actions,"wheelspin missing from the Puck path");
                view("live-spin");press(B::L3);press(B::Menu);run(9);
                p.game.flags=flags;
            }
            pedal=-1;steer=0.;
            p.launch(pg::Mode::Free,Location::Curb,true);
            p.usingPad=true;
            run(92);
            auto road=io.status();
            std::cout<<"Driving mode "<<int(road.mode)<<", live "<<p.feel.live<<", stereo "<<road.stats.packets
                     <<", starts "<<road.stats.starts<<", stops "<<road.stats.stops<<", drops "<<road.stats.drops<<std::endl;
            require(io.status().mode==touch::Mode::Running&&p.feel.live,"driving with sound muted");
            view("curb");
            press(B::Menu);run(9);require(io.status().mode==touch::Mode::Ready,"pause stops the motors");
            press(B::B);p.usingPad=true;run(17);
            p.focus(false);io.stop();wait(.12);
            std::cout<<"Input history at both ends of the frame "<<covered<<"/"<<frames
                     <<", oldest last sample "<<oldest*1000.<<" ms\n";
            auto state=io.status();
            auto& m=state.stats;
            std::cout<<"inputs "<<m.inputs<<", starts "<<m.starts<<", stops "<<m.stops<<", accepted "<<m.acks<<", ended "<<m.ends
                <<", stereo "<<m.packets<<", pad "<<m.tones<<", errors "<<m.writeErrors<<", rejected "<<m.rejected<<", drops "
                <<m.drops<<", over "<<m.overruns<<", avg write ms "<<m.averageWrite*1e3<<std::endl;
            std::cout<<"Timed pad strikes "<<m.shaped<<", mean offset "<<m.meanShapedLag*1e3
                     <<" ms, longest "<<m.maxShapedLag*1e3<<" ms, postponed "<<m.postponed
                     <<", expired "<<m.expired<<", buffer low/high "<<m.low<<"/"<<m.high<<std::endl;
            std::cout<<"Longest write "<<m.longestWrite*1e3<<" ms, stereo gap "<<m.largestGap*1e3
                     <<" ms, recovered "<<m.recovered<<", recovery gap "<<m.recoveryGap*1e3<<" ms"<<std::endl;
            if(!captures.empty()){
                std::cout<<captures.size()<<" images, longest capture "<<longestCapture*1000.<<" ms"<<std::endl;
                for(auto& [name,frame]:captures)@autoreleasepool{frame.png(dir/(name+".png"));}
            }
            require(covered==frames&&frames>100,"incomplete report history");
            require(!p.axes.readAt&&p.commands.empty(),"stale control after focus loss");
            if(timing&&!state.wired)
                require(m.shaped>40&&m.meanShapedLag>=2.5*touch::triton::period&&
                        m.maxShapedLag<=touch::triton::Accent::latest(true),"pad and grip alignment");
            require(state.mode==touch::Mode::Ready&&m.starts>=3&&m.stops==m.starts,"stream active after focus loss");
            require(!m.drops,"unexpected receiver stop during playback");
            require(m.acks==m.starts*2&&m.ends==m.acks,"incomplete start or stop acknowledgements");
            require(!m.rejected&&!m.writeErrors&&!m.overruns&&m.packets>150&&m.tones>2,"output errors");
            std::cout<<"PASS\n";
        }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
}
