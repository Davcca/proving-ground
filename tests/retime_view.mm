#include "lane_driver.hpp"
#include "pilot.hpp"
#include "gamepad.hpp"
#include "draw.hpp"
#include <iostream>
#include <fstream>
#include <chrono>
using namespace pg;
using namespace pg::art;
namespace b=pg::builder;
using K=Key;
using B=PadKey;
void verify(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
int main(int argc,char** argv){
    @autoreleasepool{
        try{
            [NSApplication sharedApplication];
            fs::path dir=argc>1?argv[1]:"runs/retime-view";fs::create_directories(dir);
            int w=argc>2?atoi(argv[2]):1440,h=argc>3?atoi(argv[3]):810;
            std::ofstream out(dir/"report.md");
            out<<"# Moving an input from the scorecard\n\n";
            auto check=[&](bool ok,const char* why){verify(ok,why);out<<"- "<<why<<".\n"<<std::flush;};
            auto profile=dir/("test-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
            fs::create_directories(profile);
            Renderer render(MTLCreateSystemDefaultDevice(),"client/road.metal");
            auto ptr=std::make_unique<Pilot>(profile);
            auto& p=*ptr;auto& g=p.game;
            auto capture=[&](std::string name,std::optional<Camera> point={},bool hide=false){
                @autoreleasepool{
                    auto hash=g.shown().hash();
                    p.previous=sample(g.shown());p.rig.cut=true;
                    auto f=p.frame(double(w)/h);if(point)f.camera=*point;
                    if(hide)f.hideCar=true;
                    p.present(render,w,h);
                    auto pixels=render.capture(g,f,w,h);
                    if(!name.empty())pixels.png(dir/(name+".png"));
                    verify(hash==g.shown().hash(),"Drawing changed physics");
                    for(auto& hit:p.hits)
                        verify(hit.area.x>=-.1&&hit.area.y>=-.1&&hit.area.x+hit.area.w<=p.width+.1&&hit.area.y+hit.area.h<=p.height+.1,
                            "Mouse target outside view");
                    return pixels;
                }
            };
            namespace v=variation;
            using S=Screen;
            auto& ex=p.experiment;auto& sc=p.school;
            p.gamepad=true;
            Gamepad pad;PadState input;pad.apply(p,input);
            auto press=[&](B key){input[key]=true;pad.apply(p,input);input={};pad.apply(p,input);};
            auto wait=[&](){
                auto job=ex.job;
                verify(job&&job->finished.wait_for(std::chrono::seconds(90))==std::future_status::ready,"Experiment timed out");
                p.tick(0.);
                verify(ex.ready(),"Timing failed");
                return job;
            };
            auto click=[&](Click what,int index){
                for(auto& hit:p.hits)if(hit.kind==what&&hit.index==index){
                    auto r=hit.area;p.mouse(r.x+r.w*.5,r.y+r.h*.5,1);return;
                }
                throw std::runtime_error("Missing mouse hit");
            };
            press(B::Left);p.tap(K::Reverse);
            sc.start(p,2,1);
            for(int i=0;i<17400&&sc.racing();++i){
                auto u=b::demo::controls(g,17);u.power=u.brake=0.;
                p.step(u);
            }
            check(sc.phase==SlideSchool::Result&&sc.run.score.value==slide::Score::Quick,"Both plates caught");
            auto score=sc.run;
            auto best=sc.log.best;
            auto hash=g.car.hash();
            press(B::Right);
            check(sc.focus==1,"Choose the second kick");
            capture("scorecard");
            press(B::L3);
            int start=ex.source.timingFrom;
            check(p.screen==S::Repeat&&ex.request.factor==v::SteerTime&&ex.request.value==-100&&
                  start==g.playHead&&start>3000&&sc.phase==SlideSchool::Review,
                  "The trial starts 480 ms before the second kick");
            capture("steering");
            press(B::X);
            check(!ex.source.timingFrom,"X selects the full recording");
            press(B::X);
            check(ex.source.timingFrom==start,"X restores the local window");
            input.power=1.;pad.apply(p,input);input={};pad.apply(p,input);
            check(ex.request.value==-98,"Right trigger advances one 2 ms sample");
            input.brake=1.;pad.apply(p,input);input={};pad.apply(p,input);
            check(ex.request.value==-100,"Left trigger backs up one sample");
            press(B::Right);
            check(ex.request.value==-90,"D-pad changes five samples");
            press(B::Y);
            check(ex.request.value==-100,"Y restores the suggestion");
            press(B::A);
            auto job=wait();
            auto& r=job->result;
            check(r.firstChanged>=start&&r.a.firstPlate==4&&r.b.firstPlate==4&&
                  abs(r.a.initialMove-r.b.initialMove-.1)<.00101&&ex.kind(ex.tab)==14,
                  "Only the later steering changes and the values refer to that plate");
            capture("kick");
            press(B::A);
            check(p.screen==S::Replay&&ex.watching()&&ex.split&&p.plot.open&&p.plot.group==telemetry::Input&&
                  p.plot.span()==500&&g.playback==.25&&g.playHead==r.focus.tick&&g.playHead==job->original->playHead,
                  "Both cars open at peak command separation");
            capture("commands");
            auto onset=[&](const TracePlot& trace){
                for(auto& q:trace.lines[2])if(abs(q.y)>6.)return int(q.x);
                return -1;
            };
            auto now=onset(p.plot),old=onset(p.comparisonPlot);
            check(now>p.plot.from&&old<p.plot.to&&old-now==50,"Both steering onsets are on screen, exactly 50 ticks apart");
            press(B::X);capture("pair");
            press(B::B);press(B::B);press(B::B);
            check(sc.phase==SlideSchool::Result&&p.screen==S::School&&hash==g.car.hash()&&sc.run==score&&best==sc.log.best,
                  "Leaving both replays returns to the unchanged grade");
            capture("restored");
            click(Click::KeyAction,int(K::W));
            capture("mouse");
            click(Click::KeyAction,int(K::Space));
            check(p.screen==S::Repeat&&!ex.source.timingFrom,"Mouse chooses the entire recording");
            p.tap(K::Back);p.tap(K::Back);p.tap(K::Back);p.tap(K::Back);
            g.flags=Controls::Raw|Controls::Coast;
            g.restart(Mode::Free,Location::Straight,true,100);
            p.driveStart();
            for(int i=0;i<3300;i++){
                Driver u;u.analog=true;u.brake=i>=700;u.power=i<60?.07:0.;
                p.step(u);
            }
            p.tap(K::Replay);g.seek(470);
            p.tap(K::W);capture("controls");
            check(!ex.source.available(v::SteerTime)&&ex.source.available(v::PedalTime),"Constant steering omits the steering experiment");
            click(Click::Variable,v::PedalTime);
            p.tap(K::Space);p.tap(K::FrameNext);
            check(ex.source.timingFrom==470&&ex.request.value==-98,"Keyboard moves the pedals by whole samples");
            capture("pedals");
            p.tap(K::Accept);
            auto stop=wait();
            auto& a=stop->result.a;auto& b=stop->result.b;
            check(stop->result.firstChanged==651&&ex.tab==4&&ex.source.firstChange(v::PedalTime)==700&&
                  abs(a.appliedAt-1.400)<.00001&&abs(b.appliedAt-1.302)<.00001&&
                  a.beforeBrake>12.&&a.beforeBrake<13.&&a.beforeBrake-b.beforeBrake>2.65&&b.stop>34.,
                  "Brake timing follows each car and distance begins at the cursor");
            capture("braking");
            p.tap(K::Accept);capture("pedal-pair");
            p.tap(K::Back);p.tap(K::Back);
            check(p.screen==S::Replay&&!ex.watching()&&g.playHead==470&&!g.playing,"The original cursor remains at the requested tick");
            p.tap(K::Back);
            g.restart(Mode::Free,Location::Straight,true,40);
            p.driveStart();
            for(int i=0;i<3200;i++){
                Driver u;u.analog=true;
                u.steer=i>2344&&i<2510?.18:0.;
                u.brake=i>2510?.74:0.;
                p.step(u);
            }
            p.tap(K::Replay);g.seek(60);p.tap(K::W);
            ex.select(v::SteerTime);p.tap(K::Space);capture("late");
            check(ex.source.timingFrom==60&&ex.source.firstChange(v::SteerTime)==2345,
                  "A distant input anchors the preview after a long straight");
            p.tap(K::Back);g.seek(2790);p.tap(K::W);ex.select(v::PedalTime);p.tap(K::Space);
            check(!ex.source.timingFrom&&!ex.error.empty(),"A cursor beyond the last change gives a clear explanation");
            out<<"\nPASS\n";
            return 0;
        }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
}
