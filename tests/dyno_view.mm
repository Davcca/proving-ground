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
            fs::path dir=argc>1?argv[1]:"runs/dyno-view";fs::create_directories(dir);
            int w=argc>2?atoi(argv[2]):1440,h=argc>3?atoi(argv[3]):810;
            std::ofstream out(dir/"report.md");
            out<<"# Dynamometer controls\n\n";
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
            auto setup=g.setup;auto hash=g.car.hash();
            p.gamepad=true;
            Gamepad pad;PadState input;pad.apply(p,input);
            auto press=[&](B key){input[key]=true;pad.apply(p,input);input={};pad.apply(p,input);};
            press(B::Options);press(B::RB);press(B::Up);press(B::Up);
            check(p.drivetrainRow(),"Driveline controls on the Assists page");
            capture("driveline");
            press(B::Y);
            check(bool(p.rollingRoad),"Y opens the dynamometer");
            auto& bench=*p.rollingRoad;
            capture("sweep");
            auto advance=[&](int count){for(int i=0;i<count&&bench.running;i++)p.tick(.02);};
            press(B::A);advance(200);capture("pull");
            check(bench.running&&bench.run->ticks()==2000&&p.needsHeartbeat()&&bench.run->rig.speed>26.,
                "Power sweep turns all four belts and keeps the controller active");
            press(B::A);
            auto count=bench.run->ticks();
            press(B::Left);p.tick(.1);
            check(!bench.running&&bench.run->ticks()==count&&bench.at==count-51&&!p.needsHeartbeat(),
                "Pause holds the drums and Left moves the chart back 100 ms");
            p.tap(K::FrameNext);
            check(bench.at==count-50,"Keyboard seeks one reading at a time");
            press(B::A);advance(1600);
            check(bench.run->done()&&bench.run->stats.first100>0&&!p.benchRunning(),"Automatic braking and end of sweep");
            capture("result");
            press(B::L3);
            check(bench.at==bench.run->stats.topWheel,"L3 finds peak belt power");
            capture("peak");
            press(B::X);
            check(bench.pinned&&bench.pinned->samples.size()>8000&&!bench.run->ticks(),"Pin preserves the full sweep");
            for(int i=0;i<5;i++)press(B::Down);
            for(int i=0;i<5;i++)press(B::Right);
            check(bench.options.charge==5,"Charge cycles through full to 5%");
            capture("pin");
            press(B::A);advance(1500);
            check(bench.run->done()&&bench.run->stats.first100>bench.pinned->stats.first100+1200,
                "Low charge costs over 2.4 seconds to 100 on the stand");
            capture("compare");
            for(int i=0;i<PowerBench::Pages;i++){
                press(B::RB);capture(i==0?"speed":i==5?"battery":"");
            }
            press(B::LB);
            check(bench.page==PowerBench::Curve&&bench.run->crossed()==149&&bench.pinned->crossed()==160,
                "The first-crossing curve ends at the highest whole speed actually reached");
            bench.pick(p,100./bench.span());
            check(bench.at+1==bench.run->stats.first100,"Pick 100 km/h to read the first crossing");
            capture("curve");
            press(B::Left);press(B::Down);
            check(bench.at==bench.run->crossing[89],"Arrow keys move a speed point or ten");
            press(B::LB);capture("torque");
            p.tap(K::Export);
            verify(bench.writing.valid(),"Export launched");
            bench.writing.wait();p.tick(.01);
            check(fs::file_size(profile/bench.file)>100000,"CSV in the private profile");
            press(B::Y);press(B::X);
            check(!bench.pinned&&!bench.run->ticks(),"Reset then X removes the pinned curve");
            press(B::Left);
            for(int i=0;i<5;i++)press(B::Up);
            press(B::Right);press(B::A);
            input.power=.55;pad.apply(p,input);advance(80);
            check(bench.run->samples.back().power>.4&&bench.run->samples.back().power<.7&&bench.run->rig.speed>3.,
                "A partly pressed trigger drives the manual stand");
            capture("manual");
            p.focus(false);p.tick(.1);p.focus(true);count=bench.run->ticks();p.tick(.1);
            check(!p.benchRunning()&&bench.run->ticks()==count,"Losing focus stops the run until resumed");
            p.tap(K::Reset);p.tap(K::Reset);p.tap(K::Right);
            p.tap(K::Down);
            check(bench.selected==PowerBench::Mass,"Changing grades and targets are locked in the pedal challenge");
            p.tap(K::Up);p.tap(K::Accept);
            p.key(K::W);advance(190);p.key(K::W,false);
            p.padGuide=false;
            capture("hold");
            check(bench.run->holdAt()>0&&bench.run->samples.back().power==1.,"Keyboard starts the 20 second round");
            advance(1100);capture("scored");
            check(bench.run->stats.inBand+bench.run->stats.miss==dyno::Run::holdTicks,"Each reading in the round is scored once");
            p.tap(K::Back);
            check(!p.rollingRoad&&p.drivetrainRow()&&g.setup==setup&&g.car.hash()==hash&&g.run.size()==0,
                "Return to the original car, configuration and recording");
            fs::remove_all(profile);
            std::cout<<"Dynamometer menu checks passed\n";
        }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
    return 0;
}
