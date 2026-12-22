#include "circuit_view.hpp"
#include "gamepad.hpp"
#include <iostream>
#include <fstream>
#include <chrono>
#include <stdexcept>
using namespace pg;
using namespace pg::art;
using K=Key;
using B=PadKey;
using S=Screen;
namespace {
void require(bool ok,std::string what){
    if(!ok)throw std::runtime_error(std::move(what));
}
}
int main(int argc,char** argv){
    @autoreleasepool{
        try{
            [NSApplication sharedApplication];
            fs::path dir=argc>1?argv[1]:"runs/circuit-view";
            fs::create_directories(dir);
            int w=argc>2?atoi(argv[2]):1440,h=argc>3?atoi(argv[3]):810;
            std::ofstream out(dir/"report.md");
            out<<"# Circuit menus, controls and pace display\n\n";
            auto check=[&](bool ok,const char* why){require(ok,why);out<<"- "<<why<<".\n";out.flush();};
            auto profile=dir/("test-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
            auto ptr=std::make_unique<Pilot>(profile);
            auto& p=*ptr;auto& g=p.game;
            Renderer render(MTLCreateSystemDefaultDevice(),"client/road.metal");
            auto capture=[&](std::string title,int width=0,int height=0){
                @autoreleasepool{
                    int x=width?width:w,y=height?height:h;
                    auto hash=g.shown().hash();
                    auto f=p.frame(double(x)/y);
                    p.present(render,x,y);
                    auto pixels=render.capture(g,f,x,y);
                    pixels.png(dir/(title+".png"));
                    require(hash==g.shown().hash(),"Drawing changed physics");
                    for(auto& hit:p.hits)
                        require(hit.area.x>=-.1&&hit.area.y>=-.1&&hit.area.x+hit.area.w<=p.width+.1&&hit.area.y+hit.area.h<=p.height+.1,
                            "Off-screen mouse target in "+title+" id "+std::to_string(hit.index));
                }
            };
            auto click=[&](Click what,int index){
                for(auto& hit:p.hits)if(hit.kind==what&&hit.index==index){
                    auto r=hit.area;p.mouse(r.x+r.w*.5,r.y+r.h*.5,1);p.release();return;
                }
                throw std::runtime_error("Missing mouse target "+std::to_string(int(what))+" id "+std::to_string(index));
            };
            Gamepad pad;PadState input;pad.apply(p,input);
            auto press=[&](B k){input[k]=true;pad.apply(p,input);input[k]=false;pad.apply(p,input);};
            auto drive=[&](double v){for(int i=0;i<100000&&p.screen==S::Drive;i++)p.step(follow(g.car,v));};
            p.tick(.016);p.tap(K::Events);
            check(p.screen==S::Events&&!p.book&&p.cursor==0,"Timed circuit opens on the Classic page");
            capture("brief");
            p.tap(K::Accept);
            check(p.screen==S::Drive&&g.mode==Mode::Lap&&!g.drill,"Select timed circuit with Return");
            capture("start");
            drive(31.);
            check(g.progress.result.valid&&g.progress.result.ended&&p.screen==S::Result&&p.rowCount()==5,"Solve a 24-gate lap through the player input path");
            auto finish=g.car.hash();
            capture("finish");
            p.tap(K::Left);p.tap(K::PaintPlus);
            check(p.lapSelection==circuit::Section{16,4}&&p.cursor==2,"Arrow and bracket choose four gates");
            capture("four",1024,768);
            click(Click::Section,8008);
            check(p.lapSelection==circuit::Section{8,8},"Click the second sector to select eight gates");
            capture("sector");click(Click::Section,8017);
            check(p.lapSelection==circuit::Section{16,8},"Selecting a bar highlights its whole section");
            p.gamepad=true;
            press(B::RB);press(B::RB);press(B::Left);
            check(p.lapSelection==circuit::Section{15,1},"Use bumpers to select individual gates and D-pad to move");
            capture("single",1920,816);
            input.power=.83;press(B::A);
            auto gate=g.car.hash();
            for(int i=0;i<25;i++)p.step(p.device);
            check(p.awaitingStart()&&g.timing.staged&&p.releasePedals&&g.drill&&p.screen==S::Drive&&!g.run.size()&&gate==g.car.hash(),
                  "A held pedal cannot launch the new attempt while selecting it");
            capture("held");
            input.power=0;pad.apply(p,input);p.step(p.device);
            check(g.timing.staged&&!p.releasePedals,"Pedals rearm at rest");
            capture("staged",1024,768);
            press(B::A);p.step(p.device);
            check(!p.awaitingStart()&&!g.timing.staged&&g.progress.running&&g.progress.ticks==1&&!p.carActions,
                  "A fresh A press starts in motion without adding power or opening the car menu");
            press(B::Y);
            check(g.timing.staged&&gate==g.car.hash(),"Y resets the original moving car at the gate");
            press(B::Menu);
            capture("pause");
            p.row(6);
            check(!g.drill&&p.screen==S::Result&&p.cursor==2&&g.car.hash()==finish&&p.lapSelection==circuit::Section{15,1},
                  "From pause, restore the full lap and the selected start");
            press(B::LB);press(B::LB);
            check(p.lapSelection==circuit::Section{8,8},"Expand selection back to a sector");
            press(B::A);press(B::A);
            int steps=0;
            while(p.screen==S::Drive&&steps<40000){
                p.step(follow(g.car,35.));
                if(++steps==1900)capture("pace");
                if(g.progress.gate==11&&g.timing.actual[10].ticks+500==g.progress.ticks)capture("split");
            }
            check(p.screen==S::Result&&g.drill&&g.progress.result.ended&&g.progress.result.valid&&p.rowCount()==4,
                  "End at gate 16 on the same lap without driving the rest");
            auto end=g.car.hash();
            capture("result");
            press(B::Left);press(B::LB);
            check(p.marker==88,"D-pad and bumpers move the comparison along the road");
            capture("chart",1024,768);
            click(Click::Section,1045);
            check(p.marker==45&&g.car.hash()==end,"Click a track distance without changing either car");
            capture("cursor");
            press(B::Down);press(B::A);
            check(p.screen==S::Replay&&g.reviewing&&g.drill,"Replay the selected section");
            press(B::B);
            check(p.screen==S::Result&&!g.reviewing&&g.car.hash()==end,"Return from replay to section results");
            press(B::B);
            check(p.screen==S::Result&&!g.drill&&g.car.hash()==finish,"Back restores the full lap");
            p.tap(K::Reset);
            check(!g.timing.path.empty()&&g.sections.empty()&&p.screen==S::Drive,"Retry a full lap against the previous record");
            for(int i=0;i<13450;i++)p.step(follow(g.car,35.));
            capture("lap-pace");
            drive(35.);
            check(p.screen==S::Result&&g.progress.result.newBest&&g.progress.result.valid,"Second lap beats first");
            capture("gains");
            p.tap(K::Reset);
            for(int i=0;i<7000&&p.screen==S::Drive;i++)p.step({-.84,1});
            check(!g.progress.result.valid&&p.screen==S::Result,"Leaving the course ends a lap");
            p.tap(K::Right);p.tap(K::Accept);
            check(p.screen==S::Result&&!g.drill,"An unreached start leaves the result intact");
            capture("outside");
            p.tap(K::Left);p.tap(K::Accept);
            check(g.timing.staged&&g.drill&&g.best.empty(),"Revisit an unfinished sector");
            p.tap(K::Accept);p.step({});
            check(g.progress.ticks==1,"Return key starts a fresh attempt");
            p.tap(K::Reset);
            p.step({.power=1,.analog=true});
            check(!g.timing.staged&&g.car.state.inputs.power==1.,"Throttle launch applies full input on the first solved tick");
            fs::remove_all(profile);
            if(!out)throw std::runtime_error("Report unavailable");
            std::cout<<"Timed circuit menus passed\n";
        }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
}
