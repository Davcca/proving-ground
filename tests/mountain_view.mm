#include "gamepad.hpp"
#include "pilot.hpp"
#include "valley.hpp"
#include "timber_driver.hpp"
#include "rival_driver.hpp"
#include "pass_map.hpp"
#include <chrono>
#include <fstream>
#include <iostream>

using namespace pg;
using namespace pg::art;
using S=Screen;
using B=PadKey;
using K=Key;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
}
int main(int argc,char** argv){
    @autoreleasepool{
        try{
            [NSApplication sharedApplication];
            fs::path dir=argc>1?argv[1]:"runs/mountain-view";
            fs::path profile=dir/("test-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
            fs::create_directories(profile);
            std::ofstream out(dir/"report.md");
            out<<"# Mountain Tour controls\n\n";
            auto check=[&](bool ok,const char* why){require(ok,why);out<<"- "<<why<<".\n"<<std::flush;};
            int w=argc>2?atoi(argv[2]):1366,h=argc>3?atoi(argv[3]):768;
            Renderer renderer(MTLCreateSystemDefaultDevice(),"client/road.metal");
            auto ptr=std::make_unique<Pilot>(profile);
            auto& p=*ptr;auto& g=p.game;
            int frames=0;
            auto capture=[&](std::string name){
                @autoreleasepool{
                    p.previous=sample(g.shown());p.rig.cut=true;
                    auto hash=g.shown().hash();
                    auto f=p.frame(double(w)/h);p.present(renderer,w,h);
                    auto image=renderer.capture(g,f,w,h);
                    if(!name.empty())image.png(dir/(name+".png"));
                    require(hash==g.shown().hash(),"Drawing changed physics");
                    for(auto& hit:p.hits)
                        require(hit.area.x+hit.area.w<=p.width+.1&&hit.area.y+hit.area.h<=p.height+.1,
                                "Action outside screen");
                    ++frames;
                }
            };
            auto click=[&](Click what,int index,double at=.5){
                bool sent=false;
                for(auto& hit:p.hits)if(hit.kind==what&&hit.index==index){
                    auto r=hit.area;p.mouse(r.x+r.w*at,r.y+r.h*.5,1);sent=true;break;
                }
                require(sent,"Missing click target");
            };
            p.tick(1./60.);capture("title");
            auto& board=p.mountains;
            auto hash=g.car.hash();
            auto setup=g.setup;
            p.tap(K::Ghost);
            require(p.screen==S::Tour&&board.pace,"No tour");
            capture("board");
            auto select=[&](int id,std::string name){
                click(Click::TourCell,id);
                require(board.pace&&board.selected==id&&board.pace->race.id==id,"Broken selection");
                capture(name);
            };
            select(9,"descent");select(12,"freight");
            p.tap(K::Space);require(board.watch,"Did not watch");
            capture("watch");
            click(Click::TourTime,0,.532);
            check(board.paused&&abs(board.elapsed/board.pace->line.duration-.532)<.001,
                  "Click the timeline to pause at a point in the recorded line");
            p.tap(K::Up);capture("above");
            p.tap(K::Up);capture("close");
            p.tap(K::Back);
            capture("return");
            p.tap(K::Back);
            check(p.screen==S::Home&&g.car.hash()==hash&&g.setup==setup,"Leave the board without changing the garage car");
            Gamepad pad;PadState state;
            auto press=[&](B key){
                state[key]=true;
                pad.apply(p,state);state[key]=false;pad.apply(p,state);
            };
            p.gamepad=true;pad.apply(p,state);
            for(int i=0;i<5;i++)press(B::Down);
            press(B::A);
            check(p.screen==S::Tour&&board.selected==12,"Down five and A open the previously selected stage");
            press(B::Down);press(B::Right);
            check(board.selected==18,"Choose Timber return in snow");
            capture("snow");
            press(B::X);press(B::RB);press(B::RB);press(B::RB);press(B::A);
            require(board.watch&&board.paused&&board.sector()==3,"Did not select the fourth sector");
            capture("sector");press(B::Y);
            check(p.screen==S::Drive&&g.stage.practice==3&&g.loc==Location::TimberBack&&!g.opponent(),
                  "Y starts a fresh rolling car in sector four with no timing");
            auto first=g.car.hash();
            for(int k=0;k<200;k++)p.step({});
            check(first==g.car.hash()&&g.practiceStart(),"Wait at speed for a fresh pedal or A");
            capture("practice-start");
            press(B::A);
            for(int k=0;k<200;k++)p.step({});
            check(first!=g.car.hash()&&!g.practiceStart()&&g.coastingStart,"A launches a free coast");
            capture("practice");
            press(B::Y);require(first==g.car.hash(),"Y did not reset the sector");
            press(B::Menu);capture("pause");require(p.screen==S::Pause,"Pause failed");
            press(B::R3);check(p.screen==S::Tour&&board.selected==18,"Pause and R3 reopen this stage");
            press(B::B);require(p.screen==S::Pause&&g.car.hash()==first,"Lost practice car");
            press(B::R3);
            capture("");
            select(10,"trail");
            press(B::A);
            check(p.screen==S::Drive&&g.stage.car&&g.stage.practice==-1&&g.setup==setup&&
                g.loc==Location::Timber&&g.car.spec.load.kit.type==Package::Raised,"A launches a standing start with the correct setup");
            capture("start");
            for(int i=0;i<10600&&g.gravel.metres<117.;i++)p.step(timber::test::controls(g.car,false,{2.,1.45,14.,8.}));
            check(g.gravel.running()&&g.stage.started&&g.opponent()&&g.opponent()->official&&!g.stage.ended,"A live comparison follows the timer");
            capture("live");
            p.tap(K::Ghost);capture("solo");require(!g.opponent()&&g.stage.started,"Timing lost with the ghost off");
            p.tap(K::Ghost);
            // Show the actual result logic on an exact tie. The full
            // control-tape exercise checks the path to this finish.
            auto& trip=g.gravel;auto& goal=g.stage.car->target;
            p.noticeLeft=0.;
            trip.result=alpine::Result::Finish;trip.cleared=alpine::sectors;
            trip.furthest=trip.metres=timber::distance();trip.card=goal.fast;
            trip.seconds=goal.fast.elapsed();trip.net=goal.fast.final().adjusted;
            check(g.stage.update(trip,g.tour)&&g.stage.won==7,"The result card can show three goals on one drive");
            capture("finish");
            press(B::Menu);press(B::R3);capture("stars");
            press(B::Y);require(board.selected==11,"Next unfinished");
            press(B::X);press(B::X);
            check(p.screen==S::Drive&&g.stage.car&&g.stage.car->race.id==11&&g.setup==setup,
                  "From Watch line, X starts the full event without changing the saved setup");
            fs::remove_all(profile);
            out<<"\n"<<frames<<" frames at "<<w<<" × "<<h<<". PASS\n";
            if(!out)throw std::runtime_error("Report write");
        }catch(std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
    }
}
