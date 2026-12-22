#include "pilot.hpp"
#include "gamepad.hpp"
#include "driver.hpp"
#include <iostream>
#include <fstream>
#include <chrono>
using namespace pg;
using namespace pg::art;
int main(int argc,char** argv){
    @autoreleasepool{
        [NSApplication sharedApplication];
        try{
            fs::path dir=argc>1?argv[1]:"runs/itinerary";fs::create_directories(dir);
            std::ofstream out(dir/"report.md");
            out<<"# Test day menus\n\n";
            std::unique_ptr<Renderer> render;
            int width=argc>2?atoi(argv[2]):0,height=argc>3?atoi(argv[3]):810;
            if(width)render=std::make_unique<Renderer>(MTLCreateSystemDefaultDevice(),"client/road.metal");
            auto profile=dir/("test-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
            auto ptr=std::make_unique<Pilot>(profile);auto& p=*ptr;auto& g=p.game;
            auto check=[&](bool ok,const char* why){
                if(!ok)throw std::runtime_error(why);
                out<<"- "<<why<<'\n';
            };
            auto image=[&](const std::string& name){
                if(!render)return;
                @autoreleasepool{
                    auto hash=g.shown().hash();
                    auto f=p.frame(double(width)/height);
                    p.present(*render,width,height);
                    render->capture(g,f,width,height).png(dir/(name+".png"));
                    if(hash!=g.shown().hash())throw std::runtime_error("Drawing altered the physical state");
                }
            };
            p.tick(1./60.);p.tap(Key::Events);
            p.tap(Key::Telemetry);p.tap(Key::Down);
            image("single");
            p.tap(Key::Space);
            check(p.screen==Screen::Events&&p.showDays&&p.rowCount()==days::count&&p.cursor==0,"Space opens eight test days");
            for(int i=0;i<days::count;i++){
                check(p.dayRow==i&&p.cursor==i,"Itinerary selection");
                image("plan-"+std::to_string(i));
                p.tap(Key::Down);
            }
            p.gamepad=true;
            Gamepad pad;PadState state;
            auto sample=[&](){pad.apply(p,state);p.tick(1./60.);};
            auto press=[&](PadKey k){state[k]=true;sample();state[k]=false;sample();};
            auto drive=[&](int limit=22000){
                series::test::Robot robot;
                for(int i=0;i<limit&&p.screen==Screen::Drive;i++){
                    p.step(robot.drive(g));
                    if(i==1470)image(std::string("run-")+g.attempt.goal().key);
                }
                check(p.screen==Screen::Result&&g.progress.result.valid,"Completed a stage");
            };
            sample();press(PadKey::LB);press(PadKey::X);
            check(!p.showDays&&p.book==1&&p.event==1&&p.cursor==1,"Single-test selection retained after the last day");
            press(PadKey::X);
            check(p.showDays&&p.dayRow==days::count-1,"Pad returns to the selected test day");
            press(PadKey::RB);image("first");press(PadKey::A);
            check(p.screen==Screen::Drive&&g.onDay()&&g.day.stage()==0&&g.day.id==0&&!g.progress.running,"A launches a fresh day");
            image("ready");drive();image("after");
            check(!g.progress.result.newBest&&g.journal.complete()==0,"No individual medal record");
            press(PadKey::LB);check(g.reviewing,"Replay is available");
            press(PadKey::B);press(PadKey::X);
            check(p.screen==Screen::Inspect,"Inspect is available");
            press(PadKey::B);press(PadKey::A);
            auto first=g.car.hash();
            check(g.onDay()&&g.day.stage()==1&&g.day.stored,"Next stage creates a checkpoint");
            press(PadKey::Right);
            if(p.screen==Screen::Drive)p.tap(Key::Events);
            check(p.showDays&&p.cursor==0,"Day selection while driving");
            image("resume");press(PadKey::B);p.tap(Key::Back);image("pause");
            check(p.screen==Screen::Pause&&g.onDay(),"Pause keeps the checkpoint");
            press(PadKey::B);p.tap(Key::Events);
            press(PadKey::Y);
            check(g.day.stage()==0&&g.calendar.entries[0].saved(),"Start over preserves the checkpoint until advancing");
            p.tap(Key::Events);press(PadKey::A);
            check(g.day.stage()==1&&g.car.hash()==first,"A resumes at the saved start");
            for(int i=0;i<5500&&p.screen==Screen::Drive;i++)p.step({0.,.77});
            check(p.screen==Screen::Result&&!g.progress.result.valid&&g.day.stage()==1,"A missed gate cannot advance");
            image("miss");press(PadKey::A);check(g.car.hash()==first,"Retry restores the complete car");
            drive();press(PadKey::Down);press(PadKey::Down);press(PadKey::Down);
            check(p.dayAction(p.cursor)==Pilot::Choice::Service,"Service can be selected with the D-pad");
            image("service");press(PadKey::A);
            check(g.day.stage()==2&&g.day.prior.service==2&&g.day.stored,"Service applied once");
            image("jump");drive();image("used");
            for(int i=0;i<5;i++)check(p.dayAction(i)!=Pilot::Choice::Service,"Service removed from remaining choices");
            press(PadKey::A);drive();press(PadKey::A);drive();
            check(g.day.last()&&g.progress.result.newBest&&g.calendar.complete()==1&&g.journal.complete()==0,"Day record awarded at the final impact");
            image("gold");
            press(PadKey::RB);check(p.screen==Screen::Lab,"Impact review is available at the finish");
            press(PadKey::B);press(PadKey::B);image("best");
            check(p.screen==Screen::Events&&p.showDays&&p.cursor==0&&!g.calendar.entries[0].saved(),"Back returns to finished day");
            press(PadKey::LB);press(PadKey::LB);
            check(p.cursor==6,"Wrap to Second set");
            press(PadKey::A);
            check(g.onDay()&&g.car.spec.load.tenths()==16,"Storm day starts on used tread");
            drive();image("second-set");
            for(int i=0;i<3;i++)press(PadKey::Down);
            check(p.dayAction(p.cursor)==Pilot::Choice::Service,"Change all four tires");
            image("fit");press(PadKey::A);
            check(g.day.stage()==1&&g.day.stored&&g.car.spec.load.tenths()==71,"Fresh set on the water course");
            image("fresh");
            p.tap(Key::Events);
            check(p.showDays&&p.dayRow==6,"Return to the storm itinerary");
            image("fresh-plan");
            if(render){
                p.mouse(380,145,1);image("tabs");
                check(!p.showDays&&p.book==1&&p.event==1,"Mouse returns to single challenge");
                p.mouse(386,145,1);image("mouse");
                p.mouse(100,242+min(p.height-347.,662.)*.93,0);image("hover");
                check(p.showDays&&p.dayRow==days::count-1,"Hover on the last day");
                p.mouse(100,242+min(p.height-347.,662.)*.93,1);
                check(g.onDay()&&g.day.id==days::count-1&&g.car.spec.road.weather==Weather::Frost,"Click launches selected day");
            }
            p.savePreferences();
            auto again=std::make_unique<Pilot>(profile);
            check(again->game.calendar.complete()==1,"Reopening the app preserves the record");
            check(again->game.beginDay(6)&&again->game.day.stage()==1&&again->game.car.spec.load.tenths()==71,"Reopening after a tire change keeps the fresh tread");
            fs::remove_all(profile);
            std::cout<<"Test day menus passed\n";
        }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
    }
}
