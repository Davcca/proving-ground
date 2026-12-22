#include "pilot.hpp"
#include "gamepad.hpp"
#include "driver.hpp"
#include <iostream>
#include <fstream>
using namespace pg;
using namespace pg::art;
int main(int argc,char** argv){
    @autoreleasepool{
        [NSApplication sharedApplication];
        try{
            fs::path dir=argc>1?argv[1]:"runs/book";fs::create_directories(dir);
            std::ofstream out(dir/"report.md");
            out<<"# Challenges\n\n";
            std::unique_ptr<Renderer> render;
            int width=argc>2?atoi(argv[2]):0,height=argc>3?atoi(argv[3]):810;
            if(width)render=std::make_unique<Renderer>(MTLCreateSystemDefaultDevice(),"client/road.metal");
            auto ptr=std::make_unique<Pilot>();auto& p=*ptr;auto& g=p.game;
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
            image("classic");
            check(p.screen==Screen::Events&&!p.book,"Classic menu remains available");
            p.tap(Key::Telemetry);
            check(p.book==1,"Tab opens precision");
            image("precision");p.tap(Key::Up);image("back");
            p.tap(Key::Down);
            p.gamepad=true;
            Gamepad pad;PadState state;
            auto sample=[&](){pad.apply(p,state);p.tick(1./60.);};
            auto press=[&](PadKey k){state[k]=true;sample();state[k]=false;sample();};
            sample();press(PadKey::RB);
            check(p.book==2,"Right bumper changes test category");
            image("elk");
            press(PadKey::A);
            check(p.screen==Screen::Drive&&g.attempt.selected==5&&g.run.size()==0,"Start with A and wait for throttle");
            image("ready");
            auto drive=[&](int limit){
                series::test::Robot robot;
                for(int i=0;i<limit&&p.screen==Screen::Drive;i++){
                    p.step(robot.drive(g));
                    if(i==2350)image(std::string("driving-")+g.attempt.goal().key);
                }
            };
            drive(8000);
            check(p.screen==Screen::Result&&g.progress.result.newBest&&g.journal.complete()==1,"Lane change finishes and records the result");
            image("gold");
            press(PadKey::LB);
            check(p.screen==Screen::Replay,"Replay with left bumper");
            press(PadKey::B);press(PadKey::B);
            check(p.screen==Screen::Events&&p.book==2,"Back from replay and result retains category");
            press(PadKey::LB);press(PadKey::RB);
            image("record");
            press(PadKey::A);
            for(int i=0;i<5400&&p.screen==Screen::Drive;++i)p.step({0.,.77});
            check(p.screen==Screen::Result&&!g.progress.result.valid&&g.journal.complete()==1,"Missing a gate leaves the record intact");
            image("miss");
            press(PadKey::Down);press(PadKey::A);
            check(p.screen==Screen::Drive&&g.attempt.selected==6,"Next test");
            p.tap(Key::Events);p.gamepad=p.usingPad=false;
            for(int i=0;i<series::count;i++){
                p.book=1+i/5;p.cursor=p.event=i%5;
                image("card-"+std::to_string(i));
                p.tap(Key::Accept);
                if(g.mode!=Mode::Trials||g.attempt.selected!=i||p.screen!=Screen::Drive)throw std::runtime_error("Wrong test");
                image("start-"+std::to_string(i));
                if(render&&i>=30){
                    series::test::Robot pilot;
                    if(i==31)pilot.speed=26.;
                    const auto& t=g.attempt.goal();
                    bool shot=false;
                    auto name=std::string(t.key);
                    for(int step=0;step<min(30000,int(510*t.limit))&&p.screen==Screen::Drive;step++){
                        p.step(pilot.drive(g));
                        if(step==1100)image("early-"+name);
                        if(step==6000)image("late-"+name);
                        if(!shot&&(i==31?g.attempt.on&&g.attempt.next:i==38?g.attempt.struck!=0:i==37?g.attempt.held>500:false)){
                            image("score-"+name);shot=true;
                        }
                    }
                }
                if(p.screen==Screen::Result)p.tap(Key::Back);else p.tap(Key::Events);
            }
            check(p.screen==Screen::Events,"All 40 challenges launch through the menu");
            if(render){
                image("tabs");
                p.mouse(60+(p.width-120)*3.5/(series::pages+1),210,1);
                check(p.book==3,"Mouse selects suspension");
                p.mouse(120,290,0);image("hover");
                p.mouse(120,290,1);
                check(p.screen==Screen::Drive&&g.attempt.selected==10,"Mouse launches highlighted event");
                p.tap(Key::Events);
            }
            p.book=5;p.cursor=p.event=4;p.tap(Key::Accept);
            drive(7200);image("impact");
            check(p.screen==Screen::Result&&g.progress.result.valid&&g.car.state.shell.impactFrame.object==2,"Pole event uses real first contact");
            p.gamepad=true;press(PadKey::RB);
            check(p.screen==Screen::Lab,"Right bumper opens the impact in the lab");
            p.tap(Key::Back);
            check(p.screen==Screen::Result,"Return from lab to the result");
            p.row(3);
            check(g.mode==Mode::Free&&p.screen==Screen::Drive&&!g.progress.result.ended,"Free drive after event");
            std::cout<<"Challenge menus passed\n";
        }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
    }
}
