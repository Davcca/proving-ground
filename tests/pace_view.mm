#include "gamepad.hpp"
#include "pilot.hpp"
#include "valley.hpp"
#include "timber_driver.hpp"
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
            fs::path dir=argc>1?argv[1]:"runs/pace-view";
            fs::path profile=dir/("test-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
            fs::create_directories(profile);
            std::ofstream out(dir/"report.md");
            out<<"# Mountain notes on the move\n\n";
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
            auto click=[&](Click what,int index){
                for(auto& hit:p.hits)if(hit.kind==what&&hit.index==index){
                    auto r=hit.area;p.mouse(r.x+r.w*.5,r.y+r.h*.5,1);return;
                }
                throw std::runtime_error("Missing mouse target");
            };
            Gamepad pad;PadState state;
            auto press=[&](B key){
                state[key]=true;
                pad.apply(p,state);state[key]=false;pad.apply(p,state);
            };
            p.tick(1./60.);capture("title");
            using M=pace::Mode;
            auto prefs=g.setup;
            p.gamepad=true;pad.apply(p,state);
            press(B::Options);
            require(p.screen==S::Settings&&p.page==0,"Start on Car");
            for(int i=0;i<4;i++)press(B::RB);
            press(B::Up);
            check(p.page==4&&p.cursor==9&&p.setting(9).second=="Notes & pace","Options, four right bumpers and Up open Mountain notes");
            capture("setting");
            press(B::Left);
            check(p.config.mountainNotes==M::Linked&&p.config.goldGuide==2,"Linked notes only, preserving the gold guide");
            press(B::B);
            {
                auto copy=std::make_unique<Pilot>(profile);
                check(copy->config.mountainNotes==M::Linked,"Remember the option at restart");
            }
            p.tap(K::Zero);p.tap(K::Zero);p.tap(K::Accept);
            check(p.screen==S::Drive&&g.loc==Location::Timber,"Drive at Timber Run");
            auto& car=g.car;
            for(int i=0;i<10000&&g.gravel.metres<113.;i++)p.step(timber::test::controls(car,false));
            check(g.gravel.running()&&g.gravel.metres>=113.,"Enter the stage");
            auto hash=car.hash();
            auto calls=pace::read(car,passview::read(car));
            check(calls.urgent()&&calls.next[0].note.type==pace::Type::Jump&&calls.next[1].note.type==pace::Type::Bend,
                  "Brake cue for the jump with the left bend still visible");
            auto change=[&](M expected){
                p.tap(K::Options);p.tap(K::Up);
                require(p.page==4&&p.cursor==9,"View remembered");
                capture("");
                click(Click::Minus,9);
                p.tap(K::Back);
                require(p.config.mountainNotes==expected&&p.screen==S::Drive,"Mouse changes note mode without leaving the drive");
                p.noticeLeft=0.;p.resetFrame();
            };
            auto instrument=[&](std::string prefix){
                p.hideHUD=true;p.config.view=1;p.resetFrame();capture(prefix+"-seat");
                renderer.instruments().png(dir/(prefix+"-dash.png"));
                p.config.view=0;p.hideHUD=false;p.resetFrame();
            };
            capture("linked");instrument("linked");
            change(M::Single);capture("single");instrument("single");
            change(M::Off);capture("clock");instrument("clock");
            change(M::Guide);capture("jump");instrument("jump");
            check(car.hash()==hash&&prefs==g.setup&&g.gravel.running(),"Changing all four modes preserves the running clock, car and personal setup");
            auto frozen=[&](bool trail,double station,bool down,double kmh,Weather sky,std::string name){
                g.setup.road.weather=sky;g.restart(Mode::Free,trail?Location::Timber:Location::NorthPass);
                auto q=trail?timber::road().at(station):alpine::pass().at(station);
                car.place(q.at.flat(),angle(q.dir*(down?-1.:1.)),kmh/3.6);
                p.noticeLeft=0.;p.resetFrame();capture(name);
                auto h=passview::read(car);
                require(h.trail==trail&&h.down==down,"Wrong road or direction");
                return pace::read(car,h);
            };
            auto spring=frozen(true,591.,false,51.,Weather::Frost,"frozen");
            check(std::string_view(spring.next[0].name())=="Frozen spring","The spring is frozen in freezing fog");
            instrument("frozen");
            frozen(true,346.,false,61.,Weather::Clear,"mud");
            frozen(true,3010.,true,75.,Weather::Clear,"triple");
            frozen(true,2390.,false,71.,Weather::Clear,"shelf");
            frozen(false,3440.,true,108.,Weather::Rain,"hairpin");
            instrument("hairpin");
            frozen(false,2180.,true,79.,Weather::Clear,"grade");
            frozen(false,alpine::pass().topLine()-85.,false,168.,Weather::Clear,"finish");
            out<<"\n"<<frames<<" frames at "<<w<<" × "<<h<<". PASS\n";
            if(!out)throw std::runtime_error("Report write");
        }catch(std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
    }
}
