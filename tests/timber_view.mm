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
            fs::path dir=argc>1?argv[1]:"runs/timber-view";
            fs::path profile=dir/("test-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
            fs::create_directories(profile);
            std::ofstream out(dir/"report.md");
            out<<"# Timber Run controls and instruments\n\n";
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
                    renderer.capture(g,f,w,h).png(dir/(name+".png"));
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
            auto before=g.setup;
            p.tap(K::Zero);
            p.tap(K::Zero);
            check(p.trailMenu()&&!p.flying&&p.station==northFirst+2,"A second 0 opens Timber Run on the north map");
            capture("map");
            click(Click::KeyAction,int(K::Reverse));
            check(p.passBook,"The mouse opens the sector list");
            capture("sheet");
            click(Click::Place,northFirst+3);
            check(p.passBook&&p.station==northFirst+3,"Selecting the other direction keeps the sector list open");
            capture("sheet-back");
            p.tap(K::Back);p.tap(K::S);p.tap(K::Space);p.tap(K::D);
            check(p.stationWeather==Weather::Frost&&p.trialKit()->trim==20&&p.flying,
                  "Frost, suspension trim and the 45 km/h entry work together");
            capture("back");
            p.tap(K::S);capture("winter");
            p.tap(K::Zero);
            check(!p.trailMenu()&&p.station==northFirst,"0 returns to the north gate");
            p.tap(K::Back);
            check(g.setup==before&&p.screen==S::Home,"Leaving the map preserves the garage");
            p.gamepad=true;p.padGuide=true;
            auto flick=[&](double value){
                state.lookY=value;pad.apply(p,state);state.lookY=0.;pad.apply(p,state);
            };
            flick(0.);flick(1.);
            check(p.passMenu()&&p.station==northFirst,"The right stick opens the north map");
            press(B::Down);press(B::Down);
            check(p.trailMenu()&&p.station==northFirst+2,"Two steps down select the outward run");
            press(B::Down);press(B::Y);
            check(p.trialKit()&&p.trialKit()->type==Package::Raised&&p.trialKit()->trim==0,
                  "The suggested setup uses Raised suspension");
            auto stick=[&](double x){
                state.x=x;pad.apply(p,state);state.x=0;pad.apply(p,state);
            };
            stick(-1.);check(!p.trialKit(),"The left stick selects the driver's suspension");
            capture("own");
            stick(1.);press(B::X);
            flick(-1.);check(p.passBook&&p.flying,"The timing sheet keeps the rolling start");
            capture("pad-sheet");press(B::B);press(B::A);
            auto& car=g.car;
            check(p.screen==S::Drive&&g.loc==Location::TimberBack&&car.spec.load.kit.type==Package::Raised&&
                abs(car.speed()*3.6-45.)<.1&&g.setup==before,"A launches the return with its own suspension and entry speed");
            p.noticeLeft=0;capture("return");
            for(int i=0;i<3200&&!g.gravel.running();++i)p.step(timber::test::controls(car,true));
            check(g.gravel.running()&&g.gravel.down&&!g.summit.active(),"The return has its own live clock");
            capture("timer-back");
            g.reset();
            check(!g.gravel.active()&&car.spec.load.kit.type==Package::Raised&&abs(car.speed()*3.6-45.)<.1,
                  "Reset clears the stage clock and retains the raised rolling start");
            p.tap(K::Map);p.chooseStation(northFirst+2);p.tap(K::Reset);p.tap(K::Accept);
            check(g.loc==Location::Timber&&car.spec.load.kit.type==Package::Raised&&car.speed()<.1,
                  "The outward drive starts from rest on the selected suspension");
            p.noticeLeft=0;capture("start");
            for(int i=0;i<11000&&g.gravel.metres<115.;++i)p.step(timber::test::controls(car,false));
            check(g.gravel.running()&&!g.gravel.down&&g.gravel.metres>=115.&&car.damage()==0.,"The car crosses the line and reaches the first bend cleanly");
            capture("gravel");
            p.config.view=1;p.hideHUD=true;p.resetFrame();capture("cluster");
            p.config.view=0;p.hideHUD=false;
            auto hash=car.hash();
            p.tap(K::Map);p.chooseStation(northFirst+3);p.tap(K::Options);
            check(p.navigator.planning&&p.navigator.preview.valid(),"Directions can pick up a driver on the trail");
            capture("preview");p.tap(K::Accept);
            check(p.navigator.active()&&car.hash()==hash&&g.gravel.running(),"Guidance preserves the moving car and clock");
            p.noticeLeft=0;capture("guide");
            p.tap(K::Map);p.chooseStation(northFirst+2);p.tap(K::Accept);
            if(argc>4){
                int seen=0;
                for(int i=0;i<250000&&!g.gravel.finished();++i){
                    g.tick(timber::test::controls(car,false,{2.45,1.8,16.,9.}));
                    if(g.gravel.cleared>seen)capture("split-"+std::to_string(++seen));
                }
                check(seen==6&&g.gravel.finished()&&g.gravel.persisted,"An outward drive saves all six splits");
                alpine::Log book;
                check(book.load(profile,true)&&book.best==g.forest.best,"The saved gravel log restores independently");
                p.tap(K::Map);p.tap(K::Reverse);capture("records");p.tap(K::Reverse);capture("best");
            }
            out<<"\n"<<frames<<" Metal images at "<<w<<" × "<<h<<". Every visible action stayed in bounds. Rendering preserved the car state.\n";
            out.close();require(bool(out),"No report");
            fs::remove_all(profile);
            return 0;
        }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
}
