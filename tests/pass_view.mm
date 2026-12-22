#include "gamepad.hpp"
#include "haptics.hpp"
#include "pilot.hpp"
#include "valley.hpp"
#include "pass_driver.hpp"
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
            fs::path dir=argc>1?argv[1]:"runs/pass-view";
            fs::path profile=dir/("test-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
            fs::create_directories(profile);
            std::ofstream out(dir/"report.md");
            out<<"# North Pass controls and instruments\n\n";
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
            check(p.passMenu()&&!p.flying&&p.station==northFirst,"0 opens the uphill start at rest");
            capture("up");
            click(Click::KeyAction,int(K::Reverse));
            check(p.passBook,"The map button opens sector notes");
            capture("notes");p.tap(K::Back);
            check(!p.passBook&&p.passMenu(),"Back from the notes returns to the map");
            p.tap(K::Reverse);require(p.passBook,"Sector shortcut");
            p.tap(K::Reverse);require(!p.passBook,"Sector shortcut return");capture("map");
            click(Click::Place,northFirst+1);
            check(p.station==northFirst+1&&p.passMenu()&&!p.flying,"The mouse selects the descent");
            p.tap(K::Space);p.tap(K::Right);p.tap(K::FrameNext);
            p.tap(K::S);
            check(p.entrySpeed()==56&&p.stationWeather==Weather::Frost,"Rolling speed and weather are independent");
            capture("ice");
            p.tap(K::Back);
            require(g.setup==before&&p.screen==S::Home,"Cancelled setup was applied");
            p.gamepad=true;p.padGuide=true;
            state.lookY=1.;pad.apply(p,state);
            require(p.screen==S::Home,"Stick held when screen opens");
            state.lookY=0.;pad.apply(p,state);state.lookY=1.;pad.apply(p,state);
            state.lookY=0.;pad.apply(p,state);
            check(p.passMenu(),"A fresh right stick flick opens North Pass");
            press(B::RB);check(p.area()==0,"RB returns to the full site");
            capture("infield");
            click(Click::Place,northFirst+1);
            check(p.passMenu()&&p.station==northFirst+1,"The north gate shortcut restores the previous direction");
            press(B::RB);
            press(B::LB);check(p.passMenu()&&p.station==northFirst+1,"LB restores the selected direction");
            state.lookY=-1.;pad.apply(p,state);state.lookY=0.;pad.apply(p,state);
            check(p.passBook,"A fresh vertical right stick flick opens the timing sheet");
            press(B::B);check(!p.passBook&&p.passMenu(),"B returns to the mountain map");
            press(B::Y);
            check(!p.flying&&!p.entrySpeed()&&p.stationWeather==before.road.weather,"Suggested start restores a standing launch");
            capture("down");
            press(B::A);
            check(p.screen==S::Drive&&g.loc==Location::Summit&&g.car.frame().p.z>499.,"A starts the car at the summit");
            p.noticeLeft=0;capture("summit");
            p.tap(K::Map);
            p.chooseStation(stationIndex(Location::Straight));
            auto original=g.car.hash();
            p.tap(K::Options);
            check(p.navigator.planning&&p.navigator.preview.valid()&&p.navigator.preview.route.length()>9000.,"Directions connect the summit and the infield");
            capture("preview");p.tap(K::Accept);
            check(p.screen==S::Drive&&p.navigator.active()&&g.car.hash()==original,"Route guidance leaves the parked car in place");
            p.noticeLeft=0;capture("guidance");
            p.config.view=1;p.hideHUD=true;p.resetFrame();capture("nav-screen");
            p.hideHUD=false;p.config.view=0;
            p.tap(K::Map);p.chooseStation(northFirst);p.tap(K::Accept);
            check(p.screen==S::Drive&&g.loc==Location::NorthPass&&gap(alpine::lower,g.car.frame().p)<.1,"The lower start is inside the main fence");
            p.noticeLeft=0;capture("gate");
            for(int i=0;i<2000;++i)p.step({0.,.67,0.,0.,true});
            check(g.car.frame().p.y>1198.&&g.car.damage()==0.&&g.car.healthy(),"The car drives through the open gate without contact");
            p.noticeLeft=0;capture("access");
            p.config.view=1;p.hideHUD=true;p.resetFrame();capture("instruments");
            p.hideHUD=false;p.config.view=0;
            for(int k=0;k<2300&&!g.summit.running();++k)p.step({0.,.67,0.,0.,true});
            for(int k=0;k<120;++k)p.step({0.,.67,0.,0.,true});
            check(g.summit.running(),"The clock starts at the lower line");
            p.noticeLeft=0;p.resetFrame();capture("timer");
            p.config.view=1;p.hideHUD=true;p.resetFrame();capture("clock");
            p.config.view=0;p.hideHUD=false;
            original=g.car.hash();
            p.tap(K::Map);p.chooseStation(northFirst+1);p.tap(K::Options);p.tap(K::Accept);
            check(p.navigator.active()&&g.car.hash()==original&&g.summit.running(),"Directions preserve a running clock");
            p.noticeLeft=0;p.resetFrame();capture("nav-clock");
            p.tap(K::Map);p.tap(K::Options);p.tap(K::Space);
            check(!p.navigator.active()&&g.summit.running(),"End directions without losing the run");
            g.restart(Mode::Free,Location::NorthPass);
            auto end=alpine::pass().at(alpine::pass().topLine()+18.);
            auto pose=[&](double v,double sign=1.){
                g.car.place(end.at.flat(),angle(end.dir*sign),v);
                return passview::slowForSummit(g.car,passview::read(g.car));
            };
            check(!pose(10.)&&!pose(45.,-1.)&&pose(45.),"Summit warning only for fast outward travel");
            p.resetFrame();capture("brake");
            p.config.view=1;p.hideHUD=true;p.resetFrame();capture("brake-screen");
            p.config.view=0;p.hideHUD=false;
            for(int i=0;i<2;++i){
                auto q=alpine::pass().at(i?6630.:3440.);
                g.car.place(q.at.flat(),angle(q.dir*(i?-1.:1.)),25.);
                p.resetFrame();capture(i?"descent":"bend");
            }
            p.config.view=1;p.hideHUD=true;p.resetFrame();capture("saddle");
            auto& target=site().posts.front();
            auto aim=-left(alpine::pass().at(148.).dir);
            for(int hand:{1,-1}){
                g.car.place(target.foot.flat()-aim*6.35-left(aim)*(.61*hand),angle(aim),50./3.6);
                p.config.view=3;p.resetFrame();p.rig.manual=true;p.rig.orbit=hand*.91;p.rig.incline=.242;
                touch::Pickup tap;tap.sample(g.car);tap.take();
                int events=0;
                for(int i=0;i<313;i++){
                    g.car.step({0.,0.,0.,0.,1,Controls::Coast});
                    tap.sample(g.car);
                    auto h=tap.take();
                    double l=h.tires[0].attack[touch::Clip],r=h.tires[1].attack[touch::Clip];
                    if(max(l,r)>.01){
                        require((l-r)*hand>.12,"Marker clip went to the wrong side");
                        events++;
                    }
                    if(i==52&&hand==1)capture("socket");
                    if(i==187)capture(hand==1?"loose-left":"loose-right");
                }
                check(events==1&&g.car.state.posts.count==1&&g.car.damage()<.001,
                      hand==1?"One left grip cue for the left bumper":"One right grip cue for the right bumper");
            }
            if(argc>4){
                // Optional proof using the previous slow descent as a
                // reference, then one real attempt through all six sectors.
                require(g.mountains.load(fs::path(argv[4])/"04-recovery"),"No reference drive");
                g.setup.initialSOC=.65;g.setup.road.weather=Weather::Clear;
                g.restart(Mode::Free,Location::Summit);
                p.config.view=0;p.hideHUD=false;p.noticeLeft=0;p.driveTime=10.;p.resetFrame();
                int seen=0;
                for(int k=0;k<210000&&!g.summit.finished();++k){
                    g.tick(alpine::test::controls(g.car,true,{}));
                    if(k==8550)capture("ahead");
                    if(g.summit.cleared>seen){
                        seen=g.summit.cleared;
                        capture("split-"+std::to_string(seen));
                    }
                }
                check(g.summit.finished()&&g.summit.fastest&&!g.summit.efficient&&seen==6&&g.summit.persisted,
                      "The quicker descent left the first energy record intact");
                auto latest=g.mountains.best;
                alpine::Log book;require(book.load(profile)&&book.best==latest,"Active records were lost");
                p.tap(K::Map);
                p.chooseStation(northFirst+1);p.stationWeather=Weather::Clear;
                p.tap(K::Reverse);check(p.passBook,"The completed descent has a record sheet");
                capture("records");
                p.tap(K::Reverse);capture("best");
            }
            out<<"\n"<<frames<<" Metal images at "<<w<<" × "<<h<<". Every visible action stayed in bounds. Rendering preserved the car state.\n";
            out.close();require(bool(out),"No report");
            fs::remove_all(profile);
            return 0;
        }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
}
