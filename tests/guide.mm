#include "guide.hpp"
#include "gamepad.hpp"
#include <iostream>
#include <fstream>
using namespace pg;
using namespace pg::art;
int main(int argc,char** argv){
    @autoreleasepool{
        [NSApplication sharedApplication];
        try{
            fs::path dir=argc>1?argv[1]:"runs/guide";fs::create_directories(dir);
            std::ofstream out(dir/"report.md");
            out<<"# Driver guide\n\n";
            auto check=[&](bool ok,const char* why){
                if(!ok)throw std::runtime_error(why);
                out<<"- "<<why<<'\n';
            };
            const int w=argc>2?atoi(argv[2]):1280,h=argc>3?atoi(argv[3]):720;
            Renderer render(MTLCreateSystemDefaultDevice(),argc>4?argv[4]:"client/road.metal");
            auto ptr=std::make_unique<Pilot>();auto& p=*ptr;auto& g=p.game;
            auto capture=[&](std::string name){
                @autoreleasepool{
                    auto hash=g.shown().hash();
                    auto f=p.frame(double(w)/h);p.present(render,w,h);
                    auto bm=render.capture(g,f,w,h);
                    if(!name.empty())bm.png(dir/(name+".png"));
                    if(hash!=g.shown().hash())throw std::runtime_error("Preview altered drive state");
                }
            };
            p.tick(1./60.);capture("home");
            p.tap(Key::Help);capture("controls");
            check(p.screen==Screen::Help&&!p.guidePage,"Keyboard opens the controls reference");
            p.tap(Key::Telemetry);
            check(p.guidePage==1,"Tab opens First drives");
            p.mouse(0,0,0);
            auto before=g.car.hash();
            for(int page=1;page<guide::credits;page++){
                for(int i=0;i<guide::rows;i++){
                    if(!guide::preview(p)||p.guidePage!=page||p.cursor!=i)throw std::runtime_error("Wrong guide page");
                    capture(std::string(page==1?"challenge-":page==2?"station-":"advanced-")+std::to_string(i));
                    auto lesson=guide::lesson(p);
                    auto& demo=*p.example;
                    p.tap(Key::Space);auto hash=demo.car.hash();
                    p.tick(.06);
                    if(!p.examplePaused||demo.car.hash()!=hash)throw std::runtime_error("Clip pause failed");
                    p.tap(Key::Space);
                    auto& m=guide::motion[p.exampleIndex];
                    double lateral=0,slip=0,spin=0;
                    int frame=0;bool mid=false;
                    int crossed=0,detail=0;
                    while(p.exampleTime+.00001<m.seconds&&frame++<1100){
                        p.tick(1./60.);
                        auto pose=demo.car.frame();
                        auto& a=demo.car.state;
                        lateral=max(lateral,abs(dot(pose.r.b,a.v)));
                        for(auto& wh:a.wheels){
                            spin=max(spin,abs(wh.omega*wh.re-wh.surfaceSpeed));
                            slip=max(slip,abs(wh.slip));
                        }
                        if(demo.loc==Location::SplitGrade&&a.wheels[1].tire.band[1].surface==Surface::Ice)++crossed;
                        if(argc>2&&p.exampleIndex>=guide::special&&detail<6&&p.exampleTime>m.seconds*(.12+detail*.143)){
                            capture("detail-"+std::to_string(p.exampleIndex)+"-"+std::to_string(detail++));
                        }
                        double sample=demo.loc==Location::Flight?1.27:demo.loc==Location::Twin?7.53:
                            demo.loc==Location::Weightless?7.04:demo.loc==Location::Catch?4.03:
                            demo.loc==Location::Bowl?5.76:demo.loc==Location::Straight?1.74:m.seconds*.54;
                        if(!mid&&p.exampleTime>=sample){
                            mid=true;capture("mid-"+std::to_string(p.exampleIndex));
                        }
                    }
                    if(!mid||demo.run.size()!=int(m.seconds/spec::tick+1.e-8)||!demo.car.healthy()||!demo.data.empty())
                        throw std::runtime_error("Incomplete guide replay  "+std::to_string(demo.run.size())+" steps for "+lesson.title);
                    double water=0.;
                    for(auto& tr:demo.run.trails())if(tr.material==Surface::Water)water=max(water,tr.throwAmount);
                    auto& measures=demo.progress.field;
                    out<<"- "<<lesson.title<<" · "<<demo.run.size()<<" steps, "<<measures.longestDistance
                       <<" m flight, "<<measures.twoTicks*spec::tick<<" s lift, "<<lateral<<" m/s sideways, "
                       <<slip<<" slip, "<<spin<<" m/s spin, "<<water<<" water, "<<demo.car.damage()<<" damage.\n";
                    out.flush();
                    if(argc>2)capture("end-"+std::to_string(p.exampleIndex));
                    if(demo.loc==Location::Flight&&measures.longestDistance<5.)throw std::runtime_error("Preview short of the landing");
                    if(demo.loc==Location::Pole&&demo.car.state.shell.impactFrame.object!=2)throw std::runtime_error("Preview missed pole");
                    if(demo.loc==Location::Ice&&lateral<1.)throw std::runtime_error("Preview did not slide");
                    if(demo.loc==Location::Articulation&&!measures.twoTicks)throw std::runtime_error("Missing cross-axle lift");
                    if(demo.loc==Location::Ford&&!water)throw std::runtime_error("Dry ford");
                    if(demo.loc==Location::Bowl&&(!demo.round.finished()||demo.round.tipped()!=10))
                        throw std::runtime_error("Bowling tips "+std::to_string(demo.round.tipped())+" status "+std::to_string(int(demo.round.status)));
                    if(demo.loc==Location::Weightless&&(!demo.stunt.finished()||demo.stunt.airtime()<.70))
                        throw std::runtime_error("Loop preview missed flight");
                    if((demo.loc==Location::Twin||demo.loc==Location::Catch)&&!demo.crossing.finished())
                        throw std::runtime_error("Deck preview missed finish");
                    if(demo.loc==Location::Straight&&(demo.car.speed()>1.||demo.car.spec.road.weather!=Weather::Downpour))
                        throw std::runtime_error("Wet braking example");
                    if(demo.loc==Location::SplitGrade&&(demo.launchCM!=75||!crossed))throw std::runtime_error("Ice line");
                    guide::play(p,2.);
                    if(demo.run.size()||p.exampleTime!=0.)throw std::runtime_error("Clip did not loop");
                    p.tap(Key::Accept);
                    if(page==1){
                        if(p.screen!=Screen::Events||(p.book-1)*series::perPage+p.event!=lesson.id)throw std::runtime_error("Wrong event");
                    }else{
                        if(p.screen!=Screen::Stations||int(stations[p.station].loc)!=lesson.id||p.flying!=lesson.rolling)
                            throw std::runtime_error("Wrong start");
                        if(page==3){
                            if(p.selectedCM()!=m.cm||p.stationWeather!=m.weather||p.entrySpeed()!=int(std::round(m.speed*3.6))||
                               (p.packageMenu()&&p.loopChoice!=0)||(p.canAim()&&p.shotAngle()))
                                throw std::runtime_error("Incorrect setup in lesson handoff");
                            capture("launch-"+std::to_string(i));
                        }
                        p.tap(Key::Two);p.tap(Key::Space);
                    }
                    p.tap(Key::Back);
                    if(p.station||p.flying||p.book||p.event||p.stationChanges||g.car.hash()!=before||p.origin!=Screen::Home)
                        throw std::runtime_error("Edits leaked from preview");
                    p.tap(Key::Down);
                }
                p.tap(Key::Right);
            }
            check(p.guidePage==guide::credits,"Six challenge and twelve test area previews return to the same selection without starting a drive");
            capture("about");p.tap(Key::Accept);
            check(p.openFolder,"About opens the local folder on request");p.openFolder=false;
            auto hit=[&](Click what,int index){
                for(auto& h:p.hits)if(h.kind==what&&h.index==index){
                    auto r=h.area;
                    p.mouse(r.x+r.w*.5,r.y+r.h*.5,1);
                    return;
                }
                throw std::runtime_error("Missing mouse target");
            };
            hit(Click::Tab,2);capture("");
            hit(Click::Row,1);
            check(p.screen==Screen::Stations&&stations[p.station].loc==Location::IceGrade,"Mouse opens the hill start from Experiments");
            p.tap(Key::Back);p.tap(Key::Back);
            p.gamepad=true;
            Gamepad pad;PadState state;
            auto sample=[&](){pad.apply(p,state);p.tick(1./60.);};
            auto press=[&](PadKey k){state[k]=true;sample();state[k]=false;sample();};
            sample();press(PadKey::Up);press(PadKey::A);
            check(p.guidePage==1&&guide::preview(p),"Driver guide opens on the first challenge");
            press(PadKey::RB);capture("controller");
            press(PadKey::A);press(PadKey::A);
            check(p.screen==Screen::Drive&&g.loc==Location::Articulation&&g.flying,"Controller starts the rolling cross-axle exercise");
            press(PadKey::Menu);
            before=g.car.hash();auto ticks=g.run.size();
            p.tap(Key::Help);press(PadKey::RB);press(PadKey::Down);press(PadKey::A);
            press(PadKey::B);press(PadKey::B);
            check(p.screen==Screen::Pause&&g.car.hash()==before&&g.run.size()==ticks,"Guide exploration keeps the paused drive and replay");
            p.tap(Key::About);
            check(p.screen==Screen::Help&&p.guidePage==guide::credits,"The application menu opens the credits");
            std::cout<<"Guide checks passed\n";
        }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
    }
}

