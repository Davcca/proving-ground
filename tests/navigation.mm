#include "navigator_driver.hpp"
#include "pilot.hpp"
#include "gamepad.hpp"
#include <fstream>
#include <iostream>

using namespace pg;
using namespace pg::art;
using K=Key;
using B=PadKey;
using S=Screen;
using L=Location;
int main(int argc,char** argv){
    @autoreleasepool{
        try{
            [NSApplication sharedApplication];
            fs::path dir=argc>1?argv[1]:"runs/navigation";fs::create_directories(dir);
            std::ofstream out(dir/"report.md");
            out<<"# Directions from the map\n\n";
            auto require=[](bool ok,std::string msg){if(!ok)throw std::runtime_error(msg);};
            auto check=[&](bool ok,const char* why){require(ok,why);out<<"- "<<why<<".\n";out.flush();};
            auto owner=std::make_unique<Pilot>();
            auto& p=*owner;auto& g=p.game;
            auto& nav=p.navigator;
            Gamepad pad;PadState state;
            p.gamepad=true;pad.apply(p,state);
            auto press=[&](B key){state[key]=true;pad.apply(p,state);state[key]=false;pad.apply(p,state);};
            auto click=[&](K key){
                for(auto& hit:p.hits)if(hit.kind==Click::KeyAction&&hit.index==int(key)){
                    auto r=hit.area;p.mouse(r.x+r.w*.5,r.y+r.h*.5,1);return;
                }
                throw std::runtime_error("Missing mouse target "+std::to_string(int(key)));
            };
            Renderer render(MTLCreateSystemDefaultDevice(),"client/road.metal");
            int images=0;
            auto capture=[&](std::string title,int w=1536,int h=864){
                @autoreleasepool{
                    auto hash=g.car.hash();
                    p.previous=sample(g.shown());p.rig.cut=true;
                    auto f=p.frame(double(w)/h);p.present(render,w,h);
                    render.capture(g,f,w,h).png(dir/(title+".png"));
                    for(auto& hit:p.hits)require(hit.area.x+hit.area.w<=p.width+.1&&hit.area.y+hit.area.h<=p.height+.1,
                        "Action outside screen on "+title);
                    require(hash==g.car.hash(),"Navigation altered the car on "+title);++images;
                }
            };
            p.tick(1./60.);
            p.tap(K::Map);
            check(!nav.available(p),"A menu without a live car offers starts only");
            p.tap(K::Back);
            p.launch(Mode::Free,L::Loop,false);
            p.driveTime=10.;
            auto ref=std::make_unique<Game>();
            ref->restart(Mode::Free,L::Loop,false);
            uint64_t before=g.car.hash();
            auto flags=g.flags;
            press(B::Left);p.chooseStation(stationIndex(L::AllFour));
            check(p.screen==S::Stations&&nav.available(p),"D-pad left opens Test areas for the current car");
            capture("loop");
            press(B::Options);
            check(nav.planning&&nav.preview.valid()&&!nav.active(),"Options plots a route without accepting it");
            capture("plot");
            press(B::Y);
            check(!nav.preview.marks,"Road arrows are optional");
            p.scroll(1.);press(B::Down);
            require(stations[p.station].loc==L::AllFour,"A preview changed its destination");
            press(B::B);
            check(!nav.active()&&!nav.planning&&p.screen==S::Stations,"B discards the preview");
            p.chooseStation(stationIndex(L::Garden));
            press(B::L3);press(B::R3);p.tap(K::W);
            require(p.stationChanges&&p.stationWeather!=g.setup.road.weather,"Could not stage settings");
            capture("quarry",1152,768);
            click(K::Options);
            capture("destination",1152,768);
            press(B::A);
            check(nav.active()&&p.screen==S::Drive&&g.car.hash()==before&&g.flags==flags&&
                nav.current.field->place==L::Garden&&!g.run.size()&&g.setup.road.weather==Weather::Clear,
                "Plotting from Free drive preserves the car, recording, assists and weather");
            require(g.car.hash()==ref->car.hash(),"Reference did not match at launch");
            capture("start");
            for(int i=0;i<11500;i++){
                Driver in{0.,i<2500?.52:0.,i>=2500&&i<4000?.46:0.,0.,true};
                p.step(in);ref->tick(in);p.time+=spec::tick;
                if(i%10==0)p.frame(16./9.);
                if(i==2350)capture("continue");
                if(i==5350)capture("reroute");
            }
            check(nav.changes>0&&nav.current.valid()&&g.car.hash()==ref->car.hash()&&ref->run.size()==g.run.size(),
                "A deliberate wrong turn replans without changing a single control or physics outcome");
            auto active=nav.current.field;
            p.config.view=1;capture("cab");
            auto guided=render.instruments();guided.png(dir/"display.png");
            p.hideHUD=true;
            capture("clean");
            check(render.instruments().bytes==guided.bytes,"Hiding the HUD leaves directions on the physical centre display");
            p.diagnostics=1;
            capture("instruments");
            require(render.instruments().bytes!=guided.bytes,"Telemetry did not replace the map");
            p.hideHUD=false;p.diagnostics=0;
            p.config.view=0;
            p.tap(K::Map);p.chooseStation(stationIndex(L::Bowl));p.tap(K::Options);
            capture("replace");
            p.tap(K::Back);p.tap(K::Back);
            check(p.screen==S::Drive&&nav.current.field==active,"Cancelling a replacement keeps the old destination");
            p.tap(K::Back);p.tap(K::Build);capture("editor");
            click(K::Options);capture("builder");
            press(B::X);
            check(p.screen==S::Pause&&!nav.active()&&g.car.hash()==ref->car.hash(),
                "X clears directions from Build and returns to a paused drive");
            p.tap(K::Back);
            p.launch(Mode::Free,L::Pits,false);
            p.tap(K::Map);p.chooseStation(stationIndex(L::Width));p.tap(K::Options);
            capture("close");
            click(K::Accept);
            check(nav.active()&&p.screen==S::Drive,"The mouse accepts a route");
            double distance=nav.current.route.length();
            for(int i=0;i<18000&&nav.arrival<0.;i++){
                p.step(directions::test::follow(g.car,nav.current.route));
                p.time+=spec::tick;p.driveTime+=spec::tick;
                if(i%8==0)p.frame(16./9.);
                if(i==2100)capture("approach");
            }
            capture("arrival");
            check(nav.arrival>=0.&&g.loc==L::Pits&&!g.car.damage()&&g.run.size()>1000,
                "The route ends at the gate without changing the original start or awarding a score");
            out<<"\nThe trip from the pit lane to the narrowing gates covered a suggested "<<distance
               <<" m. Reached the marker in "<<g.run.size()*spec::tick<<" s. Wrote "<<images<<" Metal images.\n";
            p.time+=6.;p.frame(16./9.);
            require(!nav.active(),"The arrival card stayed on");
            p.launch(Mode::Free,L::DryGrade,false);
            p.tap(K::Map);p.chooseStation(stationIndex(L::Descent));p.tap(K::Options);capture("ice-line");
            p.tap(K::Accept);
            require(nav.current.valid(),"Missing summit route");
            auto frost=g.car.spec.road;frost.weather=Weather::Frost;
            auto cold=nav.current.route.cues(frost);
            auto first=std::find_if(cold.begin(),cold.end(),[](auto& a){return !a.turn;});
            check(first!=cold.end()&&first->label==std::string("Ice")&&
                 first->begin==nav.current.route.length(),"Freezing fog produces an immediate ice prompt on the asphalt approach");
            bool hill=false,bend=false,snow=false,ice=false;
            for(int i=0;i<24000&&nav.arrival<0.;++i){
                p.step(directions::test::follow(g.car,nav.current.route));
                p.time+=spec::tick;p.driveTime+=spec::tick;
                if(i%20)continue;
                p.frame(16./9.);
                std::string surface=nav.alerts[0].label?nav.alerts[0].label:"";
                if(!hill&&surface=="Steep climb"){
                    capture("grade");hill=true;
                }
                if(!bend&&nav.alerts[1].label&&nav.alerts[1].distance>3.){
                    capture("turn");bend=true;
                }
                if(!snow&&surface=="Snow"){
                    capture("snow");snow=true;
                }
                if(!ice&&surface=="Ice"){
                    capture("ice");
                    p.config.view=1;capture("ice-inside");
                    render.instruments().png(dir/"ice-display.png");
                    ice=true;
                }
            }
            check(hill&&bend&&snow&&ice&&nav.arrival>=0.&&nav.changes==0&&g.car.healthy()&&g.car.damage()<.001,
                  "The ascent, turn, snow and ice prompts follow the surfaces during a drive over the summit");
            out<<"\nReached the summit entrance in "<<g.run.size()*spec::tick<<" s. "<<images<<" total captured views.\n";
            p.launch(Mode::Lap);
            p.tap(K::Map);
            require(!nav.available(p),"A timed lap offers a route");
            return 0;
        }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
}
