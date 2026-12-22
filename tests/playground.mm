#include "apron_driver.hpp"
#include "gamepad.hpp"
#include "pilot.hpp"
#include "playground.hpp"
#include "tire_view.hpp"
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
            fs::path dir=argc>1?argv[1]:"runs/playground";
            fs::path profile=dir/("test-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
            fs::create_directories(profile);
            std::ofstream out(dir/"report.md");
            out<<"# The Apron controls\n\n";
            auto check=[&](bool ok,const char* why){require(ok,why);out<<"- "<<why<<".\n";out.flush();};
            int w=argc>2?atoi(argv[2]):1366,h=argc>3?atoi(argv[3]):768;
            std::unique_ptr<Renderer> render;
            if(w>0)render=std::make_unique<Renderer>(MTLCreateSystemDefaultDevice(),"client/road.metal");
            auto ptr=std::make_unique<Pilot>(profile);
            auto& p=*ptr;auto& g=p.game;
            int frames=0,spots=0;
            auto capture=[&](std::string name){
                if(!render)return;
                @autoreleasepool{
                    p.previous=sample(g.shown());p.rig.cut=true;
                    auto hash=g.shown().hash();
                    auto f=p.frame(double(w)/h);p.present(*render,w,h);
                    render->capture(g,f,w,h).png(dir/(name+".png"));
                    require(hash==g.shown().hash(),"Drawing changed physics");
                    for(auto& hit:p.hits)
                        require(hit.area.x+hit.area.w<=p.width+.1&&hit.area.y+hit.area.h<=p.height+.1,
                                "Action outside screen");
                    auto s=render->stats();
                    require(bool(s.insetWidth)==f.spot.has_value(),"Wrong inset count");
                    if(f.spot){require(s.insetWidth>100&&s.insetWidth<w/2,"View width");++spots;}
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
            auto press=[&](B key){state[key]=true;pad.apply(p,state);state[key]=false;pad.apply(p,state);};
            auto stick=[&](double v){state.x=v;pad.apply(p,state);state.x=0;pad.apply(p,state);};
            p.tick(1./60.);capture("title");
            p.tap(K::Four);
            check(p.screen==S::Stations&&p.station==apronFirst&&p.flying,"4 opens the Apron with a rolling start");
            capture("sweep");
            p.tap(K::Telemetry);
            check(p.area()==3&&p.flying,"High Loop is the fourth tab");
            p.tap(K::Telemetry);
            check(p.area()==4&&p.flying,"The Works is the fifth tab");
            p.tap(K::Telemetry);
            check(p.building(),"Build is the sixth tab");
            p.tap(K::Telemetry);
            check(p.passMenu()&&!p.flying,"North Pass is the seventh tab");
            p.tap(K::Telemetry);
            check(!p.area()&&!p.flying,"Tab returns to the previous start type at the full site");
            capture("course");
            if(render)click(Click::Place,apronFirst);
            else{for(int j=0;j<areas-2;j++)p.tap(K::PaintMinus);}
            require(p.area()==2&&p.flying,"Mouse to the Apron");
            p.tap(K::Down);p.tap(K::Down);p.tap(K::D);
            check(p.canAim()&&p.shotAngle()==-1,"A and D rotate a ball approach one quarter of a degree");
            capture("kick");
            if(render){click(Click::KeyAction,int(K::A));require(p.shotAngle()==0,"Mouse aim");}
            p.tap(K::Reset);p.tap(K::Back);
            p.gamepad=true;pad.apply(p,state);press(B::L3);
            check(p.station==stationIndex(Location::Kick)&&p.canAim(),"L3 on the title screen restores the previous Apron game");
            press(B::LB);require(p.area()==1,"Left tab");
            press(B::LB);require(p.area()==0,"Full site");
            press(B::LB);require(p.passMenu(),"Wrapped North Pass tab");
            press(B::LB);require(p.building(),"Build tab");
            press(B::LB);require(p.area()==4,"Bridge tab");
            press(B::LB);require(p.area()==3,"High Loop tab");
            press(B::LB);require(p.area()==2&&p.canAim(),"Apron remembers aim");
            for(int j=0;j<28;++j)stick(1);
            require(p.shotAngle()==-apron::angleMax,"Right angle bound");
            for(int j=0;j<48;++j)stick(-1);
            require(p.shotAngle()==apron::angleMax,"Left angle bound");
            press(B::Y);
            check(p.shotAngle()==0&&p.flying,"Y restores both the suggested start and the direction");
            for(int j=0;j<12;++j)stick(1.);
            capture("aim");
            press(B::A);
            auto initial=g.car.hash();
            require(g.round.id==2&&g.launchAngle==-12,"Launch");
            for(int i=0;i<33;i++)p.step({});
            press(B::Y);
            check(initial==g.car.hash(),"Retry keeps the chosen angle and speed");
            press(B::Left);stick(1.);press(B::B);
            require(initial==g.car.hash(),"Changing aim and cancelling moved the car");
            press(B::Left);
            check(p.shotAngle()==-12,"Returning to the map reads the active launch");
            press(B::B);
            int after=0,tracked=0;
            double closest=1.;
            for(int i=0;i<apron::count;i++){
                p.enter(S::Home);p.tap(K::Four);
                p.chooseStation(apronFirst+i);
                p.tap(K::Reset);
                int speed=apron::demo::entry[i];
                if(speed)for(int j=0;j<speed-int(std::round(3.6*start(apron::location(i)).flying));j++)p.tap(K::FrameNext);
                for(int j=0;j<-apron::demo::direction[i];j++)p.tap(K::D);
                capture("area-"+std::to_string(i));
                p.tap(K::Accept);
                require(p.screen==S::Drive&&g.round.id==i,"Selected game");
                auto prefix=std::to_string(i)+"-";
                p.config.view=0;
                capture(prefix+"launch");
                bool prior=false;
                for(int j=0;j<17000&&!g.round.done();j++){
                    p.step(apron::demo::controls(g));p.driveTime+=spec::tick;
                    auto& r=g.round;
                    if(!prior&&apron::tests[i].at.x-r.nose<9.){
                        capture(prefix+"approach");prior=true;
                    }
                    if(r.first>=0){
                        if(apron::ballEvent(i)){
                            auto& t=apron::tests[i];
                            int k=int(site().apronFirst)+t.first;
                            auto& m=site().markers[k];
                            auto pose=g.shown().state.markers.pose(m,k);
                            V ball=pose.p+pose.r.c*m.balance();
                            if(ball.x<=t.end.x){
                                auto lens=playground::actionCamera(g);
                                require(lens.has_value(),"Lost ball camera before target");
                                // Live inset and the narrower half of a 16:9 comparison.
                                for(double width:{1648.,800.}){
                                    auto cam=*lens;
                                    if(width<900.)cam.fov=clamp(cam.fov*1.16*900./width,34.,71.);
                                    auto p=tires::Projection(cam,width,900).pixel(ball);
                                    require(p.has_value(),"Ball traveled behind camera");
                                    closest=std::min({closest,p->x/width,1.-p->x/width,p->y/900.,1.-p->y/900.});
                                    require(closest>.06,"Ball outside safe area before finish");
                                }
                                ++tracked;
                            }
                        }
                        int dt=r.ticks-r.first;
                        if(dt==91)capture(prefix+"touch");
                        if(dt==506)capture(prefix+"run");
                        if(i==2&&dt==856){
                            p.config.view=1;capture("cockpit");
                            p.config.view=0;p.diagnostics=4;capture("telemetry");p.diagnostics=0;
                            p.hideHUD=true;capture("clean");require(!p.spotView(),"Hidden HUD");p.hideHUD=false;
                        }
                        if(dt==1702)capture(prefix+"late");
                    }
                }
                auto& r=g.round;
                if(!r.finished()||apron::award(i,r.value)!=3)
                    throw std::runtime_error(std::string(start(g.loc).label)+" score "+std::to_string(r.value));
                require(r.persisted&&r.newBest,"Personal best");
                capture(prefix+"result");
                if(i==2||i==5){
                    p.tap(K::Replay);require(p.screen==S::Replay,"Replay");
                    p.seek(r.first+554);capture(prefix+"replay");
                    p.seek(10);require(!p.spotView(),"Close up appeared before shot");
                    p.tap(K::Back);require(p.screen==S::Drive,"Return to run");
                    after++;
                }
                if(render&&i==0){capture("retry");click(Click::KeyAction,int(K::Reset));}
                else press(B::Y);
                require(!g.round.done()&&g.round.first<0&&!g.car.state.markers.count,"Restage props");
            }
            check(tracked>3000,"Follow the kick, curling stone and bowling ball all the way to the target");
            out<<"\n"<<tracked<<" positions in both views. The ball center stayed at least "
               <<closest*100.<<"% from the nearest edge.\n\n";
            check(g.arcade.medals()==18,"Six successful drives retain all eighteen medals");
            check(after==2,"Aiming and bowling can both be scrubbed and resumed");
            p.tap(K::Map);
            capture("complete");
            auto fresh=std::make_unique<Pilot>(profile);
            check(fresh->game.arcade.best==g.arcade.best,"The same six records appear in a new game");
            if(render){
                require(spots>=19,"Missing shot camera");
                out<<"\n"<<frames<<" frames at "<<w<<" × "<<h<<". "<<spots<<" live inset views. "
                    "Rendering left every state unchanged.\n";
            }
            std::cout<<frames<<" frames, "<<spots<<" closeups, "<<g.arcade.medals()<<" medals\n";
            return 0;
        }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
}
