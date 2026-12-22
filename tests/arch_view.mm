#include "loop_driver.hpp"
#include "gamepad.hpp"
#include "pilot.hpp"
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
            fs::path dir=argc>1?argv[1]:"runs/arch-view";
            fs::path profile=dir/("test-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
            fs::create_directories(profile);
            std::ofstream out(dir/"report.md");
            out<<"# High Loop controls and camera\n\n";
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
            auto press=[&](B key){
                state[key]=true;state.power=key==B::RT?1.:0.;state.brake=key==B::LT?1.:0.;
                pad.apply(p,state);state[key]=false;state.brake=state.power=0.;pad.apply(p,state);
            };
            auto stick=[&](double v){state.x=v;pad.apply(p,state);state.x=0;pad.apply(p,state);};
            p.tick(1./60.);capture("title");
            p.tap(K::Five);
            check(p.loopMenu()&&p.station==loopFirst&&p.flying,"5 opens High Loop on a rolling start");
            capture("first");
            p.tap(K::D);require(p.trialKit()->height()==94,"Raised trim");
            p.tap(K::D);require(p.trialKit()->height()==-12,"Circuit");
            capture("low");
            if(render)click(Click::KeyAction,int(K::D));else p.tap(K::D);
            check(!p.trialKit().has_value(),"My car uses the saved suspension");
            p.tap(K::Reset);p.tap(K::Back);
            p.gamepad=true;pad.apply(p,state);press(B::R3);
            check(p.loopMenu()&&p.trialKit()->height()==74,"R3 on the title opens High Loop with Raised");
            capture("pad");
            press(B::LB);require(p.area()==2,"Apron tab");
            press(B::RB);press(B::RB);require(p.area()==4&&p.flying,"Works tab");
            press(B::RB);require(p.building(),"Build tab");
            press(B::RB);require(p.passMenu()&&!p.flying,"North Pass tab");
            press(B::RB);require(p.area()==0&&!p.flying,"Full map tab");
            capture("full");
            if(render)click(Click::Place,loopFirst);else{for(int j=0;j<areas-3;++j)press(B::LB);}
            require(p.loopMenu()&&p.flying,"Tab wrap");
            auto personal=g.setup;
            press(B::Down);press(B::LT);press(B::LT);press(B::LT);
            check(p.entrySpeed()==131,"Three small LT taps take off 3 km/h");
            capture("float");
            press(B::A);
            auto first=g.car.hash();
            require(g.stunt.id==1&&g.car.spec.load.kit.height()==74,"Temporary suspension");
            for(int i=0;i<60;i++)p.step({});
            press(B::Left);stick(1.);press(B::B);press(B::Left);
            check(p.loopChoice==0&&p.entrySpeed()==131,"Cancelling leaves the current approach alone");
            press(B::B);press(B::Y);
            check(g.car.hash()==first&&g.setup==personal,"Y retries the same car and setup");
            capture("start");
            int crown=0,samples=0;
            double clearance=20.,worst=1.;
            V last=Z;
            int shot=0;
            constexpr int angles[]={12,37,71,90,120,165,180,210,239,270,303,330,348};
            for(int i=0;i<8000&&!g.stunt.done();++i){
                p.step({});p.time+=spec::tick;p.driveTime+=spec::tick;
                if(i%8)continue;
                p.previous=sample(g.car);p.dt=8*spec::tick;
                auto f=p.frame(double(w)/h);auto cam=f.camera;
                auto& a=g.car.state;
                if(!f.spot||p.screen!=S::Drive)throw std::runtime_error("Missing track camera");
                auto eye=cam.position;
                V focus=g.car.frame()*V{1.37,0,.68};
                V sight=unit(cam.target-eye);
                if(norm(cam.position-focus)<3.2||dot(sight,unit(focus-eye))<.894||
                  abs(dot(sight,cam.up))>.95||norm2(sight)<.999)
                    throw std::runtime_error("Camera lost the car at "+std::to_string(g.stunt.arc));
                worst=min(worst,dot(cam.up,last));last=cam.up;
                for(int j=0;j<20;j++){
                    arch::SurfacePoint q;
                    V ray=mix(eye,focus,j*.05);
                    if(arch::query(ray,1.,q))clearance=min(clearance,q.gap);
                }
                samples++;
                if(shot<int(std::size(angles))&&g.stunt.arc>=arch::sections()[angles[shot]].s){
                    auto index=angles[shot++];
                    capture("gate"+std::to_string(index));
                    if(index==180){
                        crown=g.run.size();
                        require(a.body.r.c.z<-.94&&cam.up.z<-.99&&loop::Loads(g.car).planted==0,"Inverted at top");
                        for(int v:{1,2,3,4}){p.config.view=v;capture("apex"+std::to_string(v));}
                        p.config.view=0;p.rig.rear=true;capture("rear");p.rig.rear=false;
                    }
                }
            }
            out<<"- "<<samples<<" chase frames. Minimum line of sight clearance "<<clearance
               <<" m. Smallest up vector dot product between consecutive frames "<<worst<<".\n";out.flush();
            check(g.stunt.finished()&&g.stunt.airtime()>.72&&clearance>.14&&worst>.985&&crown>0,
                  "Chase camera follows an uninterrupted clean loop over both verticals and the crown");
            capture("score");
            p.tap(K::Replay);g.playing=false;g.seek(crown);
            require(p.screen==S::Replay&&p.spotView().has_value(),"Replay spot view");
            capture("replay");
            p.tap(K::Overlay);
            check(!p.spotView(),"Hiding the HUD removes the second camera");
            capture("clean");p.tap(K::Overlay);p.tap(K::Back);
            press(B::Left);press(B::Down);stick(1.);
            check(p.trialKit()->height()==94&&p.station==loopFirst+2,"Left stick changes only the test setup");
            capture("speed");
            press(B::Down);press(B::X);press(B::Right);press(B::RT);
            check(p.fixedStart()&&!p.flying&&!p.entrySpeed(),"Zero to zero always starts from rest on the map");
            capture("box");
            press(B::Y);press(B::A);
            require(g.stunt.id==3&&!g.flying,"Standing test");
            loop::test::DriverAI robot;
            bool braking=false;
            for(int i=0;i<20000&&!g.stunt.done();i++){
                p.step(robot.drive(g));p.time+=spec::tick;
                if(g.stunt.stage==loop::Stage::Park&&g.stunt.distance<11.&&!braking){
                    capture("braking");braking=true;
                }
            }
            require(g.stunt.finished()&&braking,"Stop event");
            capture("finish");
            press(B::Left);press(B::Down);
            require(!p.fixedStart()&&p.flying,"Rolling again");
            capture("return");
            press(B::A);
            robot={};
            int n=0;
            for(int i=0;i<26000&&!g.stunt.done();i++){
                p.step(robot.drive(g));p.time+=spec::tick;
                if(n==0&&g.stunt.turnClear){capture("turn");++n;}
                if(n==1&&g.stunt.returning&&g.stunt.arc>111.55){capture("back");++n;}
            }
            check(g.stunt.finished()&&n==2&&g.setup==personal,"Two passes finish without changing the saved setup");
            capture("both");
            out<<"\n"<<frames<<" Metal frames at "<<w<<" × "<<h<<". "<<spots<<" included the track camera.\n";
            fs::remove_all(profile);
        }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
    return 0;
}
