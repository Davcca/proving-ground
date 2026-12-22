#include "lane_driver.hpp"
#include "pilot.hpp"
#include "gamepad.hpp"
#include "draw.hpp"
#include <iomanip>
#include <iostream>
#include <fstream>
#include <chrono>
using namespace pg;
using namespace pg::art;
namespace b=pg::builder;
using K=Key;
using B=PadKey;
void verify(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
int main(int argc,char** argv){
    @autoreleasepool{
        try{
            [NSApplication sharedApplication];
            fs::path dir=argc>1?argv[1]:"runs/roller-view";fs::create_directories(dir);
            int w=argc>2?atoi(argv[2]):1440,h=argc>3?atoi(argv[3]):810;
            std::ofstream out(dir/"report.md");
            out<<"# Belts on screen\n\n";
            auto check=[&](bool ok,const char* why){verify(ok,why);out<<"- "<<why<<".\n"<<std::flush;};
            auto profile=dir/("test-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
            fs::create_directories(profile);
            Renderer render(MTLCreateSystemDefaultDevice(),"client/road.metal");
            auto ptr=std::make_unique<Pilot>(profile);
            auto& p=*ptr;auto& g=p.game;
            auto capture=[&](std::string name,std::optional<Camera> point={},bool hide=false){
                @autoreleasepool{
                    auto hash=g.shown().hash();
                    p.previous=sample(g.shown());p.rig.cut=true;
                    auto f=p.frame(double(w)/h);if(point)f.camera=*point;
                    if(hide)f.hideCar=true;
                    p.present(render,w,h);
                    auto pixels=render.capture(g,f,w,h);
                    if(!name.empty())pixels.png(dir/(name+".png"));
                    verify(hash==g.shown().hash(),"Drawing changed physics");
                    for(auto& hit:p.hits)
                        verify(hit.area.x>=-.1&&hit.area.y>=-.1&&hit.area.x+hit.area.w<=p.width+.1&&hit.area.y+hit.area.h<=p.height+.1,
                            "Mouse target outside view");
                    return pixels;
                }
            };
            auto& e=p.editor;
            p.gamepad=true;
            Gamepad pad;PadState input;pad.apply(p,input);
            auto press=[&](B key){input[key]=true;pad.apply(p,input);input={};pad.apply(p,input);};
            press(B::Left);
            for(int i=22;i<b::choices;i++)press(B::Left);
            check(p.building()&&e.draft.plan==b::preset(22),"The controller reaches Split belts from the title");
            capture("build");
            press(B::Left);capture("one");
            press(B::Left);capture("stop");
            press(B::Right);press(B::Right);
            press(B::Down);press(B::Down);press(B::Down);
            check(e.row==LaneEditor::Height&&e.label(e.row)=="Both left","Shape control lists the free corners");
            press(B::Y);
            check(e.bay().level==-3&&e.label(e.row)=="Both right","Mirror changes both belts");
            for(int i=0;i<4;i++)press(B::Right);
            check(e.label(e.row)=="Both front"&&e.draft.plan.valid(),"Symmetric rigs remain selectable after mirroring");
            press(B::Right);press(B::Right);press(B::Right);
            check(e.bay().level==10&&e.draft.plan.valid(),"Change equivalent mass to 152 kg per belt");
            p.tap(K::Inspect);p.tap(K::Inspect);capture("heavy");
            for(int i=0;i<8;i++)p.tap(K::UndoLane);
            check(e.draft.plan==b::preset(22),"Undo restores the launch");
            press(B::A);
            check(p.onLane()&&abs(g.car.frame().p.x-rollerStart)<.001&&!g.flying,"Standing car starts over the rig");
            for(int i=0;i<2400;i++){
                Driver u;u.analog=true;
                if(i>=350)u.power=.35;
                p.step(u);
                if(i==320)capture("start");
                if(i==1070)capture("drive");
            }
            capture("out");
            check(g.passage.eight>2.&&g.passage.eight<3.2&&g.run.hasBelts()&&
                 g.passage.throttle>.69&&g.passage.throttle<.74,"8 m clock waits for 5% throttle and records a crossing");
            p.tap(K::Replay);g.playing=false;p.seek(1030);
            auto& ex=p.experiment;
            auto before=g.car.hash();p.tap(K::W);
            check(p.screen==Screen::Repeat&&ex.request.factor==variation::LaneShape&&ex.request.value==variation::lockBelts,
                  "Replay offers to lock the belts");
            capture("lock");p.tap(K::Accept);
            auto job=ex.job;
            verify(job&&job->finished.wait_for(std::chrono::seconds(120))==std::future_status::ready,"Paired solve timeout");
            p.tick(0.);
            check(ex.ready()&&job->result.original==before&&job->result.a.beltWork>1000.&&job->result.b.beltWork==0.&&
                  job->result.b.eight<job->result.a.eight&&ex.kind(ex.tab)==15,"Paired measurements isolate belt work");
            capture("power");p.tap(K::Accept);
            check(p.paired()&&p.plot.open&&p.plot.group==telemetry::BeltSpeed&&g.playback==.25&&
                  job->original->shown().state.drums.active&&!g.shown().state.drums.active,
                  "Paired belt speeds at quarter speed, one side with locked drums");
            capture("compare");
            check(&p.plot.primary(g)==&job->original->run,"Original on the coloured graph when the test locks the belts");
            p.plot.next(1,g);capture("work");
            check(p.plot.group==telemetry::BeltEnergy,"Net work follows speed in the graph list");
            p.plot.next(1,g);
            check(p.plot.group==telemetry::Load,"Graph cycle wraps with two optional belt graphs");
            p.tap(K::Strip);p.tap(K::Overlay);capture("paired");
            p.tap(K::Back);p.tap(K::Back);p.tap(K::Back);
            check(g.car.hash()==before&&p.onLane(),"Closing the test restores the run");
            p.hideHUD=true;
            auto plan=b::preset(20);
            b::demo::stage(g,plan);p.driveStart();
            auto& a=g.car.state;
            V axis{b::begin+12.,b::center+.79,0.};
            const double height=5.1,fov=41.;
            Camera close{axis+Z*height,axis,X,fov};
            double pixel=2.*height*std::tan(fov*deg*.5)/h;
            auto measure=[&](double travel,const std::string& name){
                a.drums.used=15;a.drums.rotors[0].travel=travel;
                auto snap=capture(name,close,true);
                int hits=0;double sum=0.;
                for(int row=0;row<h;row++){
                    double x=(h*.5-row-.5)*pixel;
                    if(abs(x)>1.38)continue;
                    double amount=0.;
                    for(int i=-5;i<=5;i++){
                        auto k=4*(row*w+w/2+i);
                        amount+=abs(int(snap.bytes[k])-int(snap.bytes[k+2]));
                    }
                    if(amount/11.>54.){++hits;sum+=x;}
                }
                check(hits*pixel>.08&&hits*pixel<.17,"Calibrated centre stripe visible");
                double position=sum/hits;
                out<<std::setprecision(9)<<"- Belt travel "<<travel<<" m, stripe position "<<position<<" m.\n"<<std::flush;
                verify(abs(position-std::remainder(travel,3.))<max(.010,pixel*2.1),"Timing stripe out of phase");
            };
            measure(0.,"still");measure(.708,"advance");measure(-.522,"reverse");measure(103260.186,"distance");
            b::demo::stage(g,plan);p.driveStart();
            V center{b::begin+8.,b::center,0.};
            capture("rig",Camera{center+V{-10.,-5.,6.},center,Z,54.},true);
            capture("plan",Camera{center+Z*14.,center,Y,44.},true);
            out<<"\nPASS\n";
            return 0;
        }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
}
