#include "lane_driver.hpp"
#include "pilot.hpp"
#include "gamepad.hpp"
#include "draw.hpp"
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
            fs::path dir=argc>1?argv[1]:"runs/kick-view";fs::create_directories(dir);
            int w=argc>2?atoi(argv[2]):1440,h=argc>3?atoi(argv[3]):810;
            std::ofstream out(dir/"report.md");
            out<<"# Skid recovery on screen\n\n";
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
            for(int i=19;i<b::choices;i++)press(B::Left);
            check(p.building()&&e.draft.plan==b::preset(19),"The layout selector reaches Catch the slide on a fresh profile");
            capture("build");
            press(B::Down);press(B::Down);press(B::Down);
            check(e.row==LaneEditor::Height&&e.label(e.row)=="765 mm","Travel displayed in millimetres");
            press(B::Y);press(B::Right);
            check(e.bay().level==-10&&e.label(LaneEditor::Profile)=="Kick right","Mirror changes direction and travel reaches 850 mm");
            capture("mirror");
            press(B::Left);press(B::Y);press(B::A);
            check(p.onLane()&&g.car.spec.road.track==b::preset(19).track,"Restored plan reaches the solver");
            capture("start");
            auto& a=g.car.state;
            int slide=-1;
            for(int i=0;i<9600&&!g.passage.done();i++){
                g.tick(b::demo::controls(g,19));
                if(i==875)capture("warning");
                if(a.shuttles.used&&slide<0)slide=i;
                if(slide>=0){
                    if(i==slide+56)capture("shove");
                    if(i==slide+231)capture("drift");
                    if(i==slide+1135)capture("steady");
                }
            }
            check(g.passage.recovery.catches==1&&g.passage.tally.gates()==7,"Full recovery and seven clean gates");
            capture("clear");
            p.tap(K::Map);
            capture("last");p.tap(K::Back);
            p.tap(K::Replay);g.playing=false;p.seek(slide+56);
            auto& ex=p.experiment;
            auto before=g.car.hash();p.tap(K::W);
            check(p.screen==Screen::Repeat&&ex.request.factor==variation::LaneShape&&ex.request.value==variation::lockPlates,
                  "Replay offers to lock the plate");
            capture("lock");p.tap(K::Accept);
            auto job=ex.job;
            verify(job&&job->finished.wait_for(std::chrono::seconds(120))==std::future_status::ready,"Paired solve timeout");
            p.tick(0.);
            check(ex.ready()&&job->result.original==before&&job->result.a.kickJ>5000.&&job->result.b.kickJ==0.&&ex.kind(ex.tab)==14,
                  "Paired measurements isolate plate work");
            capture("skid");p.tap(K::Accept);
            check(p.paired()&&p.plot.open&&p.plot.group==telemetry::Scrub&&g.playback==.25&&
                  job->original->shown().state.shuttles.active&&!g.shown().state.shuttles.active,
                  "Paired lateral slip at quarter speed, one plate live and one locked");
            capture("compare");p.tap(K::Strip);p.tap(K::Overlay);
            capture("paired");
            p.tap(K::Back);p.tap(K::Back);p.tap(K::Back);
            check(g.car.hash()==before&&p.onLane(),"Closing the test restores the run");
            p.hideHUD=true;
            auto plan=b::preset(19);plan.track.bays[0].left=uint8_t(Surface::Snow);
            b::demo::stage(g,plan);p.driveStart();
            V axis{b::begin+14.5,b::center,0.};
            const double height=6.8,fov=40.;
            Camera close{axis+Z*height,axis,X,fov};
            auto position=[&](double now,std::string name){
                a.clock=now;
                auto snap=capture(name,close,true);
                double pixel=2.*height*std::tan(fov*deg*.5)/h;
                // A short row of samples 1 m ahead of the plate centre,
                // between the chevrons and the fixed steel guide.
                auto green=[&](int i){
                    double mean=0.;
                    for(int j=-4;j<=4;j++){
                        int row=h/2-int(1.02/pixel)+j;
                        mean+=snap.bytes[4*(row*w+i)+1]/9.;
                    }
                    return mean;
                };
                double x=a.shuttles.read(plan.track,0,now).offset;
                int centre=w/2-int(std::round(x/pixel));
                int span=int(.19/pixel);
                double white=green(centre-span),black=green(centre+span);
                verify(white>black+65.,"Lost visible split surface");
                int edge=centre-span;
                while(edge<centre+span&&green(edge)>(white+black)*.5)++edge;
                double split=(w/2.-edge)*pixel;
                out<<"| "<<name<<" | "<<x*1000.<<" | "<<split*1000.<<" | "<<abs(split-x)*1000.<<" |"<<std::endl;
                verify(abs(split-x)<max(.012,2.1*pixel),"Moving split differs from tire contact");
                return snap;
            };
            out<<"\n| Phase | Physical split mm | Rendered split mm | Difference mm |\n|---|---:|---:|---:|\n";
            position(1.,"idle");
            a.shuttles.contact(0,2,3500.,13.,1.);
            position(1.1025,"half");position(1.225,"held");
            a.shuttles.advance(1.48);position(1.89,"return");
            a.shuttles.advance(2.31);position(2.31,"home");
            std::cout<<"Skid controls, timing, paired graphs and travelling split passed.\n";
        }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
}
