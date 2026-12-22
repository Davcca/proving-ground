#include "gamepad.hpp"
#include "pilot.hpp"
#include "stack_view.hpp"
#include "tire_view.hpp"
#include <iostream>
#include <fstream>
#include <chrono>
using namespace pg;
using namespace pg::art;
using B=PadKey;
using K=Key;
using L=Location;
using S=Screen;
namespace v=pg::variation;
namespace {
void require(bool ok,const std::string& msg){if(!ok)throw std::runtime_error(msg);}
}
int main(int argc,char** argv){
    @autoreleasepool{
        try{
            [NSApplication sharedApplication];
            fs::path dir=argc>1?argv[1]:"runs/stack-view";
            fs::create_directories(dir);
            std::ofstream out(dir/"report.md");
            out<<"# Aiming at tire stacks\n\n";
            auto check=[&](bool ok,const char* why){require(ok,why);out<<"- "<<why<<".\n"<<std::flush;};
            int w=argc>2?atoi(argv[2]):1280,h=argc>3?atoi(argv[3]):720;
            Renderer render(MTLCreateSystemDefaultDevice(),"client/road.metal");
            auto ptr=std::make_unique<Pilot>();
            auto& p=*ptr;auto& g=p.game;
            p.asynchronous=false;
            Gamepad pad;PadState input;pad.apply(p,input);
            auto press=[&](B key){input[key]=true;pad.apply(p,input);input[key]=false;pad.apply(p,input);};
            auto lean=[&](double v){input.x=v;pad.apply(p,input);input.x=0;pad.apply(p,input);};
            int views=0;
            auto draw=[&](const std::string& name){
                @autoreleasepool{
                    auto hash=g.shown().hash();
                    p.rig.cut=true;p.previous=sample(g.shown());
                    auto f=p.frame(double(w)/h);p.present(render,w,h);
                    auto frame=render.capture(g,f,w,h);
                    if(argc>2)frame.png(dir/(name+".png"));
                    for(auto& hit:p.hits)
                        require(hit.area.x+hit.area.w<=p.width+.1&&hit.area.y+hit.area.h<=p.height+.1,
                                "Out of bounds button in "+name);
                    require(hash==g.shown().hash(),"Drawing changed physics");
                    if(p.paired())require(f.original&&f.original->playHead==g.playHead,"Unsynchronised impact");
                    views++;
                }
            };
            p.enter(S::Stations);p.chooseStation(stationIndex(L::Dock));
            p.tap(K::Reset);p.gamepad=true;
            check(p.lineMenu()&&!p.selectedCM()&&p.flying,"The docks open on the normal slalom");
            draw("dock");lean(-1.);
            check(p.selectedCM()==511,"One left stick input lines up with the left post");
            draw("left");
            lean(1.);lean(1.);
            check(p.selectedCM()==-511,"The right line is available");
            draw("right");p.tap(K::A);p.tap(K::A);
            check(p.selectedCM()==511,"A and D reach the same three positions");
            press(B::A);
            auto before=g.car.hash();
            check(p.screen==S::Drive&&g.launchCM==511&&g.loc==L::Dock,"Launch retains the selected post");
            g.flags=Controls::Raw;g.playing=false;
            check(!p.spotView(),"No inset thirty metres from the stack");
            int k=3,first=-1,high=-1,force=-1,seen=0;
            double top=0.,maximum=0.,margin=1.;
            auto& o=site().objects[site().bundles[k]];
            require(abs(o.center.y-g.car.frame().p.y)<.01,"Left edge position");
            int steps=0;
            for(int t=1;t<=2850;t++){
                g.tick({.analog=true});steps=t;
                auto& s=g.car.state;
                auto& stack=s.bundles.stacks[k];
                if(first<0&&stack.peak>0.)first=t;
                if(stack.peak>top){top=stack.peak;high=t;}
                if(s.shell.contact>maximum){maximum=s.shell.contact;force=t;}
                if(auto shot=p.spotView()){
                    if(!seen)draw("approach");
                    require(shot->post==k,"Camera switched to opposite door");
                    for(int i=0;i<5;i++){
                        V point=s.bundles.tier(o,i).center;
                        auto pin=tires::Projection(shot->camera,1648,900).pixel(point);
                        require(bool(pin),"Post behind camera");
                        margin=min(margin,min(min(pin->x/1648.,pin->y/900.),min(1.-pin->x/1648.,1.-pin->y/900.)));
                    }
                    seen++;
                }else if(first>0&&t-first<50)require(false,"No camera during strike");
                if(first>=0&&t==first+16)draw("contact");
                if(first>=0&&t==first+420)break;
            }
            check(first>0&&force>=first-2&&high>=first&&top>.06&&margin>.14,"All five tires remain in frame during the hit");
            check(g.car.state.bundles.touched==(1u<<k)&&g.car.healthy(),"Only the intended stack moved");
            draw("settled");
            out<<"- "<<seen<<" camera samples. Nearest tire centre was "<<100*margin<<"% from the image edge.\n"
               <<"- First movement at "<<first*spec::tick<<" s. Peak shift "<<1000.*top<<" mm at "
               <<high*spec::tick<<" s. Peak force "<<maximum*.001<<" kN at "<<force*spec::tick<<" s.\n";
            auto live=g.car.hash();
            p.tap(K::Replay);g.playing=false;
            p.seek(high);
            check(p.spotView()&&g.shown().state.bundles.stacks[k].peak==top,"Replay restores peak displacement");
            draw("replay");
            p.hideHUD=true;check(!p.spotView(),"Hiding controls also hides the inset");p.hideHUD=false;
            press(B::L3);auto& ex=p.experiment;
            check(p.screen==S::Repeat&&ex.source.stacks&&ex.source.fresh&&ex.source.offsetCM==511&&
                  ex.request.factor==v::TireStacks&&!ex.request.value,"What if suggests a fixed post");
            draw("question");
            press(B::Left);require(ex.request.value==1,"Strapped selection");
            press(B::Right);press(B::A);
            auto job=ex.job;
            require(job&&job->finished.wait_for(std::chrono::seconds(150))==std::future_status::ready,"Stack solve timeout");
            p.tick(0.);
            check(ex.ready()&&ex.kind(ex.tab)==10&&job->result.a.stackTravel==top&&job->result.b.stackTravel==0.,
                  "Stacks page compares moving and rigid supports at identical inputs");
            draw("response");press(B::A);
            check(p.paired()&&p.plot.open&&p.plot.group==telemetry::Strike&&p.plot.groups(g)==telemetry::DeckTorque+2&&
                  p.plot.hasStacks(g)&&!p.plot.hasSqueeze(g),
                  "Both cars open at the largest force difference with both stack graphs available");
            draw("force");
            p.seek(high);p.tap(K::Strip);draw("pair");
            auto pair=p.frame(double(w)/h);
            require(norm(pair.camera.target-o.center)<1.15&&norm(pair.camera.target-pair.originalCamera.target)<.001,
                    "Cameras do not share an impact point");
            p.tap(K::Strip);p.plot.solo=-1;
            p.plot.next(1,g);
            check(p.plot.group==telemetry::StackTravel&&!p.plot.wheelSelected(),"Next graph is tire movement");
            draw("travel");
            check(p.plot.peakValue>120.&&p.plot.peak>=first,"Movement stays visible even when the test post is fixed");
            p.plot.next(1,g);
            check(p.plot.group==telemetry::StackWork&&!p.plot.wheelSelected(),"Next graph is work and losses");
            draw("work");
            check(p.plot.peakValue>10.,"The work trace also follows the moving stack");
            p.plot.next(1,g);
            check(p.plot.group==telemetry::Load,"Graph order wraps to wheel loads");
            p.tap(K::Back);p.tap(K::Back);
            check(p.screen==S::Replay&&g.car.hash()==live&&g.playHead==high&&g.run.size()==steps,
                  "Original car, energy and time restored on return");
            p.tap(K::Reveal);
            check(p.screen==S::Lab&&g.lab&&g.lab->clip.object==site().bundles[k],"Review impact identifies the correct tire stack");
            auto& lab=*g.lab;
            lab.seek(int(std::round((high*spec::tick-lab.clip.frames.front().clock)/spec::tick)));
            check(lab.view.state.bundles.stacks[k].peak==top&&p.bench.showTarget(lab),"Lab tracks all layers at peak movement");
            draw("lab");
            p.tap(K::S);p.tap(K::Camera);
            check(p.bench.sectionView&&p.bench.cutAxis==1,"Section through the post");
            draw("section");p.tap(K::S);p.tap(K::Back);
            p.tap(K::Back);p.tap(K::Reset);
            check(g.car.hash()==before&&g.launchCM==511&&!g.car.state.bundles.touched,"Reset restores the aligned car and fresh stack");
            out<<"\n"<<views<<" views at "<<w<<" × "<<h<<".\n";
        }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
    return 0;
}

