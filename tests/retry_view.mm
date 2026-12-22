#include "pilot.hpp"
#include "lane_driver.hpp"
#include "devices.hpp"
#include <thread>
#include "gamepad.hpp"
#include <iostream>
#include <fstream>
#include <chrono>
#include <stdexcept>
using namespace pg;
using namespace pg::art;
using K=Key;
using B=PadKey;
using S=Screen;
namespace {
void require(bool ok,std::string what){
    if(!ok)throw std::runtime_error(std::move(what));
}
}
int main(int argc,char** argv){
    @autoreleasepool{
        try{
            [NSApplication sharedApplication];
            fs::path dir=argc>1?argv[1]:"runs/retry-view";
            fs::create_directories(dir);
            int w=argc>2?atoi(argv[2]):1440,h=argc>3?atoi(argv[3]):810;
            std::ofstream out(dir/"report.md");
            out<<"# Retry controls and drive recovery\n\n";
            auto check=[&](bool ok,const char* why){require(ok,why);out<<"- "<<why<<".\n";out.flush();};
            auto profile=dir/("test-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
            auto ptr=std::make_unique<Pilot>(profile);
            auto& p=*ptr;auto& g=p.game;
            Renderer render(MTLCreateSystemDefaultDevice(),"client/road.metal");
            auto capture=[&](std::string title,int width=0,int height=0){
                @autoreleasepool{
                    int x=width?width:w,y=height?height:h;
                    auto hash=g.shown().hash();
                    auto f=p.frame(double(x)/y);
                    p.present(render,x,y);
                    auto pixels=render.capture(g,f,x,y);
                    pixels.png(dir/(title+".png"));
                    require(hash==g.shown().hash(),"Drawing changed physics");
                    for(auto& hit:p.hits)
                        require(hit.area.x>=-.1&&hit.area.y>=-.1&&hit.area.x+hit.area.w<=p.width+.1&&hit.area.y+hit.area.h<=p.height+.1,
                            "Off-screen mouse target in "+title+" id "+std::to_string(hit.index));
                }
            };
            auto click=[&](Click what,int index){
                for(auto& hit:p.hits)if(hit.kind==what&&hit.index==index){
                    auto r=hit.area;p.mouse(r.x+r.w*.5,r.y+r.h*.5,1);p.release();return;
                }
                throw std::runtime_error("Missing mouse target "+std::to_string(int(what))+" id "+std::to_string(index));
            };
            Gamepad pad;PadState input;pad.apply(p,input);
            auto press=[&](B k){input[k]=true;pad.apply(p,input);input[k]=false;pad.apply(p,input);};
            auto& m=p.picker;
            auto settle=[&](auto condition){
                auto limit=std::chrono::steady_clock::now()+std::chrono::seconds(25);
                while(!condition()&&std::chrono::steady_clock::now()<limit){
                    p.tick(.0001);
                    std::this_thread::sleep_for(std::chrono::milliseconds(2));
                }
                require(condition(),"Timed out waiting for preview");
            };
            auto car=std::make_unique<Car>();
            auto preview=[&](){
                g.run.seek(*car,m.position);
                return m.preview&&m.preview->prefix.size()==m.position&&g.shown().hash()==car->hash();
            };
            p.tick(.016);p.gamepad=true;
            pg::builder::demo::stage(g,builder::preset(3));
            p.driveStart();
            for(int j=0;j<3273;++j)p.step({});
            auto original=g.car.hash();
            check(g.passage.total.air>0&&p.screen==S::Drive,"Free drive records two jumps on the custom lane");
            p.tap(K::Back);
            capture("pause",1330,900);
            click(Click::KeyAction,int(K::Rewind));
            check(p.screen==S::Replay&&m.active()&&preview()&&m.position==1773&&!g.playing,
                  "Clicking Retry point previews the exact state three seconds earlier");
            capture("picker");
            p.tap(K::PaintMinus);
            require(m.position<1773&&preview(),"previous event");
            int lift=0,land=0;
            for(auto& c:m.cues){
                if(std::string(c.title)=="Takeoff")lift=c.position;
                if(std::string(c.title)=="Landing")land=c.position;
            }
            check(lift>0&&land>lift,"Both ends of the longest jump are selectable");
            int count=0;while(m.position!=lift&&++count<16)press(B::LB);
            require(m.position==lift&&preview(),"bumper cue");
            press(B::Y);
            check(m.series==0&&m.chart,"Longest jump selects tire load along with speed");
            capture("lift",1330,900);
            press(B::Up);
            check(m.series==1,"D-pad up alternates tire load, loaded slip and body force");
            press(B::Down);
            press(B::Right);press(B::Y);
            check(m.position==lift+50&&preview()&&m.zoom==2,"The D-pad and Y refine the time range down to 200 ms");
            capture("zoom");
            auto [l,r]=m.range();
            auto u=p.scrubX,v=p.scrubW;
            p.mouse(u+.14*v,p.height-137.,1);p.drag(u+.39*v,p.height-142.,0,0);p.release();
            check(m.position==l+int(std::round(.39*(r-l)))&&preview(),"Timeline drag uses the zoomed interval");
            p.scroll(1.);
            check(m.position==l+int(std::round(.39*(r-l)))+1&&preview(),"Wheel selects one more 2 ms step");
            auto old=p.config.view;press(B::X);
            require(p.config.view!=old,"camera did not change");
            press(B::B);
            check(!m.active()&&p.screen==S::Pause&&g.car.hash()==original&&g.run.size()==3273&&p.config.view==old,
                  "B restores the original camera, pause menu and untouched drive");
            input.brake=1;pad.apply(p,input);
            require(m.active(),"LT opens picker");
            input.brake=0;pad.apply(p,input);
            input.power=1;pad.apply(p,input);
            check(m.position==1774&&preview(),"A right trigger press advances one sample");
            auto chosen=g.shown().hash();
            press(B::A);
            for(int t=0;t<230;t++)p.step(p.device);
            check(g.retry&&g.match.staged&&p.awaitingStart()&&p.releasePedals&&
                  g.car.hash()==chosen&&p.screen==S::Drive,"Held trigger cannot accidentally start a rolling retry");
            capture("held");
            input.power=0;pad.apply(p,input);p.step(p.device);
            check(!p.releasePedals&&p.awaitingStart(),"Release arms the staged car and keeps its exact velocity");
            capture("start");
            press(B::A);
            require(!g.match.staged&&!p.carActions,"A should coast from here");
            for(int j=1774;j<3273;j++)p.step({});
            check(g.car.hash()==original&&g.run.size()==3273,"Coasting after A reproduces the second jump exactly");
            press(B::Y);
            check(g.match.staged&&g.car.hash()==chosen&&g.run.size()==1774,"Y at speed retries the same point");
            for(int i=0;i<350;i++)p.step({.1,0.,.9,0,true});
            check(!g.match.staged&&g.car.hash()!=original&&g.savedTick()==2124,"Braking changes the new approach and advances the ghost clock");
            capture("compare");
            press(B::Menu);
            capture("restore",1330,900);
            input.brake=1;pad.apply(p,input);input.brake=0;pad.apply(p,input);
            check(p.screen==S::Pause&&!g.retry&&g.car.hash()==original&&g.run.size()==3273,
                  "LT in Pause restores the parked drive");
            press(B::B);
            p.asynchronous=true;p.hideHUD=true;p.padGuide=false;
            g.restart(Mode::Free,Location::Pole,true);
            p.driveStart();
            for(int t=0;t<4500;++t)p.step({});
            auto crash=g.car.hash();
            check(mapKey(51)==K::Rewind&&mapKey(117)==K::Rewind&&mapKey(42)==K::KeepDrive,
                "Delete, forward delete and backslash reach their commands");
            p.tap(mapKey(51));
            require(m.active()&&!p.hideHUD,"hidden HUD");
            for(int t=0;t<120;t++)m.jump(p,(7+t*1999)%4471);
            m.jump(p,4367);p.tap(K::Accept);
            check(m.pending,"Accept queues the latest request while the worker is busy");
            p.focus(false);p.tick(.01);p.focus(true);
            require(!m.pending&&m.active(),"focus loss must not commit");
            settle([&](){return m.preview&&!m.cues.empty();});
            check(m.position==4367&&preview()&&g.car.hash()==crash,
                  "A rapid series of seeks resolves to the last requested point while the parked car stays put");
            check(m.series==2&&m.chart,"Body force is selected automatically after an impact");
            capture("contact");
            int ahead=0;
            for(auto& c:m.cues)if(std::string(c.title)=="1 s to contact")ahead=c.position;
            check(ahead==3867,"Impact navigation includes one second before first contact");
            m.jump(p,ahead);p.tap(K::Accept);p.tap(K::Back);
            check(!m.active()&&!g.retry&&p.screen==S::Drive&&g.car.hash()==crash&&p.hideHUD,
                  "Cancelling a queued practice start preserves the HUD and drive");
            p.hideHUD=false;
            p.tap(K::Rewind);
            for(int i=0;i<5;i++){p.tap(K::FrameNext);p.tap(K::Right);}
            m.jump(p,ahead);
            p.tap(K::Accept);
            settle([&](){return !m.active();});
            check(g.retry&&g.run.size()==ahead&&g.match.staged&&p.screen==S::Drive,
                  "Asynchronous confirmation commits only the latest requested time");
            p.tap(K::Accept);
            for(int t=ahead;t<4500;t++)p.step({0.,0.,1.,0.,true});
            auto changed=g.car.hash();
            check(changed!=crash,"A full stop attempt from the retry point produces a different impact");
            p.tap(K::Back);capture("keep");
            click(Click::KeyAction,int(K::KeepDrive));
            check(!g.retry&&!g.match.drive&&g.car.hash()==changed&&g.canRetry(),"Keep this drive adopts the replacement and enables a new retry");
            p.tap(K::Back);p.tap(K::Rewind);
            p.tap(K::Back);
            g.restart(Mode::Lap,Location::Loop);
            p.driveStart();p.step({0,1});
            p.tap(K::Rewind);
            check(!m.active()&&p.screen==S::Drive&&g.mode==Mode::Lap,"Timed laps ignore free-drive retry requests");
            out<<"\nFirst contact at "<<(ahead+500)*spec::tick<<" s. The last practice drive instead applies full brakes from "<<ahead*spec::tick<<" s.\n";
            std::cout<<"Retry picker, controls, async seek, cancellation, restore and keep passed\n";
        }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
    }
}
