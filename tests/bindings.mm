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
            fs::path dir=argc>1?argv[1]:"runs/bindings";
            fs::create_directories(dir);
            int w=argc>2?atoi(argv[2]):1440,h=argc>3?atoi(argv[3]):810;
            std::ofstream out(dir/"report.md");
            out<<"# Driving controls, input recovery and controller exit\n\n";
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
            auto& m=p.bindings;
            namespace c=controls;
            c::Layout stock;
            auto physical=[&](int code,bool down,bool repeat=false){
                p.padGuide=false;
                m.physical(p,code,down,repeat);
            };
            auto send=[&](int code){physical(code,true);physical(code,false);};
            require(stock==m.current,"default map");
            p.tick(.016);p.gamepad=true;
            capture("title",1330,900);
            send(53);
            check(p.quitPrompt&&!p.quit&&p.screen==S::Home,"Esc on the title waits for confirmation");
            capture("exit");
            click(Click::KeyAction,int(K::Back));
            require(!p.quitPrompt&&!p.quit,"clicked stay");
            press(B::B);press(B::B);
            check(!p.quitPrompt&&!p.quit,"B can open and dismiss the quit dialog");
            std::vector<int> codes(c::keyboardCount,-1);
            for(unsigned short i=0;i<128;i++){
                require(stock.drivingKey(i)==mapKey(i),"changed stock layout");
                int key=stock.keyboardRow(mapKey(i));
                if(key>=0&&codes[key]==-1)codes[key]=i;
            }
            int swaps=0;
            for(int i=0;i<c::keyboardCount;i++)for(int j=0;j<i;j++){
                c::Layout custom;
                std::swap(custom.keyboard[i],custom.keyboard[j]);
                require(codes[i]>=0&&codes[j]>=0&&custom.valid(),"unknown physical key");
                for(int n=0;n<c::keyboardCount;n++)require(
                    custom.drivingKey(codes[n])==mapKey(codes[n==i?j:n==j?i:n]),"keyboard swap");
                ++swaps;
            }
            int buttons=0;
            for(int i=0;i<c::padCount;i++)for(int j=0;j<i;j++){
                c::Layout custom;
                std::swap(custom.pad[i],custom.pad[j]);
                for(int n=0;n<int(B::Count);n++){
                    auto a=B(n);
                    int row=stock.padRow(a);
                    require(stock.padRow(custom.assigned(a))==(row==i?j:row==j?i:row),"controller swap");
                }
                ++buttons;
            }
            check(swaps==1035&&buttons==55,"Every pair of driving keys and assignable buttons swaps without disabling the other actions");
            send(31);send(48);send(48);
            require(p.screen==S::Settings&&p.page==2,"Input page");
            capture("input");
            click(Click::KeyAction,int(K::Space));
            require(m.open&&m.tab==1&&!m.waiting,"keyboard editor");
            capture("keyboard",1330,900);
            click(Click::Bind,2);
            capture("listen");
            send(123);
            require(m.waiting&&m.edit==stock,"arrows are protected");
            send(2);
            check(!m.waiting&&m.edit.drivingKey(2)==K::A&&m.edit.drivingKey(0)==K::D&&m.edit!=m.current,
                  "D on Steer left previews a swap with A");
            capture("swapped");
            send(49);
            require(m.edit==stock,"undo");
            send(49);
            require(m.edit.drivingKey(0)==K::D,"redo");
            send(15);require(m.edit==stock,"reset keyboard");
            send(49);send(126);send(126);
            require(!m.row&&m.edit.drivingKey(2)==K::A,"reset undo");
            send(36);send(8);
            check(m.edit.drivingKey(8)==K::W&&m.edit.drivingKey(13)==K::Camera,
                  "A camera key can replace the accelerator while arrows remain fixed");
            send(36);p.focus(false);p.focus(true);
            require(m.open&&!m.waiting,"focus");
            send(124);
            require(m.tab==2,"keyboard tab");
            capture("session");
            click(Click::BindTab,3);capture("tools");
            click(Click::Bind,0);send(98);
            check(m.edit.drivingKey(98)==K::Replay&&m.edit.drivingKey(35)==K::Photo,
                  "One shortcut can be exchanged across keyboard pages");
            send(49);capture("undo");
            click(Click::BindTab,5);capture("cameras");
            send(53);
            check(!m.open&&p.screen==S::Settings&&m.edit==m.current&&m.current!=stock,"Esc applies the new layout on Input");
            press(B::X);
            check(m.open&&m.padPage(),"X on the Input page opens controller assignments");
            capture("pad",1330,900);
            press(B::A);press(B::A);
            require(m.waiting&&m.edit==m.current,"fixed A");
            input.brake=.95;pad.apply(p,input);input.brake=0;pad.apply(p,input);
            require(m.waiting&&m.edit==m.current,"protected trigger");
            capture("fixed");
            press(B::Menu);
            require(!m.waiting&&m.open,"cancel controller capture");
            press(B::A);press(B::Y);
            require(!m.waiting&&m.edit.assigned(B::B)==B::Y,"swap parking brake");
            for(int i=0;i<4;i++)press(B::Down);
            press(B::A);press(B::Right);
            check(m.edit.assigned(B::RB)==B::Right&&m.edit.assigned(B::Right)==B::RB,
                  "A D-pad direction can move to a shoulder button without changing menu navigation");
            capture("custom");
            press(B::B);press(B::B);
            require(p.screen==S::Home&&!m.open,"return home");
            auto configured=m.current;
            c::Layout file;
            require(file.load(profile)&&file==configured,"stored assignments");
            auto reload=std::make_unique<Pilot>(profile);
            check(reload->bindings.current==configured&&configured.assigned(B::B)==B::Y&&
                  configured.drivingKey(8)==K::W,"New session restores both sets of choices");
            press(B::A);
            require(p.screen==S::Drive,"drive");
            send(13);
            check(p.config.view==1&&!p.read(0).power,"The old accelerator changes camera and releases cleanly");
            physical(2,true);physical(8,true);
            auto left=p.read(0);
            check(left.steer==1&&left.power==1,"Full keyboard lock and throttle with both assignments changed");
            physical(2,false);physical(8,false);
            physical(0,true);
            require(p.read(0).steer==-1,"remapped steering");
            physical(0,false);
            physical(126,true);physical(123,true);
            require(p.read(0).power==1&&p.read(0).steer==1,"alternate arrows");
            physical(126,false);physical(123,false);
            press(B::Right);
            check(p.screen==S::Drive&&p.config.view==2,"Right cycles camera while driving");
            input[B::Y]=true;pad.apply(p,input);
            require(p.device.park==1,"hold Y");
            input[B::Y]=false;pad.apply(p,input);
            require(!p.device.park,"release Y");
            input[B::A]=true;pad.apply(p,input);press(B::Right);
            require(p.config.view==2&&(g.flags&Controls::FrontRight),"A layer");
            input[B::A]=false;pad.apply(p,input);
            input.x=1;input.power=1;input.brake=.16;pad.apply(p,input);
            p.step(p.read(0));
            check(g.car.state.inputs.steer==-1&&g.car.state.inputs.power==1&&g.car.state.inputs.brake==.16,
                "The full stick, full accelerator and partial brake still reach the simulation together");
            input={};pad.apply(p,input);
            int sample=0;
            for(int side:{-1,1})for(int n=0;n<=1000;n++){
                input.x=side*n*.001;input.power=.001*n;input.brake=1.-input.power;
                pad.apply(p,input);
                auto u=p.read(0);
                require(u.steer==-input.x&&u.power==input.power&&u.brake==input.brake,"analog input changed");
                ++sample;
            }
            check(sample==2002,"2,002 intermediate steering and trigger combinations pass through unchanged");
            input={};pad.apply(p,input);
            press(B::B);
            require(!p.device.park&&g.run.size()==0,"B restart");
            p.config.view=0;
            capture("hud");
            p.padGuide=false;capture("hud-key");
            press(B::RB);
            check(p.screen==S::Events,"Reassigned bumper opens challenges, leaving the camera alone");
            press(B::B);
            require(p.screen==S::Drive,"leave challenges");
            physical(2,true);send(4);
            require(p.screen==S::Help,"keyboard controls");
            physical(2,false);
            require(!p.pressed(K::A)&&!p.pressed(K::D),"key-up crosses screens");
            capture("help",1330,900);
            press(B::Up);capture("help-pad",1330,900);
            press(B::B);
            check(!p.read(0).steer&&!p.read(0).power&&!p.read(0).park,"No stuck inputs or accidental parking brake across menus");
            auto invalid=stock;invalid.pad[1]=invalid.pad[0];
            require(!invalid.valid()&&!invalid.store(profile)&&file.load(profile)&&file==configured,"duplicate button");
            invalid=stock;invalid.keyboard[0]=10000;
            require(!invalid.valid()&&!invalid.store(profile),"keyboard outside range");
            std::ofstream(profile/"controls-v1.txt")<<"pg-controls-1 0 0 4 5 6";
            auto recovered=std::make_unique<Pilot>(profile);
            check(!file.load(profile)&&file==configured&&recovered->bindings.current==stock,
                "Truncation and invalid mappings never partially apply or disable defaults");
            auto& home=*recovered;
            Gamepad controller;
            controller.apply(home,{});
            PadState q;q[B::B]=true;controller.apply(home,q);controller.apply(home,{});
            q={};q[B::A]=true;controller.apply(home,q);
            check(home.quit&&home.screen==S::Home,"Confirming quit with the controller raises the native exit request");
            out<<"\n"<<swaps<<" key pairs and "<<buttons<<" button pairs checked. "
                 "Controller inputs are injected at the same adapter used by the game. No physical button presses were needed.\n";
            fs::remove_all(profile);
            std::cout<<"Driving controls passed\n";
        }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
    }
}
