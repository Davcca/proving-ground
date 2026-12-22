#include "pilot.hpp"
#include "gamepad.hpp"
#include <fstream>
#include <iostream>
#include <sstream>
using namespace pg;
using namespace pg::art;
using K=Key;
using B=PadKey;
using S=Screen;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
}
int main(int argc,char** argv){
    @autoreleasepool{
        [NSApplication sharedApplication];
        try{
            fs::path dir=argc>1?argv[1]:"runs/mixer",profile=dir/"test-profile";
            fs::create_directories(profile);
            std::ofstream out(dir/"report.md");
            out<<"# Sound controls\n\nThese checks use the ordinary controller and menu paths and a temporary profile. "
                 "They render audio to memory, without connecting to a physical gamepad or the system audio device.\n\n";
            auto check=[&](bool ok,const char* text){require(ok,text);out<<"- "<<text<<".\n";out.flush();};
            int w=argc>2?atoi(argv[2]):1366,h=argc>3?atoi(argv[3]):768;
            std::unique_ptr<Renderer> render;
            if(w>0)render=std::make_unique<Renderer>(MTLCreateSystemDefaultDevice(),"client/road.metal");
            auto ptr=std::make_unique<Pilot>();auto& p=*ptr;
            p.game.data=profile;
            auto& g=p.game;
            auto capture=[&](std::string name){
                if(!render)return;
                @autoreleasepool{
                    auto f=p.frame(double(w)/h);p.present(*render,w,h);
                    render->capture(g,f,w,h).png(dir/(name+".png"));
                    for(auto& hit:p.hits)
                        require(hit.area.x+hit.area.w<=p.width+.1&&hit.area.y+hit.area.h<=p.height+.1,
                                "Action outside screen");
                }
            };
            auto click=[&](Click what,int index){
                for(auto& hit:p.hits)if(hit.kind==what&&hit.index==index){
                    auto r=hit.area;p.mouse(r.x+r.w*.5,r.y+r.h*.5,1);return;
                }
                throw std::runtime_error("Missing mouse target");
            };
            p.launch(Mode::Free,Location::Split,true);
            for(int i=0;i<420;i++)g.tick({0.,0.,.51,0.,true});
            uint64_t before=g.car.hash();
            p.gamepad=true;
            Gamepad pad;PadState state;pad.apply(p,state);
            auto press=[&](B key){
                state[key]=true;pad.apply(p,state);state[key]=false;pad.apply(p,state);
            };
            press(B::Options);
            require(p.screen==S::Settings&&p.page==0,"Setup");
            press(B::LB);press(B::LB);press(B::LB);
            check(p.soundPage()&&!p.picture()&&p.cursor==0&&!p.listen,
                  "Three left bumper presses open Sound in silence");
            capture("sound");
            auto& m=p.config.mixer;
            audio::Synth synth;
            double peak=0.;
            auto buffers=[&](int count){
                float L[480],R[480];
                double left=0.,right=0.;
                for(int i=0;i<count;i++){
                    p.tick(.010);
                    synth.publish(p.audioSignal(),m,true);
                    synth.render(L,R,480,48000);
                    for(int j=0;j<480;j++){left+=sq(L[j]);right+=sq(R[j]);}
                    auto meter=synth.peaks();
                    peak=max({peak,double(meter[0]),double(meter[1])});
                    if(p.listen)p.listen->display(meter,.01);
                }
                return left/max(right,1.e-12);
            };
            press(B::Down);press(B::X);buffers(119);
            check(peak>.025&&p.listen&&p.listen->peak[0]>-55&&p.listen->clip==audio::Audition::Slide,
                  "The tire control plays an ice launch with live stereo meters");
            press(B::Right);require(m.level[0]==105,"Change while playing");
            capture("tires");
            press(B::X);
            require(!p.listen&&p.audioSignal()[audio::Mix::Master]==0,"Stop preview");
            press(B::R3);press(B::X);
            check(!p.listen&&p.config.mute,"Mute prevents preview playback");
            press(B::R3);press(B::X);p.focus(false);p.focus(true);pad.apply(p,state);
            check(!p.listen&&!p.config.mute,"A focus loss cancels the preview");
            press(B::X);buffers(12);press(B::RB);
            check(!p.listen&&p.picture()&&p.page==6,"A page change cancels audio and opens Graphics");
            press(B::LB);press(B::Left);
            int volume=p.config.volume;
            press(B::Y);
            check(volume==61&&m==audio::Mixer{}&&p.config.volume==volume,"Reset preserves the chosen master volume");
            for(int i=0;i<8;i++){
                p.cursor=i;
                for(int j=0;j<90;j++)p.tap(j<45?K::Right:K::Left);
                require(m.valid()&&p.config.volume>=0&&p.config.volume<=100,"Slider bounds");
            }
            p.config.volume=volume;m={};
            p.cursor=7;press(B::X);
            double snow=buffers(175);
            require(p.listen&&p.listen->clip==audio::Audition::Terrain,"Missing Output preview");
            capture("snow");
            buffers(110);
            double mud=buffers(139);
            capture("mud");
            check(snow>2.&&mud<.5,"Output plays snow on the left, then mud on the right");
            out<<"  Snow measured "<<10.*std::log10(snow)<<" dB louder on the left. Mud measured "
               <<-10.*std::log10(mud)<<" dB louder on the right.\n";
            press(B::X);
            p.cursor=6;press(B::Right);
            press(B::Down);press(B::Right);
            check(m.night==1&&m.width==0,"Night and mono can be combined");
            p.cursor=5;press(B::Left);p.gamepad=p.usingPad=false;
            capture("body");
            if(render)click(Click::KeyAction,int(K::Space));else p.tap(K::Space);
            buffers(308);capture("night");
            buffers(200);
            check(g.car.hash()==before&&g.run.size()==420&&p.audioSignal()[audio::Mix::Master]==0&&!p.listen,
                  "The example ends automatically without moving the real car or its recording");
            p.tap(K::PaintMinus);p.tap(K::Right);p.tap(K::Down);p.tap(K::Left);
            check(p.config.distance==105&&p.config.movement==90&&p.page==4,"Separate chase distance and cockpit motion settings");
            capture("view");
            p.config.video.light=2;p.config.tactile.crisp=false;p.game.response.deadzone=.064;
            p.tap(K::Back);
            auto dst=std::make_unique<Pilot>(profile);
            check(dst->config.mixer==m&&m.level[4]==95&&dst->config.volume==61&&dst->config.distance==105&&
                  dst->config.movement==90&&dst->config.video.light==2&&!dst->config.tactile.crisp&&
                  dst->game.response.deadzone==.064,"Sound, camera, graphics and controller settings survive a restart");
            auto cfg=profile/"driver.cfg";
            std::ifstream in(cfg);std::string old,row;
            for(int i=0;i<5;i++){std::getline(in,row);old+=row+"\n";}
            in.close();std::ofstream(cfg)<<old<<"100 105 0 -7 9999999 1 1\n110 40\n";
            dst=std::make_unique<Pilot>(profile);
            check(dst->config.mixer==audio::Mixer{}&&dst->config.distance==110&&dst->config.movement==40&&
                  dst->config.video.light==2&&dst->game.response.deadzone==.064,
                  "An invalid sound row leaves camera and device preferences intact");
            old[2]='6';std::ofstream(cfg)<<old;
            dst=std::make_unique<Pilot>(profile);
            check(dst->config.mixer==audio::Mixer{}&&dst->config.distance==100&&dst->config.movement==100&&
                  dst->config.volume==61&&dst->config.video.light==2&&!dst->config.tactile.crisp&&
                  dst->game.response.deadzone==.064,"A previous pg6 profile keeps its own volume and controls");
            std::cout<<"Audio menu controls passed\n";
        }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
}
