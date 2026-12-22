#include "pilot.hpp"
#include "gamepad.hpp"
#include <iostream>
#include <fstream>
#include <iomanip>
#include <set>
#include <sstream>
using namespace pg;
using namespace pg::art;
namespace {
double mean(const Bitmap& image){
    double sum=0;
    for(size_t i=0;i<image.bytes.size();i+=4)
        sum+=image.bytes[i]*.0722+.7152*image.bytes[i+1]+.2126*image.bytes[i+2];
    return sum/(image.width*image.height);
}
void require(bool ok,std::string what){if(!ok)throw std::runtime_error(std::move(what));}
}
int main(int argc,char** argv){
    @autoreleasepool{
        [NSApplication sharedApplication];
        try{
            fs::path dir=argc>1?argv[1]:"runs/video";fs::create_directories(dir);
            int w=argc>2?atoi(argv[2]):1280,h=argc>3?atoi(argv[3]):720;
            bool extra=argc>2;
            auto ptr=std::make_unique<Pilot>();auto& p=*ptr;auto& g=p.game;
            auto& v=p.config.video;
            std::ofstream out(dir/"report.md");
            out<<"# Metal graphics checks\n\n";
            for(int page:{6,7})for(int row=0;row<9;row++)for(int k=0;k<200;k++){
                v.adjust(page,row,k<100?1:-1);
                require(v.valid(),"out of range setting");
            }
            v={};
            require(!v.timed,"Default display mode");
            Cadence timer;
            int samples=0;
            for(int hz:{60,75,90,120,144,165,175,180,240}){
                for(int target:{30,60,120}){
                    double interval=std::max(1.,std::round(double(hz)/target))/hz;
                    for(int i=0;i<1000;++i){
                        double sample=1.+i*interval+.0007*std::sin(15.*i)+(i>650?.41:0.);
                        double time=timer.request(sample,target,hz,true);
                        require(time>sample&&time-sample<=min(.017,1./target)+1.e-10,"Pacing budget");
                        ++samples;
                    }
                    require(timer.request(1.,target,hz,false)==0.&&!timer.next,"Return to immediate presentation");
                }
            }
            require(timer.request(1.,60,0,true)==0.&&timer.request(1.,0,175,true)==0.,"Unknown monitor");
            auto t0=timer.request(5.,60,175,true);
            auto t1=timer.request(5.+3./175.+.001,60,175,true);
            require(abs(t0-5.-.0145)<1.e-8&&abs(t1-t0-3./175.)<.000091,"Bounded phase correction");
            DisplayHistory history;
            double shown=40.;
            for(int i=0;i<180;++i){
                shown+=i%9==8?.025:.015625;
                history.finish(shown-.02,shown);
                history.finish(shown-.03,shown-.004);
                history.finish(shown-.03,0.);
            }
            auto overlay=history.read(shown);
            require(overlay.count==DisplayReading::bars&&overlay.fps>59.&&overlay.fps<61.&&abs(overlay.p95-25.)<1.e-6&&
                    abs(overlay.medianAge-20.)<1.e-6&&abs(overlay.ms.back()-25.)<1.e-6,"Rolling display history");
            require(history.read(shown+.36).count==0,"Stale display times");
            out<<samples<<" synthetic callbacks stayed inside their presentation budgets. Variable arrival times, skipped frames, changing rates and unavailable presentation times are covered. The detailed overlay distinguishes render rate from drawable times.\n\n";
            require(v.preset()==2&&v.fps()==60&&v.sceneSize(1280,720)==std::pair{1280,720},"defaults");
            for(int i=0;i<=3;i++){
                v.resolution=i;
                auto [x,y]=v.drawableSize(3456,2234);
                require(x>=1480&&x<=3456&&y>920&&y<=2234&&abs(double(x)/y-3456./2234)<.003,"backing scale");
                require(x*y<=std::array{1440000,2073600,3686400,16777216}[i],"pixel limits");
            }
            require(v.drawableSize(3456,2234)==std::pair{3456,2234},"native dimensions");
            std::istringstream bad("938 1 -8 2 4 n");auto old=v;
            require(!v.load(bad)&&v==old,"invalid settings ignored");
            p.tap(Key::Options);p.tap(Key::Left);p.tap(Key::Right);
            p.gamepad=true;
            Gamepad pad;PadState state;
            auto sample=[&](){pad.apply(p,state);p.tick(1./60.);};
            auto press=[&](PadKey k){state[k]=true;sample();state[k]=false;sample();};
            sample();press(PadKey::LB);
            require(p.page==7&&p.picture(),"left bumper opens display from car page");
            press(PadKey::Up);
            require(p.cursor==8&&!v.timed,"Frame pacing row");
            press(PadKey::Right);require(v.timed,"Timed presentation");
            press(PadKey::LB);press(PadKey::X);
            require(p.fullPreview&&p.page==6,"full preview on controller");
            press(PadKey::Right);press(PadKey::B);
            require(v.timed&&v.preset()==3&&!p.fullPreview&&p.picture(),"exit preview without abandoning settings");
            press(PadKey::Down);press(PadKey::Left);
            require(v.quality.scale==120&&v.preset()==4,"custom scale");
            press(PadKey::Y);require(v.preset()==2&&v.resolution==3,"graphics reset independent of display");
            p.cursor=8;press(PadKey::Right);
            require(v.adaptive==1&&v.floorScale()==85,"Gentle dynamic resolution");
            press(PadKey::Right);
            require(v.adaptive==2&&v.floorScale()==70&&v.quality.scale==100,"Adaptive floor and unchanged ceiling");
            press(PadKey::RB);press(PadKey::Y);
            require(v.adaptive==2&&v.floorScale()==70,"Display reset keeps graphics range");
            press(PadKey::LB);press(PadKey::Y);
            require(v.adaptive==0,"Graphics reset removes dynamic range");
            p.cursor=6;
            press(PadKey::Left);
            require(v.light==4&&v.valid(),"Moonlight from Clear day");
            press(PadKey::Right);
            require(v.light==0,"Restore daylight");
            press(PadKey::RB);press(PadKey::Y);require(v==Video{},"restore display");
            p.tap(Key::Back);p.noticeLeft=0;
            p.gamepad=p.usingPad=false;
            out<<"All controls bounded. Both page resets and bumper navigation verified.\n\n";
            // Throwaway profiles, never the active driver's saved setup.
            auto stateDir=dir/"test-profile";fs::create_directories(stateDir);
            {
                auto src=std::make_unique<Pilot>();src->game.data=stateDir;
                src->game.response.deadzone=.07;src->config.tactile.crisp=false;
                src->config.video={{145,1,3,2,1},4,-2,true,2,0,3,80,0,2,115};
                src->config.video.timed=true;src->config.video.adaptive=3;
                src->savePreferences();
                auto dst=std::make_unique<Pilot>(stateDir);
                require(dst->config.video==src->config.video&&dst->game.response.deadzone==.07&&!dst->config.tactile.crisp,"settings round trip");
                fs::path cfg=stateDir/"driver.cfg";
                std::ifstream contents(cfg);
                std::string text,line;
                for(int i=0;i<4;i++){std::getline(contents,line);text+=line+"\n";}
                contents.close();
                std::ofstream(cfg)<<text<<"100 7 28 9 2 0 0 0 0 1 0 85 1 0 100\n";
                dst=std::make_unique<Pilot>(stateDir);
                require(dst->config.video==Video{}&&dst->game.response.deadzone==.07&&!dst->config.tactile.crisp,"recover display defaults only");
                text[2]='5';std::ofstream(cfg)<<text;
                dst=std::make_unique<Pilot>(stateDir);
                require(dst->config.video==Video{}&&dst->game.response.deadzone==.07&&!dst->config.tactile.crisp,"load prior controller profile");
                out<<"Graphics and display settings persisted. The previous profile and a malformed video record both retained the controller response.\n\n";
            }
            Renderer renderer(MTLCreateSystemDefaultDevice(),"client/road.metal");
            auto picture=[&](const std::string& name){
                @autoreleasepool{
                    auto hash=g.shown().hash();
                    auto f=p.frame(double(w)/h);p.present(renderer,w,h);
                    auto bm=renderer.capture(g,f,w,h);
                    if(!name.empty())bm.png(dir/(name+".png"));
                    require(hash==g.shown().hash(),"rendering changed the simulation");
                    require(mean(bm)>7.&&mean(bm)<247.,"exposure out of range");
                    return bm;
                }
            };
            p.tap(Key::Options);
            p.setupPage(6);
            picture("");picture("graphics");
            p.tap(Key::Telemetry);picture("display");
            p.tap(Key::PaintMinus);p.cursor=6;p.tap(Key::Space);picture("preview");
            p.tap(Key::Back);p.tap(Key::Back);
            require(p.screen==Screen::Home,"return to main menu");
            p.launch(Mode::Free,Location::Loop);
            g.tick({0.,0.,1.});
            p.hideHUD=true;
            std::set<uint64_t> images;
            out<<"Output "<<w<<" × "<<h<<". Depth, reflections and multisampling use actual Metal render targets.\n\n"
                 "| Preset | Scene | Samples | Shadow side | Probe side | Draws | Triangles |\n"
                 "|:--|--:|--:|--:|--:|--:|--:|\n";
            for(int i=0;i<=3;i++){
                v.quality=levels[i];
                auto bm=picture("preset-"+std::to_string(i));
                auto s=renderer.stats();
                require(v.sceneSize(w,h)==std::pair{s.width,s.height}&&s.displayW==w&&s.displayH==h,"independent scaling");
                require(s.shadow==v.shadowSize()&&s.reflection==v.envSize()&&s.mirror==v.mirrorSize(),"resource replacement");
                require(s.msaa==(1<<v.quality.aa)&&s.faces==6,"MSAA or cold probe");
                images.insert(digest(bm.bytes.data(),bm.bytes.size()));
                out<<"| "<<levelNames[i]<<" | "<<s.width<<" × "<<s.height<<" | "<<s.msaa<<" | "<<s.shadow<<" | "<<s.reflection<<" | "<<s.draws<<" | "<<s.triangles<<" |\n";
            }
            require(images.size()==4,"distinct quality presets");
            v={};
            std::set<uint64_t> light;
            std::array<double,std::size(lightNames)> gray{};
            for(int i=0;i<int(gray.size());i++){
                v.light=i;
                auto bm=picture("light-"+std::to_string(i));
                light.insert(digest(bm.bytes.data(),bm.bytes.size()));gray[i]=mean(bm);
            }
            require(light.size()==5&&gray[0]>gray[3]*1.17&&gray[3]>gray[4]*1.08,"five distinct skies and correct night light");
            out<<"\nMean image luma in display code values. Clear "<<gray[0]<<", gold "<<gray[1]<<", overcast "<<gray[2]<<", blue hour "<<gray[3]<<", moonlight "<<gray[4]<<".\n";
            v={};v.ev=-3;
            auto minus=mean(picture(""));v.ev=3;
            require(mean(picture(""))>minus*1.14,"exposure changes luminance");
            v={};v.bloom=0;v.sharpness=0;v.vignette=0;
            auto base=picture("");
            auto modified=[&](){return picture("").bytes!=base.bytes;};
            v.bloom=3;require(modified(),"bloom");v.bloom=0;v.vignette=2;require(modified(),"lens");
            v.vignette=0;v.sharpness=100;require(modified(),"sharpening");
            v={};p.hideHUD=false;v.monitor=2;v.hud=115;p.driveTime=10;
            picture("");picture("meter");
            p.shownTimes=overlay;picture("timing");
            p.shownTimes={};
            p.tap(Key::Options);p.setupPage(7);p.tap(Key::Up);p.tap(Key::Right);picture("pacing");
            p.setupPage(6);p.tap(Key::Space);picture("paused");
            p.tap(Key::Back);p.tap(Key::Back);v={};p.config.view=1;picture("cockpit");
            if(extra){
                p.config.view=0;p.hideHUD=true;
                for(auto loc:{Location::Wet,Location::IceGrade,Location::DryGrade,Location::Garden,Location::Dock,Location::Pits,Location::ShortCourse}){
                    p.launch(Mode::Free,loc);
                    for(int i=0;i<4;i++){
                        v.light=i;picture("station-"+std::to_string(int(loc))+"-"+std::to_string(i));
                    }
                }
            }
            out<<"\nIndependent bloom, sharpening, exposure and lens controls changed the captured image. The physics hash survived every draw.\n";
            std::cout<<"Graphics checks passed\n";
        }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
    }
}
