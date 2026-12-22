#include "gamepad.hpp"
#include "pilot.hpp"
#include "telemetry.hpp"
#include "tirelab.hpp"
#include <chrono>
#include <fstream>
#include <iostream>

using namespace pg;
using namespace pg::art;
using K=Key;
using B=PadKey;
using S=Screen;
using L=Location;
using Page=tires::Page;
namespace {
void require(bool ok,const std::string& why){if(!ok)throw std::runtime_error(why);}
struct Samples {
    int checked=0,lift=0,slipping=0;
    double maxSlip=0.,maxLoad=0.,worstSpin=0.,worstScrub=0.,worstGrip=0.;
    void take(const Car& car){
        auto data=telemetry::measure(car.state);
        for(int i=0;i<4;i++){
            const auto& w=car.state.wheels[i];
            tires::Reading r(car,i);
            if(w.detached||w.load<1.){
                require(!r.loaded()&&r.load==0.&&r.at==car.hub(i)&&norm2(r.sliding)==0.&&norm2(r.road)==0.,"Contact shown through air");
                ++lift;continue;
            }
            require(r.loaded()&&r.road==w.force&&r.at==w.contact,"Force or point differs");
            require(abs(norm(r.forward)-1.)<1.e-10&&abs(norm(r.left)-1.)<1.e-10&&abs(dot(r.forward,r.normal))<1.e-10,"Bad tire basis");
            require(abs(dot(r.shear,r.forward)-w.fx)<1.e-6&&abs(dot(r.shear,r.left)-w.fy)<1.e-6,"Shear axis");
            double bands=0.;
            for(auto& b:w.tire.band)bands+=b.load;
            require(abs(bands-w.load)<1.e-6,"Tread load");
            worstSpin=max(worstSpin,abs(dot(r.sliding,r.forward)+data[telemetry::Spin][i]));
            worstScrub=max(worstScrub,abs(dot(r.sliding,r.left)-data[telemetry::Scrub][i]));
            if(w.grip>1.)worstGrip=max(worstGrip,abs(100.*sat(r.used)-data[telemetry::Grip][i]));
            maxSlip=max(maxSlip,norm(r.sliding));maxLoad=max(maxLoad,r.load);
            ++checked;slipping+=norm(r.sliding)>2.;
        }
    }
};
}
int main(int argc,char** argv){
    @autoreleasepool{
        try{
            [NSApplication sharedApplication];
            fs::path dir=argc>=2?argv[1]:"runs/forces";
            fs::create_directories(dir);
            auto profile=dir/("test-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
            std::ofstream out(dir/"report.md");
            out<<"# Tire forces and contact motion\n\n";
            auto check=[&](bool ok,const char* why){require(ok,why);out<<"- "<<why<<".\n";out.flush();};
            auto pilot=std::make_unique<Pilot>(profile);
            auto& p=*pilot;auto& g=p.game;auto& lens=p.tires;
            Renderer render(MTLCreateSystemDefaultDevice(),"client/road.metal");
            Gamepad pad;PadState input;p.gamepad=true;pad.apply(p,input);
            auto press=[&](B k){
                if(k==B::LT||k==B::RT){
                    double& pedal=k==B::RT?input.power:input.brake;
                    pedal=1.;pad.apply(p,input);pedal=0.;pad.apply(p,input);
                }else{input[k]=true;pad.apply(p,input);input[k]=false;pad.apply(p,input);}
            };
            int frames=0;
            auto draw=[&](std::string title,int width=1440,int height=810){
                @autoreleasepool{
                    auto before=g.shown().hash();
                    auto f=p.frame(double(width)/height);
                    if(lens.showing(p)){
                        require(f.xray==lens.cutaway&&f.service==lens.cutaway&&!f.spot&&!f.mirror&&f.camera.view==3,"Unexpected force camera in "+title);
                        require(f.flatView==(lens.page==Page::Wear),"Wear overlay routing");
                        require(f.thermogram==(lens.page==Page::Heat),"Thermal overlay routing");
                        tires::Projection projection(f.camera,p.width,p.height);
                        auto center=projection.pixel(f.camera.target);
                        require(center&&abs(center->x-p.width*(1.+f.camera.shift)*.5)<.001&&
                                abs(center->y-p.height*(1.-f.camera.raise)*.5)<.001&&
                                !projection.pixel(f.camera.position),"Projection center or near plane");
                        for(int i=0;i<4;++i){
                            auto dot=projection.pixel(tires::Reading(g.shown(),i).at);
                            require(dot&&dot->x>0&&dot->y>0&&dot->x<p.width&&dot->y<p.height,"Missing tire in "+title);
                        }
                    }
                    p.present(render,width,height);
                    auto pixels=render.capture(g,f,width,height);
                    pixels.png(dir/(title+".png"));++frames;
                    require(before==g.shown().hash(),"Drawing changed a physical state");
                    for(auto& h:p.hits)
                        require(h.area.x>=-.01&&h.area.y>=-.01&&h.area.x+h.area.w<=p.width+.01&&h.area.y+h.area.h<=p.height+.01,
                                "Off-screen hit region in "+title);
                }
            };
            auto click=[&](K key){
                for(auto& h:p.hits)if(h.kind==Click::KeyAction&&h.index==int(key)){
                    auto r=h.area;p.mouse(r.x+r.w*.5,r.y+r.h*.5,1);p.release();return;
                }
                throw std::runtime_error("Missing mouse action");
            };
            Samples samples;
            auto solve=[&](Driver raw){p.step(raw);samples.take(g.car);};
            p.launch(Mode::Free,L::SplitGrade,false);
            p.config.view=1;p.hideHUD=true;
            press(B::Down);draw("vehicle",1280,960);
            press(B::Y);
            check(p.screen==S::Inspect&&lens.active&&lens.cutaway&&!p.hideHUD&&lens.page==Page::Load,
                  "Y opens the tire overlay from inspection, including with the cockpit HUD off");
            check(tires::Reading(g.car,0).status==tires::Status::Start,"The initial static load is distinguished from a live reading");
            draw("staged",1280,960);
            press(B::B);
            check(lens.active&&p.screen==S::Drive&&p.config.view==1,"Returning to the drive preserves the selected regular camera");
            press(B::Up);
            check(!lens.active&&p.diagnostics==0&&p.config.view==1,"Telemetry closes the overlay without changing the prior page");
            g.restart(Mode::Free,L::SplitGrade,false,0,97,0,{},75);
            for(int i=0;i<75;i++)solve({0.,1.,0.,0.,true});
            require(g.car.state.wheels[1].tire.band[0].surface!=g.car.state.wheels[1].tire.band[2].surface,"Expected boundary under FR");
            auto stripe=g.car.hash();
            press(B::Down);press(B::Y);press(B::RB);
            check(p.corner==1&&lens.active,"Select the right front tire");
            draw("load");
            press(B::Right);draw("grip");
            press(B::A);draw("solid");
            press(B::A);press(B::Down);draw("slip");
            press(B::Right);draw("bands",1200,900);
            check(lens.page==Page::Tread&&g.car.hash()==stripe,"Four readings and two body views leave the drive untouched");
            click(K::Left);require(lens.page==Page::Slip,"Previous page mouse target");
            click(K::Right);press(B::B);draw("split");
            p.tap(K::Replay);g.playing=false;p.seek(g.run.size());
            check(p.screen==S::Replay&&lens.showing(p)&&g.shown().hash()==stripe,"Last replay frame restores all three band loads");
            draw("replay",1600,900);
            press(B::LT);
            check(g.playHead==74&&g.shown().hash()!=stripe,"Left trigger steps the physical recording by 2 ms");
            press(B::LB);press(B::Right);draw("wear",1200,900);
            require(lens.page==Page::Wear,"Inspect wear during rewind");
            press(B::Right);draw("heat-detail",1200,900);
            press(B::B);draw("heat-replay");
            check(lens.page==Page::Heat&&g.playHead==74&&g.car.hash()==stripe,"Thermal inspection preserves the replay cursor and the running car");
            press(B::LB);press(B::Right);press(B::B);
            check(p.screen==S::Replay&&g.playHead==74&&lens.page==Page::Load,"Change readings in inspection without losing the paused frame");
            press(B::RT);
            check(g.shown().hash()==stripe,"Forward step reproduces the same state");
            press(B::X);
            check(!lens.showing(p)&&p.plot.open,"Graphs have priority over force tags");
            press(B::X);
            press(B::RB);
            check(!lens.active&&p.config.view==1,"Right bumper exits the replay overlay and restores the cockpit");
            press(B::B);
            require(p.screen==S::Drive,"Return to drive");
            p.launch(Mode::Free,L::Ice,false);
            g.flags|=Controls::NoTC|Controls::NoESC;
            for(int i=0;i<715;i++)solve({0.,1.,0.,0.,true});
            double back=0.;
            for(int i=0;i<4;i++){
                tires::Reading w(g.car,i);
                back=min(back,dot(w.forward,w.sliding));
            }
            check(back< -4.,"TC-off wheelspin moves the tire surface backward across the ice");
            p.gamepad=p.usingPad=false;p.tap(K::Inspect);p.tap(K::Reset);p.tap(K::Right);p.tap(K::Right);
            draw("ice-detail",1440,900);
            p.tap(K::Back);draw("ice");
            p.tap(K::Inspect);p.tap(K::Reset);p.tap(K::Back);
            check(!lens.active&&g.flags&Controls::NoTC,"A keyboard-only round trip leaves traction control off");
            g.flags=Controls::Raw;
            p.launch(Mode::Free,L::Pad,false);
            g.restart(Mode::Free,L::Pad,true,66);
            for(int i=0;i<740;i++)solve({i<120?0.:.32,.19,0.,0.,true});
            p.tap(K::Inspect);p.tap(K::Reset);p.tap(K::Left);
            check(lens.page==Page::Grip,"Select grip used");
            draw("corner-detail");p.tap(K::Back);draw("corner");
            p.tap(K::Inspect);p.tap(K::Left);p.tap(K::Back);draw("corner-load");
            p.tap(K::Inspect);p.tap(K::Left);p.tap(K::Back);
            require(lens.page==Page::Heat,"Heat from load");
            g.restart(Mode::Free,L::Pad,false);
            g.flags|=Controls::NoTC|Controls::NoESC;
            for(int i=0;i<9500;i++)solve({1.,.55,0.,0.,true});
            double hot=-100.,cool=1000.,diff=0.;
            for(auto& wheel:g.car.state.wheels){
                auto& t=wheel.tire;
                for(auto& b:t.band){
                    hot=max(hot,b.skin);cool=min(cool,b.skin);
                    diff=max(diff,abs(t.band[1].skin-b.skin));
                }
            }
            out<<"- After 19 seconds under power the hottest strip read "<<hot<<" °C. The coldest read "<<cool
               <<" °C. Maximum shoulder to centre spread was "<<diff<<" °C.\n";
            draw("heat",1920,1080);p.tap(K::Inspect);draw("temp",1440,810);
            p.tap(K::Left);p.tap(K::Back);
            require(lens.page==Page::Wear,"Flat spots from heat");
            auto& lock=rubber::trials[rubber::lockup];
            g.flags=Controls::Raw|Controls::NoABS|Controls::Coast;
            lock.stage(g,true);
            for(int i=0;i<lock.steps;i++)solve(lock.drive(i));
            auto afterStop=g.car.hash();
            auto& tire=g.car.state.wheels[0].tire;
            require(tire.flatSpot()>.00006,"No permanent tread flat after lockup");
            out<<"- Deepest front left flat "<<1.e6*tire.flatSpot()<<" µm in sector "<<1+tire.deepest()<<".\n";
            draw("worn",1920,1080);p.tap(K::Inspect);draw("spinning",1440,810);
            draw("wear-tall",1200,900);draw("wear-wide",2048,864);p.tap(K::Back);
            p.tap(K::Replay);g.playing=false;p.seek(0);
            require(g.shown().state.wheels[0].tire.flatSpot()==0.,"Flat appeared before lockup");
            draw("before-lock");
            p.seek(3050);draw("after-lock",960,540);
            p.seek(lock.steps);
            require(g.shown().hash()==afterStop,"Tread positions lost in replay");
            p.tap(K::Back);p.tap(K::Inspect);p.tap(K::Right);p.tap(K::Right);p.tap(K::Back);
            g.flags=Controls::Raw|Controls::NoTC|Controls::NoESC;
            p.launch(Mode::Free,L::Articulation,true);
            require(!lens.active,"A new station begins on the ordinary camera");
            int light=0;
            for(int i=0;i<10000&&light<2;i++){
                solve({0.,sat(.115+.30*(3.3-g.car.speed())),sat(.16*(g.car.speed()-3.58)),0.,true});
                light=0;
                for(auto& w:g.car.state.wheels)light+=!w.detached&&w.load<1.;
            }
            check(light>=2,"Two unloaded wheels have empty markers and no road force");
            p.tap(K::Inspect);draw("quarry-info");click(K::Reset);draw("quarry-detail");
            p.tap(K::Back);draw("quarry");
            auto released=std::make_unique<Car>(g.car);
            released->state.wheels[0].detached=1;
            check(tires::Reading(*released,0).status==tires::Status::Off&&!tires::Reading(*released,0).loaded(),
                  "A separated wheel loses the attached tire readouts");
            p.launch(Mode::Free,L::AllFour,true);
            g.restart(Mode::Free,L::AllFour,true,136,97,0,Suspension{Package::Raised,0});
            for(int i=0;i<5000&&g.stunt.firstCrown<0;++i)solve({});
            check(g.stunt.firstCrown>0&&tires::Reading(g.car,0).normal.z<-.9,"The normal inverts at the top of the loop");
            p.tap(K::Inspect);p.tap(K::Reset);draw("inverted");
            p.tap(K::Back);draw("crown");
            require(samples.checked>20000&&samples.lift&&samples.slipping,"Coverage");
            check(samples.worstSpin<.00002&&samples.worstScrub<.00002&&samples.worstGrip<.00001,
                  "Projected spin, side slip and grip use agree with the recorded graph channels");
            out<<"\nMeasured "<<samples.checked<<" loaded corners and "<<samples.lift<<" unloaded readings, including "
               <<samples.slipping<<" with slip above 2 m/s. Maximum slip was "<<samples.maxSlip
               <<" m/s and peak load "<<samples.maxLoad*.001<<" kN. Largest differences against the replay graphs were "
               <<samples.worstSpin<<" m/s longitudinal, "<<samples.worstScrub<<" m/s lateral and "<<samples.worstGrip
               <<" percentage points of grip. "<<frames<<" Metal views were read back with the original state hash intact.\n";
            std::error_code ec;fs::remove_all(profile,ec);
            return 0;
        }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
}

