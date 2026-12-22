#include "gamepad.hpp"
#include "pilot.hpp"
#include <fstream>
#include <iostream>

using namespace pg;
using namespace pg::art;
using B=PadKey;
using K=Key;
using L=Location;
using S=Screen;
namespace v=pg::variation;
namespace {
void require(bool ok,const std::string& why){if(!ok)throw std::runtime_error(why);}
}
int main(int argc,char** argv){
    @autoreleasepool{
        try{
            [NSApplication sharedApplication];
            fs::path dir=argc>1?argv[1]:"runs/contact";
            fs::create_directories(dir);
            std::ofstream out(dir/"report.md");
            out<<"# Tire contact display\n\n";
            auto check=[&](bool ok,const char* why){require(ok,why);out<<"- "<<why<<".\n";out.flush();};
            int width=argc>2?atoi(argv[2]):1280,height=argc>3?atoi(argv[3]):720;
            Renderer r(MTLCreateSystemDefaultDevice(),"client/road.metal");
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
                    auto f=p.frame(double(width)/height);
                    p.present(r,width,height);
                    auto frame=r.capture(g,f,width,height);
                    if(argc>2)frame.png(dir/(name+".png"));
                    for(auto& h:p.hits)
                        require(h.area.x+h.area.w<=p.width+.1&&h.area.y+h.area.h<=p.height+.1,
                                "Out of bounds button in "+name);
                    require(hash==g.shown().hash(),"Drawing changed physics");
                    if(p.paired())require(f.original&&f.original->playHead==g.playHead&&r.stats().views==2,"Paired playback");
                    views++;
                }
            };
            auto at=[&](L l){
                p.enter(S::Stations);p.chooseStation(stationIndex(l));p.tap(K::Reset);
                require(p.lineMenu()&&p.selectedCM()==0,"Empty line menu");
            };
            auto prepare=[&](L loc,int cm){
                at(loc);
                for(int i=0;i<abs(cm)/5;i++)p.tap(cm>0?K::A:K::D);
                require(p.selectedCM()==cm,"Map line selection");
                p.diagnostics=0;p.config.view=0;p.hideHUD=false;
            };
            at(L::SplitGrade);p.gamepad=true;
            draw("center");
            for(int i=0;i<15;i++)lean(-1);
            draw("split");
            check(p.selectedCM()==75&&p.preview.front[1][0].surface!=p.preview.front[1][2].surface,
                  "A left stick adjustment puts the right tire across the ice boundary");
            press(B::A);
            auto fresh=g.car.hash();
            check(p.screen==S::Drive&&g.launchCM==75,"The controller launches from the chosen line");
            for(int i=0;i<500;i++)g.tick({0.,1.,0.,0.,true});
            press(B::Y);
            check(g.car.hash()==fresh&&g.launchCM==75,"A retry restores that line and steering");
            p.tap(K::Map);
            require(p.selectedCM()==75,"Map forgot active offset");
            lean(-1);press(B::B);p.tap(K::Map);
            check(p.selectedCM()==75,"Cancelling the map discards a pending move");
            press(B::Y);require(p.selectedCM()==0,"Reset to center");
            for(int i=0;i<23;i++)lean(1);
            require(p.selectedCM()==-100,"Maximum offset");
            press(B::B);
            p.noticeLeft=0.;
            for(int i=0;i<75;i++)g.tick({0.,1.,0.,0.,true});
            press(B::Up);
            check(p.diagnostics==5,"The first telemetry page on a shifted line is tread load");
            draw("split-live");
            auto& wheel=g.car.state.wheels[1];
            check(wheel.tire.band[0].surface!=wheel.tire.band[2].surface,"Right shoulder and inner band are on different materials");
            for(int i=75;i<1000;i++)g.tick({0.,1.,0.,0.,true});
            draw("drift");
            check(wheel.tire.band[0].surface==Surface::Ice&&wheel.tire.band[2].surface==Surface::Ice,
                  "Power on the split sends the whole front axle over the boundary");
            for(int i=0;i<5;i++)press(B::Up);
            require(!p.diagnostics,"Telemetry cycle");
            prepare(L::Garden,40);draw("garden");press(B::A);p.tap(K::Telemetry);
            int k=0;
            for(;k<5200;k++){
                g.tick({});
                auto& w=g.car.state.wheels[0];
                if(w.load>2500.&&w.tire.band[2].load<w.load*.09)break;
            }
            check(k<5200,"The loaded front left tire nearly unloads its outer shoulder in the rock garden");
            draw("rock");
            prepare(L::Pole,-45);draw("pole");
            prepare(L::Straight,85);p.tap(K::W);p.tap(K::W);draw("depth");
            check(p.stationWeather==Weather::Downpour&&p.preview.where==L::Straight,"The launch strip shows film depth in a downpour");
            press(B::B);
            g.setup.road.weather=Weather::Clear;
            prepare(L::Split,-80);p.gamepad=false;draw("stripe");
            press(B::A);p.tap(K::Telemetry);g.flags=Controls::Raw;
            for(int i=0;i<3700;i++){
                g.tick({0.,0.,i>=150?1.:0.,0.,true});
                if(i==235)draw("braking");
            }
            auto live=g.car.hash();p.tap(K::Replay);p.seek(236);
            draw("paused");press(B::L3);
            auto& ex=p.experiment;
            check(p.screen==S::Repeat&&ex.source.fresh&&ex.request.factor==v::LineOffset&&ex.request.value==0.,
                  "What if opens with a return to the center line");
            draw("line");press(B::Left);
            check(ex.request.value==5.,"Left moves the starting line left in What if");
            press(B::Right);press(B::A);
            check(ex.ready()&&ex.job->result.a.stop+10.<ex.job->result.b.stop,"Identical brake inputs produce distinct stopping distances");
            draw("stops");press(B::A);
            require(p.paired()&&p.plot.open&&p.plot.group==telemetry::Grip,"Paired view opens on grip");
            p.seek(236);p.scroll(40.);
            auto plot=[&](telemetry::Group metric,const char* name){
                p.plot.group=metric;p.plot.solo=0;p.plot.aim();p.plot.dirty=true;
                draw(name);
            };
            plot(telemetry::Grip,"force");plot(telemetry::Load,"load");plot(telemetry::Spin,"slip");
            plot(telemetry::Film,"film");plot(telemetry::Tread,"tread");
            check(p.paired()&&g.playHead==236&&ex.job->original->playHead==236,
                  "Paired inspection samples the same 2 ms step for each close-up");
            p.tap(K::Back);p.tap(K::Back);
            check(p.screen==S::Replay&&g.car.hash()==live&&g.launchCM==-80,"Exiting the experiment preserves the actual drive");
            out<<"\n"<<views<<" views rendered at "<<width<<" × "<<height<<".\n";
            return 0;
        }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
    }
}
