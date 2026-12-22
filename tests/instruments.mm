#include "gamepad.hpp"
#include "pilot.hpp"
#include "telemetry.hpp"
#include <chrono>
#include <fstream>
#include <iostream>

using namespace pg;
using namespace pg::art;
using K=Key;
using B=PadKey;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
double difference(const Bitmap& a,const Bitmap& b,int x,int y,int w,int h){
    require(a.width==b.width&&a.height==b.height&&a.width==900&&a.height==555,"Instrument size");
    double total=0;
    for(int row=y;row<y+h;row++)for(int col=x;col<x+w;col++){
        size_t k=4*(row*a.width+col);
        for(int i=0;i<3;i++)total+=abs(int(a.bytes[k+i])-int(b.bytes[k+i]));
    }
    return total/(w*h*3.);
}
}
int main(int argc,char** argv){
    @autoreleasepool{
        try{
            [NSApplication sharedApplication];
            fs::path dir=argc>1?argv[1]:"runs/instruments";
            auto id=std::chrono::steady_clock::now().time_since_epoch().count();
            auto profile=dir/("test-"+std::to_string(id));fs::create_directories(profile);
            std::ofstream out(dir/"report.md");
            out<<"# Cockpit instruments\n\n";
            auto check=[&](bool ok,const char* why){require(ok,why);out<<"- "<<why<<".\n";out.flush();};
            int width=argc>2?atoi(argv[2]):1280,height=argc>3?atoi(argv[3]):720;
            Renderer render(MTLCreateSystemDefaultDevice(),"client/road.metal");
            auto ptr=std::make_unique<Pilot>(profile);
            auto& p=*ptr;auto& g=p.game;
            Gamepad pad;PadState input;
            auto press=[&](B key){input[key]=true;pad.apply(p,input);input[key]=false;pad.apply(p,input);};
            int frames=0;
            auto capture=[&](std::string name,int page){
                p.previous=sample(g.shown());p.rig.cut=true;
                auto hash=g.shown().hash();
                Frame f=p.frame(double(width)/height);
                require(f.camera.view==1&&!f.hud&&f.cabinPage==page,"Cockpit or overlay state");
                p.present(render,width,height);
                render.capture(g,f,width,height).png(dir/(name+".png"));
                auto face=render.instruments();
                face.png(dir/(name+"-screen.png"));
                require(g.shown().hash()==hash,"Render changed physics");
                ++frames;
                return face;
            };
            p.launch(Mode::Free,Location::Straight,true);
            p.gamepad=true;pad.apply(p,input);
            press(B::RB);press(B::R3);
            check(p.hideHUD&&p.config.view==1,"RB selects the cockpit and R3 hides the HUD");
            auto start=capture("road",0);
            Bitmap baseline(900,555);drawDisplay(baseline,g);
            double diff=difference(start,baseline,0,0,900,555);
            out<<"- Mean absolute color difference between the atlas and bitmap versions of the map is "<<diff<<" levels out of 255.\n";
            check(diff<4.,"The speed, gear, steering graphic and map match the still-image reference");
            g.flags|=Controls::Raw;
            for(int i=0;i<350;i++)p.step({.22,.55,0.,0.,true});
            auto moving=capture("bend",0);
            check(difference(start,moving,30,65,278,124)>5.,"The speed or steering display updates between images without a render timer");
            press(B::Up);
            auto grip=capture("grip",1);
            auto t=telemetry::measure(g.car.state);
            double use=*std::max_element(t.group[telemetry::Grip].begin(),t.group[telemetry::Grip].end());
            out<<"- Maximum grip used in the turn reaches "<<use<<"%.\n";
            check(use>70.&&difference(grip,moving,350,90,520,304)>85.,"D-pad Up displays the tire force circles with the driving HUD hidden");
            for(int i=0;i<150;i++)p.step({.11,0.,1.,0.,true});
            p.tap(K::Telemetry);
            auto brake=capture("brake",2);
            check(g.car.state.wheels[0].brake.actual>10.&&difference(grip,brake,350,90,520,304)>6.,"The torque page shows the simulated friction brakes under load");
            p.tap(K::Telemetry);auto accel=capture("forces",3);
            check(abs(g.car.state.ev.filteredX)>2.&&difference(brake,accel,350,90,520,304)>6.,"A braking input reaches the acceleration display");
            p.tap(K::Telemetry);auto loaded=capture("loaded",4);
            p.tap(K::Replay);p.seek(g.run.size());g.playing=false;
            auto replay=capture("pause",4);
            check(difference(loaded,replay,350,90,520,304)<.01,"A paused replay retains the live wheel loads");
            p.seek(130);auto prior=capture("prior",4);
            check(difference(prior,replay,350,90,520,304)>2.,"Stepping back updates loads even while paused");
            p.tap(K::Replay);p.diagnostics=0;
            p.launch(Mode::Free,Location::Articulation,true);
            if(!p.hideHUD)p.tap(K::Overlay);
            press(B::Up);int lifted=0;
            for(int i=0;i<10000&&lifted<2;i++){
                p.step({0.,sat(.115+.30*(3.3-g.car.speed())),sat(.16*(g.car.speed()-3.58)),0.,true});
                lifted=0;
                for(auto& wheel:g.car.state.wheels)lifted+=!wheel.detached&&wheel.load<1.;
            }
            auto air=capture("diagonal",4);
            check(lifted>=2&&difference(loaded,air,350,90,520,304)>3.,"The Quarry opens on the load page and registers two lifted wheels");
            p.tap(K::Telemetry);
            auto shares=capture("patches",5);
            check(difference(shares,air,350,90,520,304)>4.,"Twelve individual tread loads replace four wheel positions");
            p.tap(K::Telemetry);
            auto released=capture("air",1);
            check(difference(released,grip,350,90,520,304)>4.,"Airborne tires and loaded tires have different force displays");
            p.tap(K::Overlay);
            check(!p.hideHUD&&p.diagnostics==1,"The full telemetry panel can be brought back without changing pages");
            p.tap(K::Overlay);p.diagnostics=0;
            g.restart(Mode::Free,Location::Straight,true,100);
            g.tireFault=2;
            for(int i=0;i<Game::faultAt;++i)p.step({});
            auto intact=capture("pressurized",0);
            for(int i=0;i<890;++i)p.step({});
            auto deflated=capture("flat",0);
            check(g.car.state.wheels[1].tire.kPa<10.&&difference(intact,deflated,227,280,86,75)>4.,
                "With the HUD off a front right leak still appears next to the correct wheel");
            p.tap(K::Telemetry);capture("pressure",1);
            out<<"\n"<<frames<<" views rendered at "<<width<<" × "<<height<<". Each 900 × 555 screen texture was read back separately. "
                <<"The state hash before and after each view matched.\n";
            require(bool(out),"report");
            std::cout<<frames<<" instrument views\n";
            return 0;
        }catch(std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
    }
}
