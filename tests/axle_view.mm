#include "gamepad.hpp"
#include "pilot.hpp"
#include "variation.hpp"
#include "weather.hpp"
#include <chrono>
#include <fstream>
#include <iostream>

using namespace pg;
using namespace pg::art;
using K=Key;
using B=PadKey;
int main(int argc,char** argv){
    @autoreleasepool{
        try{
            [NSApplication sharedApplication];
            fs::path dir=argc>1?argv[1]:"runs/axles-view";
            auto id=std::chrono::steady_clock::now().time_since_epoch().count();
            auto profile=dir/("test-"+std::to_string(id));fs::create_directories(profile);
            std::ofstream out(dir/"report.md");
            out<<"# Motor and differential tests\n\n";
            auto require=[&](bool ok,const char* why){
                if(!ok)throw std::runtime_error(why);
                out<<"- "<<why<<".\n";out.flush();
            };
            int width=argc>2?atoi(argv[2]):1680,height=argc>3?atoi(argv[3]):945;
            Renderer render(MTLCreateSystemDefaultDevice(),"client/road.metal");
            auto ptr=std::make_unique<Pilot>(profile);
            auto& p=*ptr;auto& g=p.game;
            Gamepad pad;PadState input;
            auto press=[&](B key){input[key]=true;pad.apply(p,input);input[key]=false;pad.apply(p,input);};
            int frames=0;
            auto capture=[&](std::string name){
                auto hash=g.shown().hash();
                Frame f=p.frame(double(width)/height);
                p.present(render,width,height);
                render.capture(g,f,width,height).png(dir/(name+".png"));
                if(g.shown().hash()!=hash)throw std::runtime_error("Render changed physics");
                ++frames;
            };
            p.gamepad=true;pad.apply(p,input);
            auto& e=p.experiment;
            p.launch(Mode::Free,Location::Bump,true);
            for(int i=0;i<320;i++)g.tick({});
            auto baseline=g.car.hash();
            press(B::Options);press(B::RB);
            require(p.screen==Screen::Settings&&p.page==1&&p.rowCount()==10,"The Assists page includes both axle settings");
            for(int i=0;i<2;++i)press(B::Up);
            require(p.drivetrainRow()&&p.cursor==Pilot::ClutchRow&&!g.setup.load.drive.bits,"Clutches are open on the standard car");
            capture("open");
            press(B::X);
            require(e.ready()&&e.kind(e.tab)==12&&e.sample&&e.source.fresh&&
                e.request.factor==variation::LimitedSlip&&e.request.value==1.,"X starts a paired Split climb launch");
            auto result=e.job->result;
            out<<"  - At 35% accelerator after 4 seconds, open "<<result.a.exit<<" km/h, two clutches "<<result.b.exit<<" km/h."
               <<" Peak transfer "<<result.b.clutchNm[0]<<" and "<<result.b.clutchNm[1]<<" N·m.\n";
            require(e.sample->size()==2000&&e.location==Location::SplitGrade&&result.b.exit>result.a.exit+10.&&
                    result.a.clutchNm[0]==0.&&result.a.clutchNm[1]==0.&&
                    result.b.clutchNm[0]>125.&&result.b.clutchNm[1]>125.,"The paired launch changes axle torque and forward speed");
            capture("launch");
            press(B::A);
            require(e.watching()&&p.plot.group==telemetry::WheelDrive&&p.plot.solo<0&&e.split,"The comparison opens on four torque traces");
            capture("transfer");
            press(B::B);
            press(B::Right);press(B::A);
            require(e.ready()&&e.request.value==2.&&e.job->result.b.clutchNm[0]==0.&&e.job->result.b.clutchNm[1]>0.,"The same tape also runs with just a rear clutch");
            capture("rear");
            press(B::B);
            require(p.drivetrainRow()&&p.cursor==Pilot::ClutchRow&&g.car.hash()==baseline&&g.run.size()==320,"Closing restores the setup row and the original drive");
            press(B::Right);
            require(g.car.spec.load.drive.clutches()==Clutches::Both,"Both clutches installed immediately");
            capture("both");
            press(B::Up);
            require(p.cursor==Pilot::MotorsRow,"Move up one row to Drive motors");
            p.tap(K::Space);
            require(e.ready()&&e.sample&&e.sample->size()==3000&&e.request.factor==variation::DriveUnits&&
                    e.request.value==1.&&e.location==Location::Straight,"Space compares both motors with rear drive");
            result=e.job->result;
            out<<"  - Full throttle after 6 seconds, two motors "<<result.a.exit<<" km/h, rear only "<<result.b.exit<<" km/h.\n";
            require(result.a.exit>result.b.exit+8.&&result.a.energy>result.b.energy,"An inactive front inverter reduces acceleration");
            capture("straight");
            p.tap(K::Back);p.tap(K::Right);
            require(g.car.spec.load.drive.motors()==Motors::Rear&&g.car.state.ev.motor[0].torque==0.,"Front motor switched off immediately");
            capture("motors");
            p.tap(K::Back);
            require(p.screen==Screen::Drive&&g.car.spec.load.drive==g.setup.load.drive&&
                    g.run.size()==320&&g.run.verify()==-1,"Drive keeps its inputs and both axle changes");
            auto prefs=g.setup.load.drive;
            auto next=std::make_unique<Pilot>(profile);
            require(next->game.setup.load.drive==prefs,"Axle choices survive a restart");
            p.tap(K::Reset);
            require(g.car.spec.load.drive==prefs&&g.car.spec.load.drive.powered(1)&&!g.car.spec.load.drive.powered(0),"The next start uses the selected hardware");
            auto cfg=profile/"driver.cfg";
            std::ifstream in(cfg);std::string txt((std::istreambuf_iterator<char>(in)),{});
            auto k=txt.rfind("axles ");
            require(k!=std::string::npos,"The optional configuration extension is present");
            for(auto bad:{"","axles 3 2\n","axles -1 0\n","axles 1 4\n","axles 0 -2\n","axles 255 3\n","zzz 1 1\n"}){
                std::ofstream(cfg)<<txt.substr(0,k)<<bad;
                auto cold=std::make_unique<Pilot>(profile);
                if(cold->game.setup.load.drive.bits||cold->config.video!=p.config.video||
                   cold->config.tactile.crisp!=p.config.tactile.crisp)
                    throw std::runtime_error("Old or corrupt profile changed controls");
            }
            p.asynchronous=true;
            press(B::Options);
            require(p.page==1&&p.cursor==0,"Reopening Setup remembers the Assists page");
            press(B::Up);press(B::Up);press(B::X);press(B::B);
            if(e.running())e.job->finished.wait();
            e.update(p);
            require(p.drivetrainRow()&&p.cursor==Pilot::ClutchRow&&!e.job,"Cancelling during initial setup restores the same row");
            press(B::Down);press(B::Right);
            require(p.cursor==Pilot::StockRow&&g.setup.load.drive==DriveKit{},"Stock setup restores the open twin-motor car");
            p.tap(K::Back);
            g.setup.load.drive.set(Clutches::Both);
            p.config.video.hud=115;p.config.view=0;
            p.launch(Mode::Free,Location::SplitGrade,false);
            p.diagnostics=0;
            for(int i=0;i<5&&p.diagnostics!=2;++i)p.tap(K::Telemetry);
            require(p.diagnostics==2,"The power display is available at Split climb");
            for(int i=0;i<400;++i)g.tick({0.,.35,0.,0.,true});
            require(g.car.state.wheels[3].drive>g.car.state.wheels[2].drive+180.,"The dry rear tire receives more torque");
            capture("torque");
            g.setup.load.drive.set(Motors::Front);
            p.tap(K::Reset);
            for(int i=0;i<525;++i)g.tick({0.,.35,0.,0.,true});
            require(g.car.state.ev.motor[1].electric==0.,"Rear inverter stays off during the drive");
            capture("front");
            out<<"\n"<<frames<<" views captured in Metal. The tests use a temporary profile and synthetic controller inputs.\n";
        }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
    return 0;
}
