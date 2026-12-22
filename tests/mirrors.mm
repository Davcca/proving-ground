#include "pilot.hpp"
#include "gamepad.hpp"
#include "rear.hpp"
#include "driver.hpp"
#include <fstream>
#include <iostream>

using namespace pg;
using namespace pg::art;
using K=Key;
using L=Location;
int main(int argc,char** argv){
    @autoreleasepool{
        try{
            [NSApplication sharedApplication];
            fs::path dir=argc>1?argv[1]:"runs/mirrors";fs::create_directories(dir);
            std::ofstream out(dir/"report.md");
            out<<"# Mirrors and reversing\n\n";
            auto require=[](bool ok,std::string msg){if(!ok)throw std::runtime_error(msg);};
            auto check=[&](bool ok,const char* why){require(ok,why);out<<"- "<<why<<".\n";out.flush();};
            auto owner=std::make_unique<Pilot>();
            auto& p=*owner;auto& g=p.game;
            Renderer render(MTLCreateSystemDefaultDevice(),"client/road.metal");
            auto capture=[&](std::string title,int w=1600,int h=900){
                @autoreleasepool{
                    auto hash=g.car.hash();
                    p.previous=sample(g.shown());p.rig.cut=true;
                    auto f=p.frame(double(w)/h);p.present(render,w,h);
                    render.capture(g,f,w,h).png(dir/(title+".png"));
                    require(hash==g.car.hash(),"Mirror changed the drive on "+title);
                    return render.stats();
                }
            };
            p.launch(Mode::Free,L::Straight,false);
            p.config.mirror=true;p.config.view=1;
            p.since=10.;p.driveTime=10.;p.time=10.;p.dt=1./60.;
            for(int i=0;i<80;i++)p.step({});
            auto forward=capture("ahead");
            render.mirrors().png(dir/"atlas.png");
            p.rig.lookX=-.34;auto left=capture("left");
            render.mirrors().png(dir/"left-atlas.png");
            p.rig.lookX=.42;auto right=capture("right");
            render.mirrors().png(dir/"right-atlas.png");
            std::cerr<<forward.mirrorMask<<" / "<<left.mirrorMask<<" / "<<right.mirrorMask<<std::endl;
            check((forward.mirrorMask&1)&&(left.mirrorMask&2)&&(right.mirrorMask&4),"Each mirror can be seen from the driver's seat");
            p.config.mirror=false;
            check(!capture("off").mirrorMask,"Turning off mirrors skips their render passes");
            p.config.mirror=true;
            g.car.state.shell.impactFrame.housings[1].released=1;
            check(!(capture("released").mirrorMask&4),"A lost right housing stops its live reflection");
            g.car.state.shell.impactFrame.housings[1].released=0;
            p.rig.lookX=0.;
            p.config.view=0;
            check(!capture("chase").mirrorMask,"No mirrors are drawn in the chase view");
            p.launch(Mode::Free,L::Loading,false);p.config.view=0;
            p.since=10.;p.driveTime=10.;p.time=10.;p.dt=1./60.;
            p.tap(Key::Reverse);
            check(g.gear<0&&capture("back").rearPixels>0,"Changing into reverse at rest starts the camera");
            for(int i=0;i<330;i++)p.step({.79,0.,.6,0.,true});
            capture("bend");
            p.config.view=1;
            p.hideHUD=true;
            check(capture("seat").rearPixels>0,"Cockpit keeps the camera with the HUD hidden");
            render.instruments().png(dir/"screen.png");
            p.hideHUD=false;
            p.config.view=0;
            auto& lid=g.car.state.shell.impactFrame.parts[int(Panel::Deck)];
            lid.moving=1;lid.angle=.41;
            check(!capture("ajar").rearPixels,"Lifting the trunk stops the rear camera");
            lid={};
            p.config.mirror=false;
            check(!capture("disabled").rearPixels,"The mirror setting disables the reverse camera too");
            p.config.mirror=true;
            p.tap(K::Reverse);
            check(g.gear>0&&!capture("forward").rearPixels,"Drive clears the camera image");
            // The test driver uses the normal documented parking attempt.
            series::test::Robot robot;
            g.startTrial(int(series::Event::Park));p.driveStart();
            int reverse=0;
            auto& score=g.progress.result;
            for(int i=0;i<32000&&!score.ended;++i){
                p.step(robot.drive(g));
                if(g.gear>=0)continue;
                if(++reverse==1045||reverse==2250||reverse==3465){
                    p.driveTime=i*spec::tick;p.time=p.driveTime+1.;p.since=p.driveTime;
                    p.config.view=0;
                    require(capture("bay-"+std::to_string(reverse)).rearPixels>0,"No camera in the bay");
                    p.config.view=1;
                    require(capture("driver-"+std::to_string(reverse)).rearPixels>0,"No cabin feed");
                    render.instruments().png(dir/("touch-"+std::to_string(reverse)+".png"));
                }
            }
            check(score.ended&&g.attempt.goal().award(score.value)==3&&g.gear<0&&reverse>3465,"Back it in still earns gold with both views active");
            out<<"The test reversed for "<<reverse*spec::tick<<" s. Finish error "<<g.attempt.delta<<" m and "<<g.attempt.error<<" degrees.\n";
            auto body=g.car.hash();
            g.review(true);
            g.seek(g.run.size()-reverse+2000);
            p.screen=Screen::Replay;
            p.config.view=0;
            check(g.reviewing&&g.shown().state.inputs.gear==-1&&capture("replay").rearPixels>0&&body==g.car.hash(),"Playing a recorded gear change leaves the live car untouched");
            g.review(false);
            out<<"\n## Steering path\n\nThe guide estimates where the rear corners of the intact body will go. The positions in this test use the measured suspension geometry after a held steering input. The test drives backwards on flat, dry pavement with the same input held and a target of 1.45 m/s. At each distance travelled along the rear axle path it compares both predicted corners with their solved positions. Differences are horizontal distances in centimetres. The guides do not predict future tire slip or avoid obstacles.\n\n"
                "| Setup | Stick | Curvature per m | 0.5 m | 1 m | 2 m | 4 m |\n"
                "|---|---:|---:|---:|---:|---:|---:|\n";
            double worst2=0.,worst4=0.;
            for(auto kit:{Package::Road,Package::Circuit,Package::Raised})for(double steer:{-1.,-.7,-.4,0.,.4,.7,1.}){
                g.setup.load.kit={kit,0};
                g.restart(Mode::Free,L::Straight,false);g.changeGear(-1);
                require(g.car.spec.load.kit.type==kit,"Wrong suspension");
                for(int i=0;i<400;++i)g.tick({steer,0.,.68,0.,true});
                parking::Path line(g.car.state);
                require(line.valid,"No predicted path");
                Pose start=g.car.frame(),previous=start;
                double length=0.,d=0.;
                out<<"| "<<std::array{"Road","Circuit","Raised"}[int(kit)]<<" | "<<steer<<" | "<<line.curvature<<" | ";
                for(double mark:{.5,1.,2.,4.}){
                    while(length<mark&&g.car.state.clock<9.){
                        double speed=-g.car.speed();
                        g.tick({steer,sat(.112+.4*(1.45-speed)),sat(.15*(speed-1.73)),0.,true});
                        auto now=g.car.frame();
                        d=norm((now.p-previous.p).flat());
                        length+=d;
                        if(length<mark)previous=now;
                    }
                    require(length>=mark&&d>0.,"Failed to back up");
                    auto now=g.car.frame();
                    auto car=interpolate(previous,now,1.-(length-mark)/d);
                    previous=now;
                    double error=0.;
                    for(int s:{-1,1}){
                        V actual=car*V{spec::tail,s*spec::width*.5,0.};
                        V projected=start*line.corner(mark,s);
                        error=max(error,norm((actual-projected).flat()));
                    }
                    out<<error*100.<<" | ";
                    if(mark<=2.)worst2=max(worst2,error);
                    worst4=max(worst4,error);
                }
                out<<"\n";out.flush();
            }
            out<<"\nWorst at up to 2 m was "<<worst2*100.<<" cm. Worst across all four distances was "<<worst4*100.<<" cm.\n";
            require(worst2<.03&&worst4<.09,"Reversing path error");
            std::cerr<<"Worst "<<worst2<<" m, "<<worst4<<" m."<<std::endl;
            out<<"\n## Backing up to a bollard\n\nThe car starts on level ground with the same post near the left, middle and right of the rear bumper. The prediction measures travel until pressure samples on the rear cover meet the object. Here the driver keeps the wheel still and accelerates gently until the first impact.\n\n"
                "| Side | Stick | Expected m | Measured m | Difference cm |\n"
                "|---|---:|---:|---:|---:|\n";
            p.config.view=0;
            double largest=0.;
            for(int side:{1,0,-1})for(double steer:{0.,.4,-.4}){
                g.setup.load.kit={};p.launch(Mode::Free,L::Loading,false);g.changeGear(-1);
                g.car.place({1718.06+.55*side,287.25},pg::pi*.5);
                for(int i=0;i<320;i++)p.step({steer,0.,.62,0.,true});
                auto& car=g.car;
                auto reading=parking::sweep(car,parking::Path(car.state));
                out<<"| "<<std::array{"Left","Middle","Right"}[1-side]<<" | "<<steer<<" | "<<reading.gap()<<" | ";
                if(steer==0.){
                    capture("pole-"+std::to_string(side));
                    require(reading.nearest()==1-side,"Wrong side of bumper");
                }
                require(reading.close(),"Missed post");
                auto pre=car.frame();
                double length=0.;
                for(int i=0;i<1800&&!car.state.shell.impactFrame.hit();i++){
                    p.step({steer,sat(.114+.4*(1.13+car.speed())),0.,0.,true});
                    auto now=car.frame();length+=gap(now.p,pre.p);pre=now;
                    if(side==1&&steer==0&&i==410)capture("closer");
                }
                double error=abs(length-reading.gap());
                out<<length<<" | "<<error*100.<<" |\n";out.flush();
                largest=max(largest,error);
                require(car.state.shell.impactFrame.hit(),"The pressure test never reached the post");
            }
            out<<"\nWorst distance error at the bollard was "<<largest*100.<<" cm.\n\n";
            std::cerr<<"Worst post "<<largest<<" m."<<std::endl;
            require(largest<.09,"Bumper estimate unreliable");
            p.launch(Mode::Free,L::Straight,false);g.changeGear(-1);
            auto count=[&]{return parking::sweep(g.car,parking::Path(g.car.state));};
            check(!count().close(),"Clear ground gives no range alert");
            auto& m=g.car.state.markers;
            int id=int(site().apronFirst);
            auto& drum=site().markers[id];
            auto& prop=m.bodies[id];prop.along={1,0,0};prop.across={0,1,0};
            m.moved[id>>6]|=1ull<<(id&63);m.count=1;
            auto place=[&](double d){
                prop.offset=MarkerMotion::Vec::pack((g.car.frame()*V{spec::tail-d-drum.radius(),0.,0.}).flat()-drum.foot);
            };
            place(1.38);auto warning=count();
            check(warning.close()&&warning.nearest()==1,"A displaced drum is visible in the predicted path");
            capture("drum");
            place(.35);
            check(abs(count().gap()-warning.gap()+1.03)<.01,"A moving object updates the range at its new position");
            capture("drum-near");
            g.car.state.wheels[0].detached=1;
            check(!count().available,"The forecast is suppressed with a missing wheel");
            g.car.state.wheels[0].detached=0;g.car.state.shell.impactFrame.moving|=panelBit(Panel::Tail);
            check(!count().available,"A loose bumper does not report a false range");
        }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
    return 0;
}
