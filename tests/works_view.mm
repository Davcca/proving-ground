#include "works_driver.hpp"
#include "gamepad.hpp"
#include "pilot.hpp"
#include <chrono>
#include <fstream>
#include <iostream>

using namespace pg;
using namespace pg::art;
using S=Screen;
using B=PadKey;
using K=Key;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
}
int main(int argc,char** argv){
    @autoreleasepool{
        try{
            [NSApplication sharedApplication];
            fs::path dir=argc>1?argv[1]:"runs/works-view";
            fs::path profile=dir/("test-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
            fs::create_directories(profile);
            std::ofstream out(dir/"report.md");
            out<<"# The Works controls and camera\n\n";
            auto check=[&](bool ok,const char* why){require(ok,why);out<<"- "<<why<<".\n";out.flush();};
            int w=argc>2?atoi(argv[2]):1366,h=argc>3?atoi(argv[3]):768;
            std::unique_ptr<Renderer> render;
            if(w>0)render=std::make_unique<Renderer>(MTLCreateSystemDefaultDevice(),"client/road.metal");
            auto ptr=std::make_unique<Pilot>(profile);
            auto& p=*ptr;auto& g=p.game;
            int frames=0,spots=0;
            auto capture=[&](std::string name){
                if(!render)return;
                @autoreleasepool{
                    p.previous=sample(g.shown());p.rig.cut=true;
                    auto hash=g.shown().hash();
                    auto f=p.frame(double(w)/h);p.present(*render,w,h);
                    render->capture(g,f,w,h).png(dir/(name+".png"));
                    require(hash==g.shown().hash(),"Drawing changed physics");
                    for(auto& hit:p.hits)
                        require(hit.area.x+hit.area.w<=p.width+.1&&hit.area.y+hit.area.h<=p.height+.1,
                                "Action outside screen");
                    auto s=render->stats();
                    require(bool(s.insetWidth)==f.spot.has_value(),"Wrong inset count");
                    if(f.spot){require(s.insetWidth>100&&s.insetWidth<w/2,"View width");++spots;}
                    ++frames;
                }
            };
            auto click=[&](Click what,int index){
                for(auto& hit:p.hits)if(hit.kind==what&&hit.index==index){
                    auto r=hit.area;p.mouse(r.x+r.w*.5,r.y+r.h*.5,1);return;
                }
                throw std::runtime_error("Missing mouse target");
            };
            Gamepad pad;PadState state;
            auto press=[&](B key){
                state[key]=true;state.power=key==B::RT?1.:0.;state.brake=key==B::LT?1.:0.;
                pad.apply(p,state);state[key]=false;state.brake=state.power=0.;pad.apply(p,state);
            };
            auto stick=[&](double v){state.x=v;pad.apply(p,state);state.x=0;pad.apply(p,state);};
            p.tick(1./60.);capture("title");
            auto before=g.setup;
            p.tap(K::Six);
            check(p.worksMenu()&&p.flying&&p.station==worksFirst,"6 opens the first balance test");
            capture("plan");
            p.tap(K::Back);
            p.gamepad=true;pad.apply(p,state);
            if(render){
                capture("pad");
                click(Click::KeyAction,int(K::Six));require(p.worksMenu(),"Mouse shortcut");
                p.tap(K::Back);
            }
            press(B::LT);
            check(p.worksMenu()&&!p.entrySpeed()&&p.trialKit()->height()==74,"LT opens The Works without editing the approach speed");
            press(B::RB);
            check(p.building(),"RB from The Works opens Build");
            press(B::RB);
            check(p.passMenu()&&!p.flying,"North Pass opens from a standing start");
            press(B::RB);
            check(p.area()==0&&!p.flying,"Return to the full site without an unwanted rolling start");
            capture("map");
            if(render)click(Click::Place,worksFirst);else{press(B::LB);press(B::LB);press(B::LB);}
            require(p.worksMenu(),"Fifth tab");
            stick(1.);require(p.trialKit()->height()==94,"Raised plus trim");
            stick(1.);require(p.trialKit()->height()==-12,"Circuit");
            stick(1.);require(!p.trialKit(),"My car");
            press(B::Y);
            check(p.trialKit()->height()==74&&g.setup==before,"Suspension choice stays local to the lane");
            for(int i=0;i<works::count;i++){
                if(i)press(B::Down);
                auto name=std::to_string(i+1);
                require(p.worksMenu()&&p.station==worksFirst+i&&p.flying,"Order of lanes");
                int choice=int(std::round(start(works::location(i)).flying*3.6));
                for(;choice<works::test::speeds[i];++choice)press(B::RT);
                for(;choice>works::test::speeds[i];--choice)press(B::LT);
                capture("lane"+name);
                press(B::A);
                require(p.screen==S::Drive&&p.showCrossing()&&g.crossing.id==i&&
                        abs(g.car.speed()*3.6-works::test::speeds[i])<.001,"Approach and start");
                capture("start"+name);
                int study=-1,poses=0;
                for(int j=0;j<32000&&!g.crossing.done();j++){
                    p.step(works::test::drive(g));p.time+=spec::tick;
                    auto y=g.car.state.body.p.y;
                    if(study<0&&y>=std::array{155.1,155.8,167.,164.,211.}[i]){
                        study=g.run.size();capture("live"+name);
                        if(i==0||i==1||i==3||i==4){
                            p.config.view=1;capture("inside"+name);
                            if(render)render->instruments().png(dir/("dash"+name+".png"));
                            p.config.view=0;
                        }
                    }
                    if(j%10==0){
                        auto f=p.frame(double(w)/h);auto& a=g.car.state;
                        if(a.bridges.near(g.car.spec.road,f.camera.position,2.)){
                            ++poses;
                            tilt::Contact q;
                            require(!a.bridges.query(f.camera.position,.065,q),"Chase lens inside a beam");
                        }
                    }
                }
                check(study>0&&g.crossing.finished()&&g.setup==before&&poses&&g.machinery.best[i].medals(i)==3,
                      start(works::location(i)).label);
                capture("won"+name);
                p.tap(K::Replay);g.playing=false;g.seek(study);
                require(p.screen==S::Replay&&p.spotView().has_value(),"Replay spot view");
                capture("review"+name);
                if(i==1||i==3){
                    p.tap(K::Strip);require(p.plot.open&&p.plot.group==telemetry::Load,"Open graphs");
                    press(B::LB);
                    check(p.plot.group==telemetry::DeckPitch&&g.run.hasDecks(),"Loaded plate graphs appear only on runs that reach the decks");
                    capture("pitch"+name);
                    press(B::LB);press(B::R3);
                    check(p.plot.group==telemetry::FloorSpeed&&abs(p.plot.peakValue)>.4&&g.playHead==p.plot.peak,
                          "Jump to peak vertical speed at the contact patch");
                    press(B::L3);press(B::L3);
                    p.plot.focus(p.plot.channel);p.plot.distance=.53;
                    capture("rise"+name);
                    press(B::LB);
                    require(p.plot.group==telemetry::DeckTorque,"Torque graph");
                    int tick=g.playHead;
                    auto torque=g.run.channels(tick,telemetry::DeckTorque);
                    auto direct=telemetry::measure(g.shown().state);
                    check(torque==direct[telemetry::DeckTorque]&&
                          g.run.channels(tick,telemetry::DeckPitch)==direct[telemetry::DeckPitch]&&
                          g.run.channels(tick,telemetry::FloorSpeed)==direct[telemetry::FloorSpeed],
                          "All twelve deck channels match the reconstructed pose");
                    capture("torque"+name);
                    p.tap(K::Strip);g.seek(study);
                    auto source=g.car.hash();
                    auto& ex=p.experiment;p.tap(K::W);
                    check(ex.request.factor==variation::Metering&&ex.request.value==50.&&ex.source.decks,
                          "What if opens the hinge damper for this recording");
                    capture("dials"+name);
                    press(B::Right);require(ex.request.value==55.,"5 percent per step");
                    press(B::Y);press(B::A);
                    auto job=ex.job;
                    require(job&&job->finished.wait_for(std::chrono::seconds(120))==std::future_status::ready,"Bridge simulation timeout");
                    p.tick(0.);
                    auto& result=job->result;
                    check(ex.ready()&&ex.tab==7&&result.focus.group==telemetry::FloorSpeed&&result.focus.difference>.1&&
                          result.original==source&&source!=result.modified,"Paired deck runs with one change");
                    out<<"- "<<start(works::location(i)).label<<" with 100% and 50% pivot damping reached "
                       <<result.a.floorSpeed<<" and "<<result.b.floorSpeed<<" m/s under a tire. Stop losses were "
                       <<result.a.stops<<" and "<<result.b.stops<<" J. Peak tire loads were "
                       <<result.a.field.peakLoad*.001<<" and "<<result.b.field.peakLoad*.001<<" kN.\n";
                    capture("outcome"+name);
                    press(B::RB);require(ex.tab==0,"Wrap to first page");
                    press(B::LB);press(B::A);
                    check(p.paired()&&p.plot.open&&p.plot.group==telemetry::FloorSpeed&&p.plot.zoom==2&&
                          g.shown().spec.road.deckDamping()==50&&job->original->shown().spec.road.deckDamping()==100&&
                          g.shown().state.bridges!=job->original->shown().state.bridges,"One pose per set of dampers");
                    capture("paired"+name);
                    p.scroll(35);capture("detail"+name);
                    press(B::B);press(B::B);
                    check(g.car.hash()==source&&g.playHead==study&&!g.setup.road.metering,"Return to the original bridges and cursor");
                }
                p.tap(K::Overlay);require(!p.spotView(),"No inset on clean replay");
                capture("clean"+name);
                p.tap(K::Overlay);p.tap(K::Back);
                press(B::Y);
                check(g.car.state.bridges==tilt::Bank{}&&p.showCrossing()&&g.crossing.id==i&&
                      !g.crossing.ticks,"Retry resets every deck and retains the test");
                press(B::Left);require(p.worksMenu()&&p.station==worksFirst+i,"Selected lane preserved");
            }
            capture("complete");
            press(B::RT);press(B::RT);press(B::A);
            for(int j=0;j<5000&&!g.crossing.done();j++){p.step({});p.time+=spec::tick;}
            check(g.crossing.outcome==works::Outcome::Overload&&g.machinery.medals()==15,"Overload leaves medals intact");
            capture("miss");
            g.setup.road.weather=Weather::Snow;
            works::test::stage(g,0,33);
            for(int j=0;j<3900&&g.car.state.body.p.y<161.;j++){
                p.step({});p.time+=spec::tick;
            }
            capture("snow");
            auto& bank=g.car.state.bridges;
            const auto pose=bank.pose(0);auto h0=tilt::decks[0].half;
            double shift=0.;
            for(auto& t:g.run.trails())if(t.plate==0&&t.darkness>.06)
                shift=max(shift,abs(pose.local(t.b).z-h0.z));
            check(shift>.18,"The plate rotated away from earlier contact positions in snow");
            Effects fx;wheelWake(g,fx,g.car.state.body.p);
            int onSteel=0;
            for(auto& v:fx.marks.vertices){
                if(abs(v.n.y)<.001f)continue;
                auto q=pose.local(v.p);
                require(abs(q.x)<=h0.x+.0002&&abs(q.y)<=h0.y+.0002&&
                        q.z>h0.z+.010&&q.z<h0.z+.017,"Buried or floating tracks");
                ++onSteel;
            }
            check(onSteel>200&&fx.particles.vertices.size()>20,
                  "Tire marks follow the moving face while airborne spray stays in the world");
            out<<"\n"<<onSteel<<" track vertices stayed on the rotating face. "
               <<"Leaving them in place would displace a track by up to "<<shift<<" m.\n";
            out<<"\n"<<frames<<" Metal frames at "<<w<<" × "<<h<<". "<<spots<<" included the track camera.\n";
            fs::remove_all(profile);
        }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
}
