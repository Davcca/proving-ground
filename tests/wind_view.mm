#include "blowers.hpp"
#include "playground.hpp"
#include "lane_driver.hpp"
#include "pilot.hpp"
#include "gamepad.hpp"
#include "draw.hpp"
#include <iomanip>
#include <iostream>
#include <fstream>
#include <chrono>
using namespace pg;
using namespace pg::art;
namespace b=pg::builder;
using K=Key;
using B=PadKey;
void verify(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
int main(int argc,char** argv){
    @autoreleasepool{
        try{
            [NSApplication sharedApplication];
            fs::path dir=argc>1?argv[1]:"runs/wind-view";fs::create_directories(dir);
            int w=argc>2?atoi(argv[2]):1440,h=argc>3?atoi(argv[3]):810;
            std::ofstream out(dir/"report.md");
            out<<"# Crosswind on screen\n\n";
            auto check=[&](bool ok,const char* why){verify(ok,why);out<<"- "<<why<<".\n"<<std::flush;};
            auto profile=dir/("test-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
            fs::create_directories(profile);
            Renderer render(MTLCreateSystemDefaultDevice(),"client/road.metal");
            auto ptr=std::make_unique<Pilot>(profile);
            auto& p=*ptr;auto& g=p.game;
            auto capture=[&](std::string name,std::optional<Camera> point={},bool hide=false){
                @autoreleasepool{
                    auto hash=g.shown().hash();
                    p.previous=sample(g.shown());p.rig.cut=true;
                    auto f=p.frame(double(w)/h);if(point)f.camera=*point;
                    if(hide)f.hideCar=true;
                    p.present(render,w,h);
                    auto pixels=render.capture(g,f,w,h);
                    if(!name.empty())pixels.png(dir/(name+".png"));
                    verify(hash==g.shown().hash(),"Drawing changed physics");
                    for(auto& hit:p.hits)
                        verify(hit.area.x>=-.1&&hit.area.y>=-.1&&hit.area.x+hit.area.w<=p.width+.1&&hit.area.y+hit.area.h<=p.height+.1,
                            "Mouse target outside view");
                    return pixels;
                }
            };
            auto& e=p.editor;
            p.gamepad=true;
            Gamepad pad;PadState input;pad.apply(p,input);
            auto press=[&](B key){input[key]=true;pad.apply(p,input);input={};pad.apply(p,input);};
            press(B::Left);
            for(int i=27;i<b::choices;i++)press(B::Left);
            check(p.building()&&e.draft.plan==b::preset(27),"A controller reaches Crosswind from the garage");
            capture("build");
            press(B::Up);
            check(e.row==LaneEditor::Wind&&e.bay().mps()==36,"Crosswind is one step up from Layout");
            auto left=capture("side");
            p.time+=.013;
            auto moving=capture("spinning");
            check(left.bytes!=moving.bytes,"The rotor turns in the draft");
            press(B::Y);
            check(e.bay().mps()==-36,"Mirror reverses flow");
            capture("mirror");
            press(B::X);
            check(e.draft.index==1&&e.bay().mps()==-36,"Copy includes bank and direction");
            press(B::Left);
            check(e.bay().mps()==-42,"Maximum wind to the right");
            auto copy=e.draft.plan;
            auto code=copy.code();
            check(code.starts_with("PG4")&&code.size()==73&&b::Plan::parse(code)==copy,"PG4 preserves placement");
            for(int i=0;i<15;++i){
                auto design=e.draft.plan;
                press(B::Right);press(B::Left);
                verify(design==e.draft.plan,"Crosswind controls not reversible");
                press(B::Right);
            }
            check(copy==e.draft.plan,"All fifteen wind positions wrap");
            check(e.paste(b::preset(27).code()),"Paste original bank layout");
            p.tap(K::UndoLane);verify(e.draft.plan==copy,"Undo paste");
            p.tap(K::RedoLane);verify(e.draft.plan==b::preset(27),"Redo paste");
            p.tap(K::Inspect);capture("approach");
            p.tap(K::Inspect);capture("overhead");
            press(B::A);
            check(p.onLane()&&e.recent.plans[0]==b::preset(27),"The active lane has the requested fans");
            V target=gust::position(0,1)+Y*.70;
            Camera side{target+V{-5.,12.8,2.38},target,Z,33.};
            Camera close{target+V{2.8,4.6,.68},target-X*1.6,Z,37.};
            capture("bank",side,true);
            auto first=capture("outlet",close,true);
            auto same=capture("",close,true);
            check(first.bytes==same.bytes,"A still frame keeps its blade angles");
            for(int i=0;i<3500&&!g.passage.done();++i){
                p.step(b::demo::controls(g,27));
                if(i==32)check(first.bytes!=capture("turned",close,true).bytes,"The drive turns the blade assembly");
                if(i==140)capture("start");
                if(i==520)capture("front");
                if(i==620)capture("drive");
                if(i==737)capture("tail");
                if(i==1470)capture("opposite");
            }
            capture("finish");
            check(g.passage.done()&&g.run.hasWind()&&g.passage.tally.gates()==8&&g.passage.total.lateral>2000.,
                  "Eight clean gates with live force and offset readings");
            p.tap(K::Replay);g.playing=false;p.seek(595);
            auto& ex=p.experiment;
            auto before=g.car.hash();p.tap(K::W);
            check(p.screen==Screen::Repeat&&ex.request.factor==variation::LaneShape&&ex.request.value==variation::noFans,
                  "Replay offers to remove the fans");
            capture("remove");p.tap(K::Accept);
            auto job=ex.job;
            verify(job&&job->finished.wait_for(std::chrono::seconds(120))==std::future_status::ready,"Paired solve timeout");
            p.tick(0.);
            check(ex.ready()&&job->result.original==before,"A paired solve retains the drive");
            check(ex.tab==ex.windPage()&&ex.kind(ex.tab)==16&&job->result.a.lane==g.passage.total&&
                  job->result.b.lane.lateralImpulse==0.,"Original and edited readings have their own Wind page");
            capture("stats");p.tap(K::Accept);
            check(p.paired()&&p.plot.open&&p.plot.group==telemetry::WindForce&&g.playback==.25&&
                  job->original->run.hasWind()&&!g.run.hasWind(),"The comparison opens on fan force at quarter speed");
            capture("compare");
            check(&p.plot.primary(g)==&job->original->run,"The original stays on the coloured graph with the fans removed");
            p.plot.next(-1,g);capture("flow");
            check(p.plot.group==telemetry::Flow,"The front and rear air speeds precede force");
            p.plot.next(1,g);p.plot.next(1,g);capture("torque");
            check(p.plot.group==telemetry::WindMoment,"The moment trace follows force");
            p.plot.next(1,g);
            check(p.plot.group==telemetry::Load,"Graph cycle wraps after the three wind graphs");
            p.tap(K::Strip);p.tap(K::Overlay);capture("paired");
            p.tap(K::Back);p.tap(K::Back);p.tap(K::Back);
            check(g.car.hash()==before&&p.onLane(),"Closing the test restores the run");
            for(int id:{30,31}){
                p.tap(K::Map);
                verify(p.building()&&e.paste(b::preset(id).code()),"Could not edit another wind lane");
                capture(id==30?"call":"bend");
                press(B::A);
                int tracked=0;
                for(int i=1;i<=3600;++i){
                    p.step(b::demo::controls(g,id));
                    if(i%30==0&&i>=902&&i<1670){
                        auto view=p.spotView();
                        verify(bool(view),"Ball missing from gust camera");
                        // The follow camera must see the moving ball above the
                        // active cabinets, including when it crosses a boundary.
                        auto ball=playground::flight(g.car);
                        verify(bool(ball),"No moving shot");
                        for(int j=0;j<=96;j++){
                            auto at=mix(view->camera.position,ball->centre,j/96.);
                            for(int k=0;k<b::count;++k){
                                int level=g.car.spec.road.track.bays[k].air();
                                if(!level)continue;
                                auto q=blowers::placement(k,level).local(at);
                                verify(abs(q.x)>6.4||abs(q.y)>.71||abs(q.z)>1.6,"Fan bank blocked the ball camera");
                            }
                        }
                        ++tracked;
                    }
                    if(i==1050||i==1670||i==2450||i==3450)
                        capture(std::string(id==30?"one-":"two-")+std::to_string(i));
                }
                check(g.passage.tally.pins()==id-29&&g.car.state.markers.strikes==1&&
                      !g.passage.tally.drums()&&tracked>20,id==30?"One pin through the wind":"Both pins with two gusts");
                auto hash=g.car.hash();
                p.tap(K::Replay);g.playing=false;p.seek(1400);p.tap(K::W);
                check(ex.request.factor==variation::LaneShape&&ex.request.value==variation::noFans,
                      "Wind edits are also the default after hitting a ball");
                if(id==30)p.tap(K::Right);
                verify(ex.request.value==(id==30?variation::swapFans:variation::noFans),"Incorrect wind edit");
                p.tap(K::Accept);auto attempt=ex.job;
                verify(attempt&&attempt->finished.wait_for(std::chrono::seconds(120))==std::future_status::ready,"Missed cue");
                p.tick(0.);
                auto& result=attempt->result;
                check(ex.ready()&&attempt->changeShot()&&ex.kind(ex.tab)==16&&result.a.tally==g.passage.tally&&
                      (id==30?result.b.tally.pins()==1&&(result.b.tally.tipped&0xaaaa)&&!result.b.tally.drums():
                              !result.b.tally.pins()&&result.b.tally.drums()==1),
                      id==30?"Reversing the wind trades left for right":"Removing both banks bounces the ball off the drum");
                check(result.flight.size()==result.points&&result.flightGap>1&&attempt->drumFirst()==(id==31),
                      "A single ball gets an independent trajectory and an opening on its first target");
                out<<"\n"<<b::recipes[id].name<<" maximum ball separation "<<result.flightGap<<" m at "
                   <<result.flightTick*spec::tick<<" s. First contact with a target at "<<attempt->firstKnock()*spec::tick<<" s.\n\n";
                capture(id==30?"reverse-stats":"still-stats");
                p.tap(K::Accept);
                check(p.paired()&&!p.plot.open&&g.playHead==attempt->firstKnock()&&g.playback==.25&&
                      playground::flight(g.shown())&&playground::flight(attempt->original->shown()),
                      "Side by side follows both balls from the first target");
                capture(id==30?"reverse-pins":"still-pins");
                auto opening=p.frame(double(w)/h);
                verify(opening.original&&gap(opening.originalCamera.target,opening.camera.target)<.001,
                       "Wind compares both trajectories in the same frame");
                p.seek(std::min(3600,g.playHead+68));
                capture(id==30?"reverse-hit":"still-hit");
                p.seek(result.flightTick);
                auto centre=[](const Car& c){
                    int k=builder::LaneObjects::id(0);
                    auto d=builder::placed(c.spec.road.track).at(k);
                    auto pose=c.state.markers.pose(d,k);
                    return pose.p+pose.r.c*d.balance();
                };
                verify(abs(gap(centre(g.shown()),centre(attempt->original->shown()))-result.flightGap)<1.e-6,
                       "Maximum ball gap differs from the synchronized replay");
                p.tap(K::Back);p.tap(K::Back);p.tap(K::Back);
                verify(p.onLane()&&hash==g.car.hash(),"Losing the original shot");
            }
            Mesh body,rotor;
            blowers::housing(body);blowers::impeller(rotor);
            auto half=gust::dimensions*.5;
            V reach{};
            int points=0;
            auto scan=[&](const Mesh& mesh,Pose pose){
                for(auto& q:mesh.vertices){
                    V v=pose*V(q.p);
                    verify(abs(v.x)<=half.x+.00001&&abs(v.y)<=half.y+.00001&&abs(v.z)<=half.z+.00001,
                        "Protrusion through the collider");
                    reach={max(reach.x,abs(v.x)),max(reach.y,abs(v.y)),max(reach.z,abs(v.z))};
                    ++points;
                }
            };
            scan(body,{});
            for(int i=0;i<4;i++)for(int k=0;k<37;++k)scan(rotor,blowers::rotor({},i,7,k*.002));
            check(norm(reach-half)<.00001,"The cabinet reaches the physical limits on all axes");
            out<<"\n"<<points<<" vertex checks, including 37 rotor phases on each of the four impellers.\n\nPASS\n";
            return 0;
        }catch(std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
    }
}
