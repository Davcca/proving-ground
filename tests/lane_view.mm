#include "recipes.hpp"
#include "playground.hpp"
#include "object_driver.hpp"
#include "tire_view.hpp"
#include "pilot.hpp"
#include "gamepad.hpp"
#include "custom.hpp"
#include <iostream>
#include <fstream>
#include <chrono>
using namespace pg;
using namespace pg::art;
namespace b=pg::builder;
void verify(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
namespace {
void objectMesh(std::ostream& out){
    constexpr int n=int(b::Props::Count);
    double maxHeight=0.;int count=0;
    for(int j=1;j<n;j++){
        auto p=b::preset(8);p.track.setProps(0,b::Props(j));
        auto& lay=b::placed(p.track);
        lay.each([&](int k){
            auto& m=lay.at(k);
            if(!m.movableTest())return;
            Mesh draw;apronProp(draw,m,{});
            double high=0.;
            for(auto& v:draw.vertices)high=max(high,double(v.p.z));
            maxHeight=max(maxHeight,abs(high-m.height()));
            count++;
        });
    }
    out<<count<<" moving balls, drums and pins. Largest difference between rendered and collision height "
       <<maxHeight*1000.<<" mm.\n\n";
    verify(maxHeight<.008,"Drawn object and physical object differ");
}
void meshCheck(std::ostream& out){
    double high=0.,driven=0.,rms=0.;
    size_t probes=0,tris=0;
    for(int id=1;id<b::shapes;++id){
        double full=0.,middle=0.;
        size_t before=tris;
        for(int level=-10;level<=10;level++){
            b::Bay m{b::Shape(id),int8_t(level),0,0};
            if(!m.valid())continue;
            BayMesh mesh;
            appendBay(mesh,m,5);
            if(m.shape==b::Shape::Kick||m.shape==b::Shape::Rollers){
                verify(mesh.vertices.empty()&&mesh.indices.empty()&&m.peak()==0.&&m.rise(14.5,0.)==0.,
                       "A flush plate must use the existing pavement without raising the driving surface");
                continue;
            }
            verify(!mesh.indices.empty()&&mesh.indices.size()%3==0,"Missing triangles");
            auto check=[&](V world){
                auto u=world.x-b::begin-5*b::length;
                auto v=world.y-b::center;
                const double gap=abs(world.z-m.rise(u,v));
                full=max(full,gap);
                if(abs(v)<2.05)middle=max(middle,gap);
                rms+=sq(gap);++probes;
            };
            auto vertex=[&](unsigned i){return V(mesh.vertices.at(mesh.indices[i]).p);};
            for(size_t j=0;j<mesh.indices.size();j+=3){
                V a=vertex(j),c=vertex(j+1),d=vertex(j+2);
                check((a+c+d)/3.);
                check((a+c)*.5);
                check((d+c)*.5);
                check((d+a)*.5);
                ++tris;
            }
        }
        if(b::Shape(id)==b::Shape::Kick){
            out<<"- Kick plate stays flush at all 20 travel settings. The moving surface uses the road shader.\n";
            continue;
        }
        out<<"- "<<b::names[id]<<" at 10 heights including mirrored versions where available, "<<tris-before
            <<" triangles. Largest deviation within 2.05 m of centre "<<1000*middle
            <<" mm, full width "<<1000*full<<" mm.\n";
        high=max(high,full);driven=max(driven,middle);
    }
    out<<"\n"<<tris<<" triangles, "<<probes<<" sampled positions. RMS discrepancy "
       <<1000.*sqrt(rms/probes)<<" mm.\n\n"<<std::flush;
    verify(high<.002&&driven<.002,"Mesh differs from ground profile");
}
}
using S=Screen;
using B=PadKey;
using K=Key;
using E=LaneEditor;
int main(int argc,char** argv){
    @autoreleasepool{
        try{
            [NSApplication sharedApplication];
            fs::path dir=argc>1?argv[1]:"runs/lanes";fs::create_directories(dir);
            int w=argc>2?atoi(argv[2]):1440,h=argc>3?atoi(argv[3]):810;
            std::ofstream out(dir/"report.md");
            out<<"# Custom lane views\n\n";
            auto check=[&](bool ok,const char* why){verify(ok,why);out<<"- "<<why<<".\n";out.flush();};
            auto profile=dir/("test-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
            fs::create_directories(profile);meshCheck(out);objectMesh(out);if(w<=0)return 0;
            Renderer render(MTLCreateSystemDefaultDevice(),"client/road.metal");
            auto ptr=std::make_unique<Pilot>(profile);
            auto& p=*ptr;auto& g=p.game;
            int frames=0;
            auto capture=[&](std::string name,std::optional<Camera> point={}){
                @autoreleasepool{
                    auto hash=g.shown().hash();
                    p.previous=sample(g.shown());p.rig.cut=true;
                    auto f=p.frame(double(w)/h);if(point)f.camera=*point;
                    p.present(render,w,h);
                    auto pixels=render.capture(g,f,w,h);
                    if(!name.empty())pixels.png(dir/(name+".png"));
                    verify(hash==g.shown().hash(),"Drawing changed physics");
                    for(auto& hit:p.hits)
                        verify(hit.area.x>=-.1&&hit.area.y>=-.1&&hit.area.x+hit.area.w<=p.width+.1&&hit.area.y+hit.area.h<=p.height+.1,
                            "Mouse target outside view");
                    ++frames;
                    return pixels;
                }
            };
            auto click=[&](Click what,int index){
                for(auto& hit:p.hits)if(hit.kind==what&&hit.index==index){
                    auto r=hit.area;p.mouse(r.x+r.w*.5,r.y+r.h*.5,1);return;
                }
                throw std::runtime_error("Missing mouse target "+std::to_string(int(what))+" id "+std::to_string(index));
            };
            p.tick(1./60.);capture("title");
            const auto stable=g.car.hash();const auto origFlags=g.flags;
            const auto saved=g.setup;
            auto& e=p.editor;
            click(Click::KeyAction,int(K::Eight));
            check(p.building()&&e.draft.plan==b::preset(0)&&!e.recent.n,"Title button opens Mixed bag");
            capture("editor");
            click(Click::Lane,E::Course*3+2);
            check(e.draft.plan==b::preset(1),"Mouse picks the next layout");
            capture("split");
            p.tap(K::Right);capture("crawl");
            p.tap(K::Inspect);p.tap(K::D);capture("approach");
            p.tap(K::Inspect);capture("overhead");
            p.tap(K::Inspect);
            click(Click::Lane,42);
            check(e.draft.index==2,"Select a section in the profile");
            click(Click::Lane,E::Left*3+2);
            capture("material");
            check(!render.stats().laneRebuilds,"Surface paint needs no new geometry");
            p.scroll(1);
            check(e.bay()==b::recipes[2].track.bays[2],"Click and scroll cancel a material change");
            click(Click::Lane,E::Height*3+2);capture("single");
            check(render.stats().laneRebuilds==1,"Changing height updates a single section");
            p.tap(K::One);p.tap(K::Two);p.tap(K::W);p.tap(K::D);p.tap(K::Reset);
            p.tap(K::Back);
            check(p.screen==S::Home&&!e.preview&&g.car.hash()==stable&&g.setup==saved&&g.flags==origFlags&&
                  !fs::exists(profile/"lanes-v1.txt"),"Cancel leaves car, settings and recent courses unchanged");
            p.gamepad=true;
            Gamepad pad;PadState input;pad.apply(p,input);
            auto pulse=[&]{pad.apply(p,input);input={};pad.apply(p,input);};
            auto press=[&](B key){input[key]=true;pulse();};
            press(B::Left);
            check(p.building()&&p.padHints(),"D-pad left opens Build from the title");
            press(B::LB);check(p.worksMenu(),"LB to The Works");
            press(B::RB);check(p.building(),"RB back to Build");
            press(B::Right);press(B::Right);
            input.x=1.;pulse();press(B::Y);
            auto savedSection=e.bay();
            check(e.draft.index==1&&savedSection.level<0,"Stick selects a section and Y mirrors the relief");
            press(B::X);
            check(e.draft.index==2&&e.bay()==savedSection,"X copies to next");
            input.lookX=-.95;pulse();
            check(e.draft.index==1&&e.draft.plan.track.bays[2]!=savedSection,"Undo via right stick");
            input.lookX=.95;pulse();
            check(e.draft.index==2&&e.bay()==savedSection,"Redo via right stick");
            input.lookY=.95;pulse();
            check(e.view==1,"Change the preview angle");
            input.power=.96;pulse();
            check(e.draft.plan.kmh==11,"Right trigger adds one km/h");
            for(int i=1;i<=E::Sky;i++){press(B::Down);press(B::Right);}
            check(e.draft.plan.kmh==16&&e.draft.plan.cm==-5&&e.draft.plan.sky==Weather::Rain,"Edit launch, line, suspension and weather");
            capture("edited");
            auto q=e.draft;
            verify(!e.paste("Not a code")&&e.draft==q,"Bad code modified draft");
            verify(e.paste(b::preset(6).code())&&e.draft.plan==b::preset(6),"Load course code");
            p.tap(K::UndoLane);verify(e.draft==q,"Undo import");
            p.tap(K::RedoLane);verify(e.draft.plan==b::preset(6),"Redo import");
            press(B::B);p.gamepad=p.padGuide=false;
            p.tap(K::Build);p.tap(K::Right);p.tap(K::Right);p.tap(K::Right);p.tap(K::D);
            check(e.draft.plan==b::preset(3),"Keyboard opens the twin jump layout");
            capture("jump-editor");
            click(Click::Launch,0);
            check(p.onLane()&&g.car.spec.road.track==b::recipes[3].track&&g.entryKmh==80&&
                  g.car.spec.load.kit.type==Package::Raised&&g.setup==saved,"Drive with temporary suspension");
            auto header=g.car.hash();
            p.tap(K::Map);
            check(e.recent.n==1&&e.draft.plan==b::preset(3),"Recover active course and disk history");
            p.tap(K::Left);p.tap(K::Back);
            verify(g.car.hash()==header&&g.setup==saved,"Cancel from driving");
            int flight=0;
            for(int t=0;t<4500;++t){
                p.step({.analog=true});p.driveTime+=spec::tick;
                if(!flight&&g.passage.total.air>=30){flight=g.run.size();capture("flight");}
            }
            capture("result");
            check(flight&&g.passage.state==b::Pass::Completed&&g.passage.total.air>100,"Run clears both jumps and reports airborne time");
            p.tap(K::Map);p.tap(K::D);capture("last");
            p.tap(K::Back);p.tap(K::Replay);g.playing=false;p.seek(flight);
            auto replayHash=g.car.hash();p.tap(K::W);
            auto& ex=p.experiment;
            check(p.screen==S::Repeat&&ex.request.factor==variation::LaneShape&&ex.request.value==1,
                  "What if suggests flattening the lane");
            capture("what-if");
            p.tap(K::Right);
            check(ex.request.value==7,"Skip unchanged surfaces, symmetric mirrors and flat sections");
            p.tap(K::Accept);
            auto job=ex.job;
            verify(job&&job->finished.wait_for(std::chrono::seconds(120))==std::future_status::ready,"Paired solve timeout");
            p.tick(0.);
            check(ex.ready()&&job->result.original==replayHash&&job->result.modified!=replayHash&&ex.tab==2,
                  "Re-run with section two flat");
            capture("difference");p.tap(K::Accept);
            check(p.paired()&&p.plot.open&&job->original->shown().spec.road.track.bays[1].level==2&&
                g.shown().spec.road.track.bays[1].level==0,"Two layouts in the same frame");
            p.seek(flight);
            capture("paired");
            p.tap(K::Strip);p.tap(K::Overlay);
            capture("paired-road");
            p.tap(K::Overlay);p.tap(K::Back);p.tap(K::Back);
            check(g.car.hash()==replayHash&&g.playHead==flight&&g.setup==saved,"Original course restored");
            p.tap(K::Back);p.tap(K::Reset);
            check(g.car.hash()==header&&p.onLane()&&!g.passage.total.ticks,"Exact retry at 80 km/h");
            p.tap(K::Map);
            check(e.paste(q.plan.code()),"Restore the edited lane from the code");
            p.tap(K::Accept);
            check(g.setup==saved&&g.car.spec.road.weather==Weather::Rain&&g.launchCM==-5&&g.entryKmh==16&&
                g.car.spec.road.track==q.plan.track,"Imported launch settings enter the solver");
            p.tap(K::Map);p.tap(K::Right);p.tap(K::Left);
            capture("recent");
            p.tap(K::PaintPlus);capture("full");
            click(Click::Place,buildFirst);
            check(p.building(),"Full site links to the Build lane");
            p.tap(K::Back);
            p.hideHUD=true;
            const Camera overview{{249,365,23},{309,390,.54},Z,39};
            const Camera first{{251,380,7.6},{276,390,.21},Z,39};
            auto launch=[&](int i,b::Track track){
                g.restart(Mode::Free,Location::Custom,true,b::recipes[i].speed,97,0,Suspension{Package::Raised,0},0,track);
                p.driveStart();
            };
            launch(0,{});
            auto before=capture("original",first);
            int changed=0;
            for(int i=0;i<int(b::recipes.size());++i){
                auto& plan=b::recipes[i];
                launch(i,plan.track);
                capture("view-"+std::to_string(i),overview);
                auto image=capture("first-"+std::to_string(i),first);
                size_t d=0;
                for(size_t j=0;j<image.bytes.size();++j)
                    if(abs(int(image.bytes[j])-int(before.bytes[j]))>12)++d;
                if(d>2000)++changed;
            }
            check(changed==int(b::recipes.size()),"All recipes update the pavement in the same camera view");
            auto& course=b::recipes[3];
            launch(3,course.track);
            capture("launch");
            for(int i=0;i<2200;++i){
                p.step(Driver{.analog=true});
                if(i==460||i==1370||i==1620)capture("driver-"+std::to_string(i));
                if(i==1290||i==1480){
                    V c=g.car.state.body.p;
                    capture("side-"+std::to_string(i),Camera{c+V{4.,-9.,2.7},c,Z,35});
                }
            }
            check(g.car.healthy(),"The jump is drivable with the main game camera");
            p.hideHUD=false;capture("hud");
            p.tap(K::Map);
            check(p.building()&&e.paste(b::preset(12).code()),"Paste the slalom");
            capture("gates");
            click(Click::Lane,E::Objects*3+1);
            p.tap(K::D);capture("left-gate");
            check(e.row==E::Objects&&e.draft.plan.track.props(1)==b::Props::Left,"Edit the gate at the second seam");
            p.tap(K::Reset);p.tap(K::Space);capture("right-gates");
            check(e.draft.index==2&&e.draft.plan.track.props(1)==b::Props::Right&&e.draft.plan.track.props(2)==b::Props::Right,
                  "Mirror and copy move a gate with its section");
            p.tap(K::UndoLane);p.tap(K::UndoLane);
            check(e.draft.plan==b::preset(12),"Undo restores both placements");
            verify(e.paste(b::preset(14).code()),"Paste the shot");
            capture("ball");
            p.tap(K::D);capture("pins");p.tap(K::A);
            p.tap(K::Accept);
            check(p.onLane()&&e.recent.plans[0]==b::preset(14)&&!p.spotView(),"Launch and save a furnished lane");
            int firstHit=-1,framesSeen=0,firstTip=-1;
            double margin=1.;
            for(int t=0;t<5481;t++){
                p.step(b::demo::gates(g,14));p.driveTime+=spec::tick;
                if(t==875)capture("shot-approach");
                auto& m=g.car.state.markers;
                if(!m.count)continue;
                if(firstHit<0)firstHit=t+1;
                if(firstTip<0&&g.passage.tally.pins())firstTip=t+1;
                auto& lay=b::placed(g.car.spec.road.track);
                int k=b::LaneObjects::id(0);
                auto& obj=lay.at(k);auto q=m.pose(obj,k);
                V ball=q.p+q.r.c*obj.balance();
                if(firstTip<0||t<firstTip+200){
                    auto view=p.spotView();
                    verify(bool(view),"Lost follow camera before pins");
                    auto pt=tires::Projection(view->camera,1648,900).pixel(ball);
                    verify(pt.has_value(),"Camera points away from ball");
                    margin=std::min({margin,pt->x/1648.,pt->y/900.,1.-pt->x/1648.,1.-pt->y/900.});
                    ++framesSeen;
                }
                if(t+1==firstHit+9)capture("follow");
                if(t+1==firstTip+62)capture("knock");
                if(t+1==firstTip+673)capture("rolling");
            }
            capture("finish");
            check(firstHit>0&&firstTip>firstHit&&margin>.16&&g.passage.tally.pins()==3&&
                  g.car.state.markers.strikes==1,"One bumper strike sends the ball through all three pins");
            out<<"- Ball followed through "<<framesSeen<<" positions. Minimum centre to frame edge "<<100*margin<<"%.\n";
            auto finalHash=g.car.hash();
            p.tap(K::Replay);g.playing=false;p.seek(firstTip+35);
            check(p.screen==S::Replay&&p.spotView().has_value(),"Seeking a saved drive recovers the flying ball");
            capture("pin-replay");
            p.tap(K::W);
            check(p.screen==S::Repeat&&ex.request.factor==variation::LaneShape&&ex.request.value==variation::noBalls,
                  "What if suggests removing only the ball");
            capture("no-balls");
            p.tap(K::Accept);
            auto shotJob=ex.job;
            verify(shotJob&&shotJob->finished.wait_for(std::chrono::seconds(120))==std::future_status::ready,"Ball solve timeout");
            p.tick(0.);
            check(ex.ready()&&ex.kind(ex.tab)==9&&shotJob->result.a.tally.pins()==3&&!shotJob->result.b.tally.pins(),
                  "Objects page distinguishes the shot from the empty approach");
            capture("compared");p.tap(K::Accept);
            check(!p.plot.open&&g.playHead==firstTip&&g.playback==.25,"Compare opens on the first pin in slow motion");
            auto pair=p.frame(double(w)/h);auto shot=playground::flight(shotJob->original->shown());
            check(shot&&norm(pair.camera.target-shot->centre)<.00001&&norm(pair.originalCamera.target-shot->centre)<.00001,
                  "Both cameras follow the shot, including on the side without a ball");
            p.seek(firstTip+35);
            check(p.paired()&&!p.spotView()&&g.shown().state.markers.count==0,"Split view draws independent layouts");
            capture("shot-split");p.tap(K::Strip);
            check(p.plot.open&&norm(p.frame(double(w)/h).camera.target-g.shown().frame().p)<4.,
                  "Reopening the graphs frames the vehicle");
            capture("shot-traces");
            p.tap(K::Back);p.tap(K::Back);
            check(g.car.hash()==finalHash&&g.playHead==firstTip+35,"Original state and time after comparing");
            p.tap(K::Back);p.tap(K::Reset);
            check(g.car.state.markers.count==0&&g.passage.tally==b::Tally{},"Restage clears counts and restores objects");
            out<<"\n"<<frames<<" views, "<<w<<" × "<<h<<".\n";
            std::cout<<"Lane cameras passed\n";
        }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
    }
    return 0;
}
