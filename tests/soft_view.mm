#include "soil_driver.hpp"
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
using S=Screen;
using B=PadKey;
using K=Key;
using E=LaneEditor;
int main(int argc,char** argv){
    @autoreleasepool{
        try{
            [NSApplication sharedApplication];
            fs::path dir=argc>1?argv[1]:"runs/soft-view";fs::create_directories(dir);
            int w=argc>2?atoi(argv[2]):1440,h=argc>3?atoi(argv[3]):810;
            std::ofstream out(dir/"report.md");
            out<<"# Tracks and ground instruments\n\n";
            auto check=[&](bool ok,const char* why){verify(ok,why);out<<"- "<<why<<".\n";out.flush();};
            auto profile=dir/("test-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
            fs::create_directories(profile);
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
            namespace v=pg::variation;
            namespace t=pg::telemetry;
            auto& ex=p.experiment;
            Gamepad pad;PadState state;
            p.gamepad=true;pad.apply(p,state);
            auto key=[&](B k){state[k]=true;pad.apply(p,state);state[k]=false;pad.apply(p,state);};
            p.tick(1./60.);
            auto lane=[&](int id){
                click(Click::KeyAction,int(K::Eight));
                for(int i=0;i<id;i++)p.tap(K::Right);
                verify(p.building()&&p.editor.draft.plan==b::preset(id),"Soft preset");
                capture("editor-"+std::to_string(id));
                key(B::A);
                verify(p.onLane()&&g.car.spec.road.track==b::recipes[id].track,"Launch from Build");
            };
            auto drive=[&](double until){
                int speed=g.entryKmh;
                for(int i=0;i<15500&&g.car.state.body.p.x<until;i++)
                    p.step(soil::demo::controls(g,speed));
                verify(g.car.state.body.p.x>=until&&g.car.healthy(),"Did not clear bed");
            };
            const Camera low{{267,387.1,1.08},{271,390,.15},Z,42};
            const Camera above{{270,389.99,5.},{270,390,0.},X,52};
            auto mesh=[&](){
                double peak=0.;
                size_t n=0;
                for(int i=0;i<b::count;i++){
                    if(!(g.car.state.soil.touched&(1u<<i)))continue;
                    BayMesh m;
                    auto& road=g.car.spec.road;
                    appendBay(m,road.track.bays[i],i,&g.car.state.soil.tiles[i]);
                    for(size_t j=0;j<m.indices.size();j+=3){
                        V a=m.vertices.at(m.indices[j]).p,c=m.vertices.at(m.indices[j+1]).p,d=m.vertices.at(m.indices[j+2]).p;
                        for(auto p:{a,(a+c+d)/3.,(a+c)*.5,(a+d)*.5}){
                            peak=max(peak,abs(p.z-g.car.state.soil.height(road,p)));++n;
                        }
                    }
                }
                out<<"- "<<n<<" samples of the worked triangles. Largest difference from the solved tire height "
                   <<peak*1.e6<<" µm.\n";
                verify(peak<.0000002&&n>=65536,"GPU mesh differs from tire surface");
            };
            auto different=[](const auto& a,const auto& b){
                int n=0;
                for(size_t i=0;i<a.bytes.size();i++)n+=abs(int(a.bytes[i])-int(b.bytes[i]))>12;
                return n;
            };
            capture("start");
            lane(9);
            const auto stableSetup=g.setup;
            p.hideHUD=true;
            auto clean=capture("snow-new",low);
            p.hideHUD=false;
            drive(273.);
            auto first=g.run.size();capture("live");
            drive(291.);
            p.hideHUD=true;
            auto used=capture("snow",low);capture("tracks",above);
            p.hideHUD=false;
            mesh();
            check(g.car.state.soil.touched==3&&g.run.hasRuts()&&different(clean,used)>w*h/50,
                "The ice-white beds acquire two visible tracks as the car passes");
            key(B::Menu);
            key(B::Down);key(B::Down);capture("repeat");
            check(p.screen==S::Pause&&p.rowCount()==12&&p.cursor==2,"Pause adds one retry and keeps fresh restart");
            auto& e=p.editor;
            int sec=e.section;
            pad.apply(p,state);
            state.lookX=.94;pad.apply(p,state);state.lookX=0;pad.apply(p,state);
            check(e.section!=sec&&e.cut[e.section]>0,"Right stick visits the other worked section");
            p.tap(K::S);verify(e.section==sec,"Reverse section");
            state.x=-.89;pad.apply(p,state);state.x=0;pad.apply(p,state);
            check(e.retryCM==5&&p.cursor==2&&g.launchCM==0,"Left stick changes the preview only");
            for(int j=0;j<7;j++)p.tap(K::A);
            capture("shifted");
            check(e.retryCM==40&&g.launchCM==0,"Forty centimetres left on the chart");
            click(Click::Lane,3);
            verify(!e.retryCM,"Restore original line");
            auto bed=std::make_unique<soil::Bed>(g.car.state.soil);
            bed->tires={};
            key(B::A);
            check(p.onLane()&&g.run.initial().soil==*bed&&!g.run.size()&&g.setup==stableSetup,
                  "Retry brings a fresh car to the original launch on the worked surface");
            p.hideHUD=true;
            auto retained=capture("retained",low);
            check(different(retained,clean)>w*h/50,"Restaging does not refill the rendered bed");
            p.hideHUD=false;
            drive(277.);capture("rear");
            drive(293.);
            auto original=g.car.hash();
            p.tap(K::Replay);g.playing=false;p.seek(first);
            key(B::X);
            p.plot.group=t::Load;
            key(B::LB);
            check(p.plot.open&&p.plot.group==t::Rolling&&p.plot.groups(g)==t::DeckTorque+3&&
                  !p.plot.hasDecks(g)&&p.plot.hasRuts(g),"Replay omits the three deck graphs off the steel course");
            key(B::LB);verify(p.plot.group==t::Packing,"Packing graph");
            key(B::LB);verify(p.plot.group==t::Rut,"Depth graph");
            capture("ruts");
            p.tap(K::Reset);p.plot.distance=.38;
            capture("close");
            key(B::LB);verify(p.plot.group==t::Strike,"Deck groups skipped");
            key(B::X);
            key(B::L3);
            verify(p.screen==S::Repeat&&ex.source.soft&&ex.source.worked&&ex.request.factor==v::LaneShape&&
                    ex.request.value==v::freshGround,"Fresh ground suggestion");
            p.tap(K::Left);p.tap(K::Left);
            check(ex.request.value==v::freshGround,"Worked bed suggests a fresh run and prevents incompatible changes");
            p.asynchronous=true;
            capture("suggestion");
            key(B::A);
            auto job=ex.job;
            verify(job&&job->finished.wait_for(std::chrono::seconds(120))==std::future_status::ready,"Paired solve timeout");
            p.tick(0.);
            check(ex.ready()&&job->result.original==original&&job->result.modified!=original&&
                  job->result.focus.group==t::Rut&&ex.kind(ex.tab)==8,"Ground measurements open on the largest rut difference");
            capture("ground");
            key(B::A);
            verify(p.paired()&&p.plot.open&&p.plot.group==t::Rut,"Paired comparison");
            g.playing=false;p.seek(first);capture("paired");
            key(B::X);
            verify(!p.plot.open,"Paired road pictures");
            auto pairA=capture("pair-a");
            auto& orig=job->original->shown();
            check(orig.state.soil!=g.shown().state.soil&&orig.spec.road.track==g.shown().spec.road.track,
                  "The two views use different ground states with the same layout");
            p.seek(10);capture("pair-start");
            p.seek(first);auto pairB=capture("pair-b");
            // Frame-dependent dust and road wake may still differ at a boundary.
            check(different(pairA,pairB)<w*h/40,"Scrubbing back to the same comparison restores both surfaces");
            p.tap(K::Back);p.tap(K::Back);
            verify(g.car.hash()==original&&g.playHead==first,"Original state preserved");
            p.tap(K::Back);
            key(B::Y);
            p.hideHUD=true;
            auto cleanAgain=capture("refilled",low);
            check(!g.car.state.soil.touched&&different(clean,cleanAgain)<w*h/200,"Normal restart restores both physics and image");
            p.hideHUD=false;
            for(int id:{10,11}){
                p.tap(K::Build);p.tap(K::Right);
                verify(p.editor.draft.plan==b::preset(id),"Next layout");
                capture("editor-"+std::to_string(id));
                p.tap(K::Accept);
                drive(309.);
                capture(id==10?"mud-drive":"split-drive");
                p.hideHUD=true;
                capture(id==10?"mud":"split",Camera{{298,387.4,.84},{303,390,.05},Z,42});
                p.hideHUD=false;
                mesh();
            }
            check(g.setup==stableSetup&&g.car.state.soil.touched==7,"Mud and the split course keep the driver's car settings");
            *bed=g.car.state.soil;bed->tires={};
            p.tap(K::Back);capture("profile");
            click(Click::Lane,112);capture("right");
            check(p.editor.retryCM==-40&&p.cursor==2,"A chart click previews 40 cm right");
            p.tap(K::Accept);
            check(p.onLane()&&g.car.state.soil==*bed,"Offset entry retains the full worked surface");
            // The datum is behind the sprung center of mass. Move back
            // along the tilted body normal by the selected suspension lift.
            auto datum=g.car.frame().p-g.car.state.body.r.c*g.car.spec.load.kit.lift();
            check(g.launchCM==-40&&abs(datum.y-b::center+.40)<1.e-6,
                  "Rear axle starts 40 cm right of the center line");
            p.tap(K::Back);p.tap(K::A);p.tap(K::Back);
            check(g.launchCM==-40&&p.onLane(),"Cancelling the next preview leaves this start alone");
            out<<"\n"<<frames<<" Metal views. No capture changed a state hash.\n";
            fs::remove_all(profile);
            std::cout<<"Ground controls passed\n";
        }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
    return 0;
}
