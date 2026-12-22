#include "gamepad.hpp"
#include "pilot.hpp"
#include "marker_rigid.hpp"
#include "mesh.hpp"
#include "breakage.hpp"
#include "playground.hpp"
#include "tire_view.hpp"
#include <iostream>
#include <fstream>
#include <chrono>
using namespace pg;
using namespace pg::art;
using B=PadKey;
using K=Key;
using L=Location;
using S=Screen;
namespace v=pg::variation;
namespace {
void require(bool ok,const std::string& msg){if(!ok)throw std::runtime_error(msg);}
}
int main(int argc,char** argv){
    @autoreleasepool{
        try{
            [NSApplication sharedApplication];
            fs::path dir=argc>1?argv[1]:"runs/loose-view";
            fs::create_directories(dir);
            std::ofstream out(dir/"report.md");
            out<<"# Heavy hitter\n\n";
            auto check=[&](bool ok,const char* why){require(ok,why);out<<"- "<<why<<".\n"<<std::flush;};
            int w=argc>2?atoi(argv[2]):1280,h=argc>3?atoi(argv[3]):720;
            Renderer render(MTLCreateSystemDefaultDevice(),"client/road.metal");
            auto profile=dir/("test-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
            fs::create_directories(profile);
            auto ptr=std::make_unique<Pilot>(profile);
            auto& p=*ptr;auto& g=p.game;
            p.asynchronous=false;
            Gamepad pad;PadState input;pad.apply(p,input);
            auto press=[&](B key){input[key]=true;pad.apply(p,input);input[key]=false;pad.apply(p,input);};
            int views=0;
            auto draw=[&](const std::string& name){
                @autoreleasepool{
                    auto hash=g.shown().hash();
                    p.rig.cut=true;p.previous=sample(g.shown());
                    auto f=p.frame(double(w)/h);p.present(render,w,h);
                    auto frame=render.capture(g,f,w,h);
                    if(argc>2)frame.png(dir/(name+".png"));
                    for(auto& hit:p.hits)
                        require(hit.area.x+hit.area.w<=p.width+.1&&hit.area.y+hit.area.h<=p.height+.1,
                                "Out of bounds button in "+name);
                    require(hash==g.shown().hash(),"Drawing changed physics");
                    if(p.paired())require(f.original&&f.original->playHead==g.playHead,"Unsynchronised impact");
                    views++;
                }
            };
            namespace b=pg::builder;
            constexpr int id=b::LaneObjects::first;
            p.tick(1./60.);p.tap(K::Eight);
            check(p.building()&&p.editor.paste(b::preset(16).code()),"The Heavy hitter preset is available from the editor");
            draw("build");
            press(B::A);
            check(p.onLane()&&g.entryKmh==100&&g.car.spec.road.objectWeight()==100,"Stock 21.5 kg ball and 100 km/h approach");
            g.flags=Controls::Raw;
            int first=-1,high=-1,fly=-1,pins=-1;
            double squeeze=0.,height=0.;
            auto& a=g.car.state;auto& m=a.markers;
            const auto& def=b::placed(g.car.spec.road.track).at(id);
            for(int t=1;t<=3160;t++){
                g.tick({0.,0.,double(m.count),0.,true});
                if(first<0&&m.count)first=t;
                if(auto* face=a.driven.face(id);face&&face->depth>squeeze){
                    high=t;squeeze=face->depth;
                }
                if(auto shot=playground::flight(g.car);shot&&shot->centre.z>height){
                    height=shot->centre.z;fly=t;
                }
                if(pins<0&&g.passage.tally.pins()==2)pins=t;
                if(first>0&&t==first+125)draw("rise");
            }
            check(high>=first&&first>0&&squeeze>.19&&pins>fly&&fly>high&&height>4.&&
                  g.passage.tally.pins()==2&&!g.passage.tally.drums(),"The ball clears the drum and topples both pins");
            out<<"- First touch "<<first*spec::tick<<" s. Peak squeeze "<<1000.*squeeze<<" mm. Ball center "
               <<height<<" m above the road at "<<fly*spec::tick<<" s. Both pins down at "<<pins*spec::tick<<" s.\n";
            auto live=g.car.hash();
            p.tap(K::Replay);g.playing=false;
            p.seek(fly);
            check(bool(p.spotView()),"Inset tracks the airborne ball");
            draw("apex");
            p.seek(pins);draw("pins");
            p.seek(high);
            const auto& state=g.shown().state;
            auto* pressure=state.driven.face(id);
            check(pressure&&pressure->depth==squeeze&&g.run.hasSqueeze(),"The loaded face survives a seek");
            Mesh original,loaded;
            Pose pose=state.markers.pose(def,id);
            apronProp(original,def,pose);
            testFixture(loaded,MarkerLoads::object(id),state,g.shown().spec.road);
            require(!loaded.vertices.empty()&&original.vertices.size()==loaded.vertices.size(),"Wrong fixture");
            double moved=0.,error=0.;
            for(size_t i=0;i<original.vertices.size();i++){
                auto& v=loaded.vertices[i];
                auto delta=V(original.vertices[i].p)-V(v.p);
                require(std::isfinite(norm(delta))&&std::isfinite(norm2(v.n)),"Invalid vertex");
                moved=max(moved,norm(delta));error=max(error,abs(norm2(v.n)-1.));
            }
            check(moved>.95*squeeze&&moved<squeeze+.001&&error<.0001,"The rendered skin follows the measured squeeze and retains unit normals");
            p.tap(K::Reveal);
            check(p.screen==S::Lab&&g.lab&&g.lab->clip.object==MarkerLoads::object(id),"Review impact recognizes the compressed ball");
            auto& lab=*g.lab;
            int at=int(std::round((high*spec::tick-lab.clip.frames.front().clock)/spec::tick));
            lab.seek(at);
            check(lab.view.state.driven.face(id)&&p.bench.showTarget(lab),"Target is visible at maximum squeeze");
            draw("lab");p.tap(K::Camera);draw("lab-close");
            p.tap(K::S);
            check(p.bench.sectionView,"Horizontal cut through the loaded ball");
            draw("slice");
            p.tap(K::Camera);
            check(p.bench.cutAxis==1,"Vertical section through the nose");
            draw("section");
            p.tap(K::S);p.tap(K::Back);
            require(p.screen==S::Replay&&g.playHead==high,"Return from lab");
            press(B::L3);auto& ex=p.experiment;
            check(p.screen==S::Repeat&&ex.source.target==id&&ex.request.factor==v::TargetMass&&ex.request.value==200.,
                  "What if suggests doubling target mass");
            draw("mass");press(B::Left);
            check(ex.request.value==195.,"Directional pad adjustment");
            press(B::Right);press(B::A);
            auto job=ex.job;
            require(job&&job->finished.wait_for(std::chrono::seconds(150))==std::future_status::ready,"Mass solve timeout");
            p.tick(0.);
            check(ex.ready()&&ex.kind(ex.tab)==11&&job->result.a.squeezePeak==high&&
                  job->result.b.tally.drums()==1&&!job->result.b.tally.pins(),"The heavy ball hits the drum instead");
            draw("result");
            press(B::A);
            check(p.paired()&&p.plot.open&&p.plot.group==telemetry::Squeeze&&p.plot.groups(g)==telemetry::DeckTorque+1&&
                  p.plot.hasSqueeze(g)&&!p.plot.hasStacks(g)&&g.playHead==high&&
                  !p.plot.wheelSelected(),"Both cars open at peak squeeze with the moving target graph");
            draw("compare");
            auto pair=p.frame(double(w)/h);
            require(gap(pair.camera.target,pose.p)<1.9&&gap(pair.originalCamera.target,pair.camera.target)<.5,
                    "Cameras do not frame the contact");
            p.plot.next(1,g);check(p.plot.group==telemetry::Load,"Graph wraps to wheel loads");
            p.plot.next(-1,g);check(p.plot.group==telemetry::Squeeze,"Backward wrapping skips unused groups");
            p.plot.next(-1,g);check(p.plot.group==telemetry::Strike,"Previous graph is contact force");
            draw("force");
            p.tap(K::Strip);p.seek(fly);draw("flight");
            p.seek(pins);draw("finish");
            p.tap(K::Back);p.tap(K::Back);
            check(p.screen==S::Replay&&g.car.hash()==live&&g.playHead==high,"Original mass, controls and playhead restored");
            p.tap(K::Back);p.tap(K::Reset);
            check(!g.car.state.markers.count&&!g.car.state.driven.count&&!g.run.hasSqueeze()&&
                  g.car.spec.road.objectWeight()==100,"Reset clears compression and both sets of pins");
            out<<"\n"<<views<<" views at "<<w<<" × "<<h<<".\n";
        }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
    return 0;
}
