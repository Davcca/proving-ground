#include "lane_driver.hpp"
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
            fs::path dir=argc>1?argv[1]:"runs/cover-view";fs::create_directories(dir);
            int w=argc>2?atoi(argv[2]):1440,h=argc>3?atoi(argv[3]):810;
            std::ofstream out(dir/"report.md");
            out<<"# Layer controls and ruts on a crest\n\n";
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
            Gamepad pad;PadState state;
            p.gamepad=true;pad.apply(p,state);
            auto key=[&](B k){state[k]=true;pad.apply(p,state);state[k]=false;pad.apply(p,state);};
            p.tick(1./60.);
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
            auto& e=p.editor;
            const auto stableSetup=g.setup;
            const auto parked=g.car.hash();
            key(B::Left);
            check(p.building()&&e.row==E::Course&&p.padHints(),"Open Build");
            for(int i=27;i<b::choices;i++)key(B::Left);
            for(int i=26;i>=23;i--){
                key(B::Left);auto layout=b::preset(i);
                verify(e.draft.plan==layout&&layout.code().starts_with("PG3-"),"Layout or code");
                capture("preset-"+std::to_string(i));
            }
            check(e.draft.plan==b::preset(23),"Visit the four loose-ground layouts from the end of the carousel");
            key(B::Right);key(B::Right);key(B::Right);
            for(int i=0;i<E::Cover;i++)key(B::Down);
            auto first=e.bay();
            check(e.row==E::Cover&&first.cover==4,"D-pad reaches Loose depth");
            capture("powder");
            int mask=0;
            for(int i=0;i<13;i++){
                key(B::Right);auto& q=e.bay();
                verify(q.valid(),"Invalid depth");
                mask|=1<<q.cover;
                if(q.cover==14){
                    capture("firm");
                    verify(e.label(E::Cover)=="Firm 180 mm","Matched control label");
                }
            }
            check(e.bay()==first&&mask==0x7e7f,"Cycle Off, six loose and six firm depths without changing the core");
            click(Click::Lane,E::Cover*3);
            verify(e.bay().cover==3,"Mouse changes depth");
            capture("depth");
            check(render.stats().laneRebuilds==1,"Changing depth rebuilds one bay");
            key(B::X);
            check(e.draft.index==1&&e.bay().cover==3,"Copy depth to another section");
            p.tap(K::UndoLane);p.tap(K::UndoLane);verify(e.draft.plan==b::preset(26),"Undo layer and copy");
            p.tap(K::RedoLane);verify(e.bay().cover==3,"Redo layer");
            p.tap(K::UndoLane);
            verify(e.paste(b::preset(24).code()),"Paste valid layout");
            capture("split");
            auto side=e.bay();key(B::Y);
            auto mirror=e.bay();
            capture("mirror");
            check(mirror.left==side.right&&mirror.right==side.left&&mirror.level==-side.level&&mirror.cover==side.cover&&
                  render.stats().laneRebuilds==1,"Mirror a split with its cover");
            click(Click::Lane,E::Right*3+2);
            for(int j=0;j<int(Surface::Count)&&e.bay().acceptsCover();j++)p.tap(K::Right);
            capture("unavailable");
            check(!e.bay().acceptsCover()&&!e.bay().cover,"Remove the layer when both sides become hard");
            click(Click::Lane,E::Cover*3+2);
            capture("hard");
            verify(!e.bay().cover,"Blocked unsupported layer");
            verify(e.paste(b::preset(26).code()),"Restore Powder pass");
            check(g.car.hash()==parked&&stableSetup==g.setup,"Editing leaves the parked car and settings unchanged");
            key(B::A);
            verify(p.onLane()&&g.car.spec.road.track==b::preset(26).track,"Launch from PG3");
            auto run=[&](double metres){
                for(int i=0;i<8000&&g.car.frame().p.x<b::begin+metres;++i)p.step(b::demo::controls(g,26));
                verify(g.car.frame().p.x>=b::begin+metres&&g.car.healthy(),"Did not clear crest");
            };
            const Camera low{{267,387.8,1.63},{272,390,.92},Z,42};
            p.hideHUD=true;auto clean=capture("snow-new",low);
            p.hideHUD=false;run(5.);
            capture("approach");run(9.8);
            capture("crest");
            p.hideHUD=true;capture("side",Camera{{272,381.7,1.92},{275,390,1.45},Z,46});
            run(28.);
            auto worked=capture("snow",low);
            mesh();
            check(g.run.hasRuts()&&g.car.state.soil.touched==3&&different(clean,worked)>w*h/50,
                  "The car cut tracks over a crest and onto the runout");
            auto bed=std::make_unique<soil::Bed>(g.car.state.soil);bed->tires={};
            p.hideHUD=false;key(B::Menu);key(B::Down);key(B::Down);
            capture("retry");
            click(Click::Lane,10);
            capture("crest-map");
            click(Click::Lane,200+52);
            capture("slice");
            check(e.cut[0]==52&&e.section==0,"Click a precise 125 mm slice of the first crest");
            p.tap(K::FrameNext);verify(e.cut[0]==53,"Move slice by keyboard");
            p.scroll(-1.);verify(e.cut[0]==52,"Move slice by wheel");
            state.lookY=.85;pad.apply(p,state);
            check(e.cut[0]==53&&g.car.state.soil.tiles==bed->tiles,"Right stick scans the saved bed");
            p.time+=.41;pad.apply(p,state);verify(e.cut[0]==54,"Held scan");
            state.lookY=0.;pad.apply(p,state);
            click(Click::Lane,5);
            check(e.cut[0]==e.deepest[0]&&e.retryCM==0,"Return to deepest cut without moving the starting line");
            click(Click::Lane,201);p.tap(K::FrameBack);verify(e.cut[0]==1,"Left clamp");
            click(Click::Lane,327);p.tap(K::FrameNext);verify(e.cut[0]==127,"Right clamp");
            key(B::A);p.hideHUD=true;
            auto retry=capture("retained",low);
            check(p.onLane()&&g.car.state.soil==*bed&&different(clean,retry)>w*h/50,
                  "Launch a fresh car with the tracks on the crest intact");
            p.hideHUD=false;run(6.);capture("second");
            auto slope=b::preset(24);
            b::demo::stage(g,slope);
            for(int i=0;i<6800&&g.car.frame().p.x<b::begin+27.;++i)p.step(b::demo::controls(g,24));
            verify(g.car.frame().p.x>=b::begin+27.&&g.car.healthy(),"Did not clear layered bank");
            key(B::Menu);key(B::Down);key(B::Down);capture("gravel");
            click(Click::Lane,10);click(Click::Lane,264);capture("slope");
            auto& firstTray=g.car.state.soil.tiles[0];
            verify(firstTray.depth(8.,-.8)==0.&&firstTray.depth(8.,.8)>.003,"Split shoulder depth");
            mesh();
            check(g.setup==stableSetup,"No car settings changed");
            out<<"\n"<<frames<<" offscreen views at "<<w<<" × "<<h<<". PASS\n";
            if(!out)throw std::runtime_error("Report write");
        }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
    }
}
