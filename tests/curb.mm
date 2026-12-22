#include "gamepad.hpp"
#include "pilot.hpp"
#include <iomanip>
#include <chrono>
#include <fstream>
#include <iostream>

using namespace pg;
using namespace pg::art;
using S=Screen;
using B=PadKey;
using K=Key;
namespace v=pg::variation;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
}
int main(int argc,char** argv){
    @autoreleasepool{
        [NSApplication sharedApplication];
        try{
            fs::path dir=argc>1?argv[1]:"runs/curb";
            fs::path profile=dir/("test-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));fs::create_directories(profile);
            std::ofstream out(dir/"report.md");
            out<<"# Adjustable left curb\n\n"<<std::fixed<<std::setprecision(3);
            auto check=[&](bool ok,const char* why){require(ok,why);out<<"- "<<why<<".\n";out.flush();};
            int w=argc>2?atoi(argv[2]):1366,h=argc>3?atoi(argv[3]):768;
            std::unique_ptr<Renderer> render;
            if(w>0)render=std::make_unique<Renderer>(MTLCreateSystemDefaultDevice(),"client/road.metal");
            auto ptr=std::make_unique<Pilot>(profile);
            auto& p=*ptr;auto& g=p.game;auto& ex=p.experiment;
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
                }
            };
            auto click=[&](Click what,int index){
                for(auto& hit:p.hits)if(hit.kind==what&&hit.index==index){
                    auto r=hit.area;p.mouse(r.x+r.w*.5,r.y+r.h*.5,1);return;
                }
                throw std::runtime_error("Missing mouse target");
            };
            p.gamepad=true;
            Gamepad pad;PadState state;pad.apply(p,state);
            auto press=[&](B key){
                state[key]=true;pad.apply(p,state);state[key]=false;pad.apply(p,state);
            };

            auto wait=[&](){
                auto job=ex.job;
                require(job&&job->finished.wait_for(std::chrono::seconds(90))==std::future_status::ready,"Experiment timed out");
                p.tick(0.);
                return job;
            };
            auto stick=[&](double v){state.x=v;pad.apply(p,state);state.x=0;pad.apply(p,state);};
            p.tap(K::Map);
            int i=stationIndex(Location::Curb);
            for(int j=0;j<i;j++)press(B::Down);
            check(p.curbStation()&&p.insertMM==97,"The left curb starts at its original height of 97 mm");
            capture("map");
            stick(-1.);require(p.insertMM==95,"Left stick step");
            stick(1.);require(p.insertMM==97,"Return to 97 mm");
            stick(1.);require(p.insertMM==100,"Right stick step");
            for(int j=0;j<20;j++)p.tap(K::D);
            check(p.insertMM==180,"Upper limit");
            capture("high-map");
            if(render){click(Click::KeyAction,int(K::A));require(p.insertMM==175,"Mouse height");}
            for(int j=0;j<42;j++)p.tap(K::A);
            check(!p.insertMM,"Flush lower limit");
            capture("flush-map");
            press(B::Y);
            check(p.flying&&p.insertMM==97,"Suggested speed and stock height restored together");
            for(int j=0;j<11;j++)stick(1.);
            require(p.insertMM==150,"Set 150 mm");
            press(B::A);
            auto first=g.car.hash();
            require(adjustable(g.car.spec.road)&&leftCurb(g.car.spec.road)==.15,"Custom live start");
            for(int j=0;j<221;j++)p.step({});
            p.tap(K::Reset);
            check(g.car.hash()==first&&g.setup==Setup{},"Retry keeps the insert without changing the user setup");
            p.tap(K::Map);p.tap(K::A);p.tap(K::Back);
            require(g.car.hash()==first&&leftCurb(g.car.spec.road)==.15,"Cancelled change");
            p.tap(K::Map);require(p.insertMM==150,"Retain selection");
            press(B::Y);press(B::A);
            auto start=g.car.hash();
            for(int j=0;j<4900;j++){
                p.step({});
                if(j==2313)capture("approach");
                if(j==2789)capture("link");
            }
            require(g.car.state.wheels[0].damage.tie<-.0005&&g.car.hash()!=start,"Left front struck");
            auto end=g.car.hash();p.tap(K::Replay);p.seek(2332);p.tap(K::W);
            check(ex.request.factor==v::Curb&&ex.source.curb&&ex.request.value==0.,"Curb comparison suggested after a pass");
            capture("compare");
            press(B::Right);require(ex.request.value==5.,"Height adjustment");
            for(int j=0;j<19;j++)press(B::Right);
            require(ex.request.value==97.,"Stock control in the replay selector");
            press(B::Right);require(ex.request.value==100.,"Next height above stock");
            press(B::Left);press(B::Left);require(ex.request.value==95.,"Step down through stock");
            press(B::Y);press(B::A);auto done=wait();
            check(ex.ready()&&ex.tab==5&&done->result.a.tie[0]<-.5&&done->result.b.tie[0]==0.,"Both cars finish with measured link length and toe");
            capture("result");press(B::A);
            auto last=std::make_unique<Car>();
            require(g.match.drive!=nullptr,"Missing comparison reference");
            g.match.drive->seek(*last,g.match.drive->size());
            check(p.plot.open&&p.plot.group==telemetry::Toe&&p.plot.solo==0&&p.plot.zoom==2&&
                leftCurb(g.shown().spec.road)==0.&&last->hash()==end,"White trace represents the original curb in a flush-lane replay");
            capture("graph");
            require(p.paired()&&leftCurb(ex.job->original->shown().spec.road)==curbStock,"Both inserts in the paired view");
            p.scroll(40);capture("wheel-detail");p.scroll(-40);
            press(B::B);press(B::B);
            require(g.car.hash()==end&&g.playHead==2332&&leftCurb(g.car.spec.road)==curbStock,"Return to recording");
            p.tap(K::Back);
            g.startTrial(int(series::Event::Needle));
            check(g.car.spec.road.layout==Fixture::Site,"Scored starts never use a custom obstacle");

            out<<"\nThe reference driver coasts from the Left curb station with the standard passenger load. Each variation uses 3,800 identical input samples starting at 60 km/h. Static toe uses nominal ride height and a centered rack. Positive means toe-in. The final offset is measured from the initial heading at the rear axle. The peak tire load is for one wheel.\n\n"
                 "| Height mm | Link change mm | Static toe ° | Load kN | End offset m | Shell kN |\n"
                 "|--:|--:|--:|--:|--:|--:|\n";
            auto base=std::make_unique<Game>();
            auto output=std::make_unique<Recording>(),reload=std::make_unique<Recording>();
            auto direct=std::make_unique<Game>();
            base->restart(Mode::Free,Location::Curb,true,60);
            for(int j=0;j<3800;j++)base->tick({});
            auto baseline=base->car.hash();
            v::Source source;source.read(base->run,base->label());
            for(int mm:{0,35,60,90,97,110,150,180,60,97,0}){
                library::Progress progress;
                v::StudyResult result;
                require(v::run(source,{v::Curb,double(mm)},base->run,*output,result,progress)==v::Status::Ready,"Controlled variation");
                direct->restart(Mode::Free,Location::Curb,true,60,mm);
                auto& road=direct->car.spec.road;
                require(abs(elevation(road,{1126.,391.})-mm*.001)<1.e-9&&
                        abs(elevation(road,{1126.,351.})-.15)<1.e-9,"Independent lanes");
                require(elevation(road,{1126.,390.})==0.,"Clear inside the curb");
                if(render&&w&& (mm==0||mm==97||mm==180)){
                    Frame f;f.camera={{1121.5,389.77,.23},{1125.6,390.94,.09},Z,38.};f.hud=false;
                    render->capture(*direct,f,w,h).png(dir/("lip-"+std::to_string(mm)+".png"));
                    f.camera={{1127.86,389.54,.22},{1125.7,390.74,.19},Z,38.};
                    render->capture(*direct,f,w,h).png(dir/("side-"+std::to_string(mm)+".png"));
                }
                for(int j=0;j<3800;j++){
                    direct->tick({});
                    if(j%211==0){
                        auto& wheel=direct->car.state.wheels[0];
                        auto s=wheel;s.q=0;s.damage.compliance={};
                        auto toe=-side(0)*geometry(s,0,0.).yaw/deg;
                        require(abs(direct->run.channels(j+1,telemetry::Toe)[0]-toe)<1.e-5,"Static toe disagreement");
                    }
                    if(render&&j==1914&&(mm==0||mm==97||mm==180)){
                        Frame f;f.camera={{1128.,393.1,.37},{1125.,390.7,.32},Z,40.};f.hud=false;
                        render->capture(*direct,f,w,h).png(dir/("wheel-"+std::to_string(mm)+".png"));
                    }
                }
                output->seek(*last,output->size());
                require(base->car.hash()==baseline&&result.original==baseline&&result.modified==direct->car.hash()&&
                       last->hash()==result.modified,"End states disagree");
                if(mm==0)require(result.b.tie[0]==0.&&abs(result.b.toe[0]-.06)<1.e-10,"Flush must leave alignment intact");
                if(mm==97)require(result.original==result.modified,"Stock control");
                if(mm==180){
                    auto file=profile/"wheel.pgr";
                    require(output->save(file)&&reload->load(file)&&reload->finalHash()==result.modified,"Custom file reload");
                    auto restored=std::make_unique<Game>();
                    require(restored->loadSlot(file)&&leftCurb(restored->car.spec.road)==.18&&restored->setup==Setup{},"Restore obstacle only in the saved drive");
                    require(result.b.force>1.,"Raised curb contacts the underbody");
                    restored->reviewing=false;
                    restored->tow();
                    require(restored->car.spec.road==restored->setup.road,"Tow restores the standard track");
                }
                if(mm==60&&result.b.tie[0]<-.5)throw std::runtime_error("Cached the taller edge");
                auto& m=result.b;
                out<<"| "<<mm<<" | "<<m.tie[0]<<" | "<<m.toe[0]<<" | "<<m.field.peakLoad*.001<<" | "<<m.sideOffset<<" | "<<m.force<<" |\n"<<std::flush;
            }
            out<<"\nThe last three repeats check for stale height-dependent collision tiles. Every direct drive matched its corresponding input replay. The 150 mm edge on the other lane kept its own height. Restoring a saved 180 mm pass preserved the insert and the stock setup.\n";
            fs::remove_all(profile);
            std::cout<<"Adjustable curb passed\n";
        }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
    }
}
