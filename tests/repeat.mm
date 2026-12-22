#include "gamepad.hpp"
#include "pilot.hpp"
#include "guide.hpp"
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
            fs::path dir=argc>1?argv[1]:"runs/repeat";
            fs::path profile=dir/"test-profile";fs::create_directories(profile);
            std::ofstream out(dir/"report.md");
            out<<"# What if? controls\n\nThe original and test car use separate game state. "
                 "The exercises below use a temporary profile, including the saved drive and CSV export.\n\n";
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
                    require(render->stats().views==(p.paired()?2:1),"Expected one scene per visible car");
                    if(p.paired())require(f.original&&f.original->playHead==g.playHead&&
                        f.original->shown().state.tick==g.shown().state.tick,"Mismatched comparison times");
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
            auto pedal=[&](bool gas){
                auto& v=gas?state.power:state.brake;
                v=1.;pad.apply(p,state);v=0.;pad.apply(p,state);
            };
            auto wait=[&](){
                auto job=ex.job;
                require(job&&job->finished.wait_for(std::chrono::seconds(90))==std::future_status::ready,"Experiment timed out");
                p.tick(0.);
                return job;
            };
            // The suggested rolling speed is stored in m/s. Choosing it
            // again must restore the exact value, including any fraction.
            p.tap(K::Three);
            require(p.screen==S::Stations,"Open the Quarry");
            press(B::Right);press(B::Right);pedal(true);pedal(false);pedal(true);
            check(p.entrySpeed()==11,"Two D-pad moves and the two triggers set an 11 km/h entry");
            press(B::Down);require(!p.entrySpeed(),"Speed leaked to another lane");press(B::Up);
            capture("fine");
            if(render){click(Click::KeyAction,int(K::Right));require(p.entrySpeed()==16,"Speed arrow");p.tap(K::Left);}
            press(B::A);
            auto startHash=g.car.hash();
            require(abs(norm(g.car.state.v)*3.6-11.)<1.e-6,"Custom launch");
            for(int i=0;i<70;++i)g.tick({});
            press(B::Y);
            check(startHash==g.car.hash(),"A retry restores custom speed and wheel rotation");
            p.tap(K::Map);p.tap(K::FrameNext);p.tap(K::Back);p.tap(K::Reset);
            check(g.car.hash()==startHash,"Leaving the map discards a pending edit");
            p.tap(K::Map);press(B::Y);press(B::A);
            auto test=std::make_unique<Car>(g.setup);test->station(g.loc,true);
            check(test->hash()==g.car.hash()&&!g.entryKmh,"Suggested entry restores the exact original motion");

            p.launch(Mode::Free,Location::Split,true);
            g.flags=Controls::Raw;
            for(int k=0;k<4100;k++)g.tick({0.,0.,k>=100?1.:0.,0.,true});
            uint64_t original=g.car.hash();uint32_t flags=g.flags;
            auto originalSetup=g.setup;
            p.tap(K::Replay);p.seek(820);
            capture("entry");
            auto pose=g.shown().hash();
            press(B::L3);
            check(p.screen==S::Repeat&&ex.source.fresh&&ex.request.factor==v::ABS&&ex.request.value==0,
                  "L3 opens the ABS comparison from a split stop");
            capture("inputs");
            p.asynchronous=true;
            press(B::A);
            auto work=wait();
            check(ex.ready()&&work->result.original==original&&work->result.b.stop>work->result.a.stop,
                  "The two cars follow the same pedals and steering to different stopping points");
            capture("stops");
            require(ex.tab==4,"ABS should show the braking measurements");
            press(B::RB);require(ex.tab==5,"Alignment measurements");capture("alignment");
            press(B::RB);require(ex.tab==6,"Water measurements");capture("water");
            press(B::RB);require(ex.kind(ex.tab)==13,"ABS and tire wear");capture("tire-wear");
            press(B::RB);require(ex.tab==0,"Shoulder measurement wrap");
            press(B::RB);capture("grip");press(B::RB);require(ex.tab==2,"Shoulder measurement change");capture("ride");
            if(render){click(Click::Measure,1);require(ex.tab==1,"Mouse measurement change");}
            press(B::A);
            check(p.screen==S::Replay&&p.plot.open&&ex.watching()&&g.match.drive&&g.savedTick(0)==0&&
                  g.car.hash()==work->result.modified&&g.run.size()==4100,"The plotted car is the test and the white line is the original");
            auto& focus=work->result.focus;
            check(p.plot.group==telemetry::Spin&&p.plot.solo==focus.channel&&g.playHead==focus.tick&&
                  focus.difference>5.,"The comparison opens at the largest wheel speed difference");
            auto exactPair=[&](){
                if(!p.paired()||!ex.job->original||ex.job->original->playHead!=g.playHead)return false;
                g.match.drive->seek(*test,g.savedTick());
                if(ex.job->original->shown().hash()!=test->hash())return false;
                g.run.seek(*test,g.playHead);
                return g.shown().hash()==test->hash();
            };
            check(exactPair(),"Both cameras start on the exact peak difference");
            capture("focus");
            p.scroll(40.);capture("wheel");
            require(p.plot.wheelSelected()&&p.plot.distance<.36,"Zoom onto an isolated wheel");
            auto pair=p.frame(16./9.);
            require(pair.original&&norm(pair.camera.target-g.shown().frame()*hub0(p.plot.solo))<.2,"Target left the wheel");
            p.scroll(-40.);p.plot.distance=1.;
            p.seek(1251);capture("graphs");
            check(exactPair(),"Both cars survive a reverse seek through the recording");
            press(B::Y);
            require(!p.paired()&&g.ghostOn,"Overlay switch");capture("overlay");
            press(B::Y);
            require(!p.paired()&&!g.ghostOn,"Hide ghost");capture("alone");
            p.seek(1499);
            if(render)click(Click::KeyAction,int(K::Ghost));else p.tap(K::Ghost);
            require(exactPair(),"Switch to a resynchronized pair");
            g.playing=true;
            for(int j=0;j<52;j++){
                p.step({});
                require(ex.job->original->playHead==g.playHead,"Out of step during playback");
            }
            check(exactPair(),"The original and test use the same 2 ms sample across a checkpoint");
            p.seek(1251);
            p.tap(K::Options);p.seek(1252);require(exactPair(),"Paired tick advance");capture("pin");
            p.tap(K::Options);
            p.seek(g.run.size());
            check(exactPair()&&ex.job->original->shown().hash()==original&&g.shown().hash()==work->result.modified,
                  "Both cars reproduce the two final checksums after seeking");
            capture("stopped");
            p.seek(1251);p.noticeLeft=0.;
            p.tap(K::Export);
            auto file=p.shelf.job;require(bool(file),"No paired export");
            require(file->ended.get_future().wait_for(std::chrono::seconds(60))==std::future_status::ready,"Export timeout");
            p.tick(0.);
            check(file->ok&&file->comparison==g.match.drive&&fs::file_size(file->path)>30000,
                  "The same two traces are available in a paired CSV");
            press(B::X);require(!p.plot.open,"Close graphs");capture("watch");
            press(B::B);require(p.screen==S::Repeat&&ex.ready()&&!ex.watching(),"Leave test car");
            press(B::B);
            check(p.screen==S::Replay&&g.car.hash()==original&&g.playHead==820&&g.shown().hash()==pose&&
                  g.flags==flags&&g.setup==originalSetup&&!g.playing,"Back restores the original position, setup and controls");

            // Cancel during the simulation and retain both car instances.
            p.tap(K::W);p.tap(K::Accept);
            auto interrupted=ex.job;require(bool(interrupted),"Second experiment");
            p.tap(K::Back);
            require(interrupted->finished.wait_for(std::chrono::seconds(60))==std::future_status::ready,"Cancel timeout");
            p.tick(0.);
            if(p.screen==S::Repeat)p.tap(K::Back);
            check(g.car.hash()==original&&g.playHead==820&&g.shown().hash()==pose&&!ex.watching()&&
                  p.screen==S::Replay&&!ex.job,"Cancellation returns to the exact original replay");
            p.asynchronous=false;
            p.tap(K::Back);p.tap(K::Save);
            require(p.hasDrive,"Create quick save");
            p.tap(K::Back);press(B::LB);p.cursor=0;press(B::A);
            require(p.shelf.watching(),"Watch saved drive");
            p.tap(K::W);p.tap(K::Down);p.tap(K::Accept);p.tap(K::Accept);
            require(p.shelf.watching()&&ex.watching()&&exactPair(),"Nested replay");
            p.tap(K::Inspect);p.tap(K::Back);
            require(p.screen==S::Replay&&exactPair(),"Inspect returns to exact pair");
            p.tap(K::Back);p.tap(K::Back);p.tap(K::Back);
            check(p.screen==S::Library&&g.car.hash()==original&&!p.shelf.watching()&&!ex.watching(),
                  "A test of a saved replay leaves both the stored and live drive alone");

            p.tap(K::Back);p.tap(K::Back);
            p.launch(Mode::Free,Location::Ice,false);
            for(int i=0;i<1961;++i)g.tick({0.,1.,0.,0.,true});
            p.tap(K::Replay);p.tap(K::Strip);p.plot.group=telemetry::Shaft;p.seek(1503);p.tap(K::W);
            p.gamepad=false;capture("ice");
            if(render){click(Click::Variable,int(v::EntrySpeed));capture("entry-speed");click(Click::Variable,int(v::TC));}
            p.tap(K::Accept);capture("traction");p.tap(K::Accept);p.seek(1414);capture("spin");
            check(exactPair(),"Paired traction comparison keeps both cars in sync");
            p.scroll(40.);capture("rear-wheel");p.plot.distance=1.;
            p.tap(K::Camera);require(!p.paired()&&!p.plot.inspect,"Drive camera leaves the split");
            p.tap(K::Ghost);p.tap(K::Ghost);require(exactPair()&&p.plot.inspect,"Restore the comparison orbit");
            p.tap(K::Back);p.tap(K::Back);
            check(p.screen==S::Replay&&g.playHead==1503&&p.plot.open&&p.plot.group==telemetry::Shaft,
                  "Returning from an ice test restores the original graph and time");
            p.tap(K::Back);
            p.launch(Mode::Free,Location::Pole,true);
            for(int i=0;i<4640;i++)g.tick({});
            p.tap(K::Replay);p.tap(K::W);
            require(ex.request.factor==v::Strength,"Pole suggestion");
            p.tap(K::Accept);require(ex.ready(),"Body test");
            capture("impact");p.tap(K::Accept);capture("loads");
            check(p.plot.zoom==3&&p.plot.group==telemetry::Strike&&p.plot.solo==0&&
                  abs(g.shown().state.shell.contact*.001-g.match.drive->channels(g.playHead,telemetry::Strike)[0])>10.,
                  "The pole test selects a 200 ms window around the largest change in body force");
            p.tap(K::Back);p.tap(K::Back);
            p.seek(3200);p.tap(K::Accept);for(int i=0;i<250;++i)g.tick({});
            p.tap(K::Replay);p.tap(K::W);
            check(!ex.source.fresh&&!ex.source.available(v::Strength)&&ex.source.available(v::TC),
                  "A takeover retains the warm car and hides fresh-start changes");
            capture("warm");
            p.tap(K::Back);p.tap(K::Back);
            require(p.screen==S::Drive,"Leave the warm replay");
            uint64_t after=g.car.hash();
            int length=g.run.size();
            p.tap(K::Help);p.tap(K::Strip);
            p.asynchronous=true;p.gamepad=true;
            out<<"\n## Guide comparisons\n\n"
                 "Each example uses the entire solved clip even when called before the first frame. "
                 "The driver inputs come from the guide, independently of the player's current recording.\n\n"
                 "| Example | Change | Steps | Peak gap m | Largest graph difference |\n"
                 "|---|---|---:|---:|---:|\n";
            for(int i=0;i<int(std::size(guide::motion));i++){
                if(i&&i%guide::rows==0)p.tap(K::Strip);
                require(guide::preview(p)&&p.guidePage==(i/guide::rows+1),"Guide page");
                p.cursor=i%guide::rows;
                if(i==0){capture("lesson");press(B::Y);}
                else if(i==8&&render){capture("lesson-2");click(Click::KeyAction,int(K::W));}
                else p.tap(K::W);
                require(p.screen==S::Repeat,"Comparison from the guide");
                auto test=wait();
                require(ex.ready()&&ex.sample&&ex.source.fresh&&ex.guideIndex==i,"Missing guide recording");
                auto original=std::make_unique<Game>();
                guide::startExample(*original,i);
                auto& motion=guide::motion[i];
                int steps=int(motion.seconds/spec::tick+1.e-8);
                guide::advance(*original,motion,steps);
                auto& result=test->result;
                auto& focus=result.focus;
                out<<"| "<<start(original->loc).label<<" | "<<ex.setting()<<" | "<<result.ticks
                   <<" | "<<result.separation<<" | "<<focus.difference<<" "<<telemetry::scales[focus.group].unit<<" |\n";
                out.flush();
                require(original->car.hash()==result.original&&ex.sample->size()==steps&&result.ticks==steps,
                        "Comparison must use the exact complete guide example");
                require(result.modified!=result.original,"Suggested guide variant did nothing");
                if(i==5||i==8||i==9||i==4||i==6||i==11||i>=guide::special){
                    capture("guided-"+std::to_string(i));
                    p.tap(K::Accept);
                    require(ex.watching()&&g.loc==original->loc&&g.car.hash()==result.modified,"Wrong example watched");
                    require(exactPair(),"Guide view differs from simulation");
                    capture("paired-"+std::to_string(i));
                    if(i==5||i==6){p.scroll(i==5?23.:40.);capture("detail-"+std::to_string(i));p.plot.distance=1.;}
                    p.seek(steps);require(exactPair()&&ex.job->original->shown().hash()==result.original,
                                           "Guide reference differs at final input");
                    p.tap(K::Back);
                    if(i==8){
                        ex.select(v::Wind);p.tap(K::Accept);test=wait();
                        require(ex.ready()&&test->result.original==original->car.hash(),"Guide sample lost on another test");
                    }
                }
                p.tap(K::Back);
                require(p.screen==S::Help&&p.cursor==i%guide::rows&&p.origin==S::Drive&&!ex.sample&&
                        g.car.hash()==after&&g.run.size()==length,"Leaving an example changed the drive or menu");
            }
            p.tap(K::W);auto cancel=ex.job;p.tap(K::Back);
            require(cancel&&cancel->finished.wait_for(std::chrono::seconds(90))==std::future_status::ready,"Cancel example");
            p.tick(0.);
            if(p.screen==S::Repeat)p.tap(K::Back);
            p.tap(K::Back);
            out<<"\n";
            check(p.screen==S::Drive&&g.car.hash()==after&&g.run.size()==length&&!ex.watching()&&!ex.job,
                  "All eighteen guide comparisons and a cancellation restored the current drive");
            p.finishTransfer();
            std::cout<<"What if controls passed\n";
        }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
    }
}
