#include "gamepad.hpp"
#include "pilot.hpp"
#include <fstream>
#include <iostream>
#include <sstream>
#include <chrono>
using namespace pg;
using namespace pg::art;
using Task=pg::art::FileAction;
using B=PadKey;
using S=Screen;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
void flip(const fs::path& path,int64_t index){
    std::fstream f(path,std::ios::binary|std::ios::in|std::ios::out);
    f.seekg(index,index<0?std::ios::end:std::ios::beg);
    auto value=f.get();
    f.seekp(index,index<0?std::ios::end:std::ios::beg);
    f.put(char(value^0x40));
    require(bool(f),"Damaging the disposable file");
}
void pairedCSV(const fs::path& file,const Game& g,const TracePlot& trace){
    std::ifstream in(file);
    std::string line;
    require(std::getline(in,line)&&line.find(",saved_tick,")!=std::string::npos,"Saved time base missing");
    for(int k=trace.from;k<=trace.to;++k){
        require(bool(std::getline(in,line)),"Missing row");
        require(std::count(line.begin(),line.end(),',')==12,"Paired column count");
        std::replace(line.begin(),line.end(),',',' ');
        std::istringstream read(line);
        double tm=0;int tick=0;
        require((read>>tick>>tm)&&k==tick&&abs(tm-k*spec::tick)<1e-6,"Drive time base");
        read>>tick>>tm;
        for(float expected:g.run.channels(k,trace.group)){
            float value=0;require((read>>value)&&expected==value,"Live channel mismatch");
        }
        int index=g.savedTick(k);
        if(index<0||index>g.match.drive->size()){
            require(!(read>>tick),"Filled outside the saved interval");continue;
        }
        require((read>>tick)&&index==tick,"Reference time base");
        for(float expected:g.match.drive->channels(index,trace.group)){
            float value=0;require((read>>value)&&expected==value,"Reference channel mismatch");
        }
    }
    require(!std::getline(in,line),"Extra paired row");
}
} // namespace
int main(int argc,char** argv){
    @autoreleasepool{
        [NSApplication sharedApplication];
        try{
            fs::path dir=argc>1?argv[1]:"runs/library";
            fs::path profile=dir/"test-profile";
            fs::create_directories(profile);
            auto file=[&](int i,bool backup=false){return library::file(profile,i,backup);};
            for(int i=0;i<library::slots;i++)for(bool old:{false,true})fs::remove(file(i,old));
            fs::remove(file(1).string()+".pending.new");
            std::ofstream out(dir/"report.md");
            out<<"# Saved drives\n\nThe controls below use a disposable profile and the regular input handlers. "
                 "The background jobs use the game's file routines. All comparisons use complete car state hashes or the original 500 Hz samples.\n\n";
            auto check=[&](bool ok,const char* why){require(ok,why);out<<"- "<<why<<".\n";out.flush();};
            int w=argc>2?atoi(argv[2]):1366,h=argc>3?atoi(argv[3]):768;
            std::unique_ptr<Renderer> render;
            if(w>0)render=std::make_unique<Renderer>(MTLCreateSystemDefaultDevice(),"client/road.metal");
            auto ptr=std::make_unique<Pilot>(profile);
            auto& p=*ptr;auto& g=p.game;auto& a=p.shelf;
            p.gamepad=true;
            auto capture=[&](std::string name){
                if(!render)return;
                @autoreleasepool{
                    p.previous=sample(g.shown());p.rig.cut=true;
                    auto hash=g.shown().hash();
                    auto f=p.frame(double(w)/h);p.present(*render,w,h);
                    auto bm=render->capture(g,f,w,h);
                    bm.png(dir/(name+".png"));
                    require(hash==g.shown().hash(),"Drawing changed physics");
                    for(auto& hit:p.hits)require(hit.area.x+hit.area.w<=p.width+.1&&hit.area.y+hit.area.h<=p.height+.1,
                                                  "Action outside screen");
                }
            };
            auto click=[&](Click what,int index){
                for(auto& hit:p.hits)if(hit.kind==what&&hit.index==index){
                    auto r=hit.area;p.mouse(r.x+r.w*.5,r.y+r.h*.5,1);return;
                }
                throw std::runtime_error("Missing mouse target");
            };
            Gamepad pad;PadState state;pad.apply(p,state);
            auto press=[&](B key){
                state[key]=true;pad.apply(p,state);state[key]=false;pad.apply(p,state);
            };
            auto wait=[&](){
                auto job=a.job;require(bool(job),"No pending job");
                require(job->ended.get_future().wait_for(std::chrono::seconds(60))==std::future_status::ready,"Worker timed out");
                p.tick(0.);
                require(!a.busy(),"Transfer completion not observed");return job;
            };
            auto practice=[&](bool abs,int steps){
                p.launch(Mode::Free,Location::Split,true);
                Controls u{};u.gear=1;g.flags=Controls::Raw|(abs?0:Controls::NoABS|Controls::NoTC);
                u.flags=g.flags|Controls::Coast;
                for(int k=0;k<steps;k++){
                    u.brake=smooth(.15,.43,k*spec::tick);
                    g.advance(u);
                }
            };
            // The async reader is a separate Game without a profile.
            // Taking ownership of it must keep all area records too.
            g.arcade.best[2]={.18,7.};g.loops.best[1]={.786,9.};g.machinery.best[0]={.6,8.};
            const auto apr=g.arcade.best;
            const auto loop=g.loops.best;
            const auto works=g.machinery.best;
            auto progressIntact=[&]{
                return apr==g.arcade.best&&loop==g.loops.best&&works==g.machinery.best;
            };
            practice(true,1302);
            const auto one=g.car.hash();
            check(g.run.poseAt(1302)==sample(g.car)&&g.run.firstDrive()==0,"Rolling start and exact final pose survive a partial sample interval");
            p.tap(Key::Save);
            check(p.hasDrive&&library::describe(file(0),true).good()&&!fs::exists(file(0,true)),"Quick save has a preview and a verified input stream");
            p.tap(Key::Back);capture("pause");press(B::LB);
            require(p.screen==S::Library&&p.cursor==0,"Pause library shortcut");
            capture("quick");
            press(B::Down);require(p.cursor==1&&!a.entry(1).present(),"Select empty slot");
            capture("empty");press(B::Y);
            auto first=library::describe(file(1),true);
            check(first.status==library::Slot::Recorded&&first.steps==1302&&first.info.label.loc==Location::Split&&
                  first.info.speed>50.&&first.info.km>.015&&first.info.load>3.&&first.info.air==0.,"A separate slot records route, speed, tire loads and setup");
            press(B::B);require(p.screen==S::Pause,"Cancel library");
            practice(false,1950);
            auto two=g.car.hash();
            p.tap(Key::Library);
            p.cursor=1;press(B::Y);
            require(a.replace==1,"Replace dialog");capture("replace");
            press(B::B);
            check(a.replace==-1&&p.screen==S::Library&&library::describe(file(1)).steps==1302&&
                !fs::exists(file(1,true)),"Cancelling replacement keeps the prior file untouched");
            press(B::Y);press(B::A);
            require(p.screen==S::Library&&a.entries[1].steps==1950,"Overwrite");
            capture("browser");
            press(B::LB);
            check(p.cursor==1&&a.previous&&a.entry(1).steps==1302&&a.backup[1].info.seal==first.info.seal&&
                  a.entries[1].info.label.flags&Controls::NoABS,"Each slot keeps its own previous version");
            capture("previous");
            press(B::A);require(p.screen==S::Replay&&g.car.hash()==one&&g.playHead==0&&g.playing,"Watch from start");
            press(B::X);require(p.plot.open,"Watch graphs");p.seek(475);
            capture("watch");press(B::B);
            check(!a.watching()&&p.screen==S::Library&&p.cursor==1&&a.previous&&g.car.hash()==two&&g.run.size()==1950,
                  "Leaving Watch returns to the parked drive without changing its state");
            press(B::L3);
            require(p.screen==S::Replay&&p.plot.open&&p.plot.solo==0&&a.watching()&&g.match.drive&&g.savedTick()==0,
                "Compare from a free drive");
            p.seek(625);capture("compare");
            p.asynchronous=true;p.tap(Key::Export);auto csv=wait();p.asynchronous=false;
            require(csv->ok&&csv->action==Task::Graph,"Export comparison");
            pairedCSV(csv->path,g,p.plot);
            check(true,"Paired CSV values equal both recordings, with blanks outside the saved interval");
            press(B::B);
            require(g.car.hash()==two&&p.screen==S::Library&&a.previous,"Compare return");
            p.asynchronous=true;
            press(B::X);require(a.busy(),"Race should be in progress");capture("verify");
            require(wait()->ok,"Start race");
            require(g.match.staged&&g.mode==Mode::Free&&g.match.drive&&p.screen==S::Drive,"Ghost staged");
            check(progressIntact(),"A ghost race preserves Apron, High Loop and Works records");
            uint64_t staged=g.car.hash();
            for(int k=0;k<500;k++)g.tick({});
            check(staged==g.car.hash()&&g.run.size()==0&&g.flags&Controls::NoABS&&g.match.drive->poseAt(0)==sample(g.car),
                  "Race stages the saved rolling car with current assists until pedal input");
            capture("stage");
            for(int k=0;k<974;k++)g.tick({0.,.9,0.,0.,true});
            check(g.reference().has_value()&&g.savedTick()==974,"The ghost follows the saved drive on its original clock");
            capture("race");p.tap(Key::Reset);
            check(staged==g.car.hash()&&g.run.size()==0&&g.match.staged,"Retry restores the same ghost on the line");
            practice(false,1551);
            auto another=g.car.hash();
            require(!g.match.drive,"New start retained ghost");
            p.tap(Key::Library);p.cursor=1;
            press(B::R3);require(a.busy(),"Begin cancellable read");press(B::B);
            auto job=wait();
            check(job->progress.cancel&&g.car.hash()==another&&p.screen==S::Library,
                  "Cancelling a background restore preserves the car and current input stream");
            fs::create_directory(file(1).string()+".pending.new");
            press(B::Y);press(B::A);
            check(!wait()->ok&&library::describe(file(1),true).steps==1950&&library::describe(file(1,true),true).steps==1302,
                  "A blocked staging file leaves both generations intact");
            fs::remove(file(1).string()+".pending.new");
            flip(file(1),24+171);
            check(library::describe(file(1)).status==library::Slot::Unreadable,
                  "A damaged route preview is rejected before the browser draws it");
            flip(file(1),24+171);
            flip(file(1),-1);
            require(library::describe(file(1)).good()&&!library::describe(file(1),true).good(),"Payload distinction");
            press(B::A);
            check(!wait()->ok&&g.car.hash()==another&&p.screen==S::Library&&!a.parked,
                "A damaged input stream fails verification without entering replay");
            capture("damaged");
            press(B::Y);press(B::A);
            check(wait()->ok&&library::describe(file(1),true).steps==1551&&library::describe(file(1,true),true).info.seal==first.info.seal,
                  "Saving over a damaged drive retains the last intact backup");
            press(B::RB);press(B::R3);
            check(wait()->ok&&g.car.hash()==one&&p.screen==S::Drive&&!g.match.drive&&g.loc==Location::Split,
                "Previous can be resumed at the exact original end state");
            check(progressIntact(),"Resume preserves the three area scorebooks");
            p.tap(Key::Save);
            require(a.busy(),"Begin save");
            for(int i=0;i<352;i++)g.tick({0.,.75,0.,0.,true});
            auto snapshot=wait();
            auto copy=std::make_unique<Recording>();
            check(snapshot->ok&&copy->load(file(0))&&copy->finalHash()==one&&copy->size()==1302&&g.run.size()==1654,
                "A quick save remains consistent while physics appends inputs to the same partial checkpoint");
            auto retained=g.car.hash();
            p.tap(Key::Save);p.tap(Key::Reset);p.tap(Key::Load);
            require(a.resumeAfterSave&&p.screen==S::Pause,"Queue restore until write finishes");
            auto stored=a.job;
            require(stored->ended.get_future().wait_for(std::chrono::seconds(30))==std::future_status::ready,"Finish quick save");
            p.tick(0.);
            check(stored->ok&&wait()->ok&&p.screen==S::Drive&&g.car.hash()==retained,
                  "An immediate reset and load waits for the new quick save");
            p.tap(Key::Save);p.tap(Key::Reset);uint64_t paused=g.car.hash();p.tap(Key::Load);p.tap(Key::Back);
            check(!a.resumeAfterSave&&wait()->ok&&p.screen==S::Pause&&g.car.hash()==paused,
                  "Cancelling a queued load finishes its save without changing the reset car");
            p.tap(Key::Load);require(wait()->ok&&g.car.hash()==retained,"Reload after cancellation");
            require(g.run.save(file(3)),"Create non-indexed file");
            check(library::describe(file(3),true).status==library::Slot::Earlier&&copy->load(file(3))&&copy->finalHash()==g.car.hash(),
                  "Earlier input files remain readable without previews");
            p.asynchronous=false;
            p.tap(Key::Library);p.cursor=3;p.padGuide=p.usingPad=p.gamepad=false;
            capture("earlier");
            if(render){
                click(Click::Select,2);capture("pending");click(Click::KeyAction,int(Key::Save));capture("keys");
                click(Click::KeyAction,int(Key::Strip));capture("old");
                check(a.previous&&a.entries[2].good()&&p.cursor==2&&a.backup[2].status==library::Slot::Empty,
                      "Mouse selection, saving and the Previous tab preserve the selected row");
            }
            p.tap(Key::Back);
            p.launch(Mode::Free,Location::Straight);
            auto roll=[&](int idle,int steps){
                Controls u{};u.gear=1;u.flags=Controls::Raw;
                for(int i=0;i<idle;i++)g.advance(u);
                for(int i=0;i<steps;i++){u.power=.8;g.advance(u);}
            };
            roll(873,625);
            require(g.run.firstDrive()==873,"Trim starting idle time");
            auto pocket=std::make_shared<Recording>(g.run);
            pocket->seek(g.replay,873);auto trigger=g.replay.hash();
            g.race(pocket,g.loc);
            check(g.car.hash()==trigger&&g.savedTick()==873,"A standing race skips idle time and preserves the exact last pre-pedal state");
            roll(0,511);
            g.review(true);g.seek(230);auto branched=g.replay.hash();g.resumeFromHere();
            check(g.match.drive&&g.savedTick()==1103&&g.run.size()==0&&g.car.hash()==branched,
                  "Driving from a replay keeps the ghost aligned to the branch");
            p.launch(Mode::Free,Location::Straight);
            roll(330,787);
            p.tap(Key::Library);p.cursor=4;p.tap(Key::Save);
            p.launch(Mode::Free,Location::Straight);roll(710,792);
            p.tap(Key::Library);p.cursor=4;p.tap(Key::Telemetry);
            require(g.savedTick(0)==-380&&g.playHead==710,"Deferred reference");
            capture("deferred");p.asynchronous=true;p.tap(Key::Export);auto diff=wait();
            require(diff->ok,"Deferred paired CSV export");
            pairedCSV(diff->path,g,p.plot);
            check(true,"Paired plots align standing drives by pedal onset even with different pre-launch waits");
            p.tap(Key::Back);p.tap(Key::Back);p.tap(Key::Back);
            p.tap(Key::Save);p.finishTransfer();
            check(!a.busy()&&library::describe(file(0),true).steps==1502,"Quitting finishes an outstanding save");
            p.enter(S::Home,7);capture("home");
            p.tap(Key::Accept);
            check(p.screen==S::Library&&!p.canStore()&&!p.canCompare(),"Opening Saved drives from the title keeps the preview car out of save slots");
            capture("home-files");
            p.cursor=0;p.tap(Key::Accept);require(wait()->ok,"Watch from title");
            p.tap(Key::Inspect);p.tap(Key::Back);p.tap(Key::Back);p.tap(Key::Back);
            check(p.screen==S::Home&&!a.watching()&&p.cursor==7,"Inspection returns through Watch to the title without starting a drive");
            p.tap(Key::Library);p.cursor=0;p.tap(Key::Accept);require(wait()->ok,"Start Watch for takeover");
            p.seek(801);auto takeover=g.shown().hash();
            p.tap(Key::Accept);
            check(p.screen==S::Drive&&!a.watching()&&g.car.hash()==takeover&&progressIntact(),
                  "Taking over from Watch keeps the three area scorebooks");
            std::cout<<"Saved drives passed\n";
        }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
    }
}
