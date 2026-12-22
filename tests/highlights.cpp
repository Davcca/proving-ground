#include "highlight_driver.hpp"
#include "highlight_book.hpp"
#include <iostream>
#include <fstream>
#include <iomanip>
#include <chrono>
#include <stdexcept>
using namespace pg;
using namespace pg::highlights;
namespace {
void require(bool ok,const std::string& msg){if(!ok)throw std::runtime_error(msg);}
void check(const fs::path& data,std::ostream& out){
    Book book;book.open(data);
    auto owner=std::make_unique<Game>();auto& g=*owner;
    auto a=std::make_unique<Car>(),b=std::make_unique<Car>();
    require(!book.filled()&&!book.busy()&&book.enabled,"Initial state");
    out<<"## Twelve personal records\n\n"
         "Each run starts at the suggested location. The driver uses steering and pedals. The clip ends just after the best reading or when the driver leaves. Open the saved file on a fresh game and compare the car, score position, input sequence and end state to the original recording. Times refer to the uncut drive.\n\n"
         "| Goal | Record | Frame s | Clip s | Last tick | Size KiB | Frame hash |\n"
         "|---|---:|---:|---:|---:|---:|---|\n";
    int total=0;
    for(int q=0;q<Count;q++){
        auto k=Kind(q);
        demo::line(g,k);
        book.meter={};book.readings={};
        Request packet;
        Events high{};
        Meter verify;
        const auto& goal=goals[k];
        for(int t=0;t<demo::duration(k);t++){
            g.tick(demo::controls(g,k,t));
            book.step(g);
            auto score=verify.read(g)[k];
            if(improves(k,score.value,high[k].value))high[k]=score;
            if(auto job=book.take()){
                require(job->kind==k,"Unintended record in "+std::string(goal.title)+" for "+goals[job->kind].title);
                packet=*job;book.complete(packet,packet.save(data));
            }
        }
        auto end=g.car.hash();
        book.finish(g);
        while(auto job=book.take()){
            require(job->kind==k,"Additional record for "+std::string(goals[job->kind].title));
            packet=*job;book.complete(packet,packet.save(data));
        }
        auto chosen=best(data,k);
        require(chosen.good()&&!chosen.recovered&&chosen.score==high[k].value&&
                chosen.score==book.progress(k)&&!book.busy(),"Missing "+std::string(goal.title)+" "+std::to_string(book.progress(k)));
        require(book.filled()==q+1,"Missed page");
        auto fresh=std::make_unique<Game>();
        auto path=location(data,k,chosen.copy);
        require(fresh->loadSlot(path),"Cannot load "+path.string());
        auto& clip=fresh->run;
        auto& full=g.run;
        int offset=int(clip.initial().tick-full.initial().tick);
        int target=offset+chosen.cue;
        require(clip.size()<=5500&&clip.size()==chosen.slot.steps&&offset>=0&&offset+clip.size()<=full.size()&&
                target==int(packet.record.at)&&chosen.subject==high[k].subject&&
                target==int(high[k].at),"Bad clip bounds");
        for(int j=0;j<clip.size();j++)require(clip.applied(j)==full.applied(offset+j),"Wrong driver input");
        full.seek(*a,target);clip.seek(*b,chosen.cue);
        require(a->state==b->state&&a->hash()==b->hash(),"Key frame mismatch");
        auto stamp=b->hash();
        full.seek(*a,offset+clip.size());clip.seek(*b,clip.size());
        require(a->state==b->state&&a->hash()==clip.finalHash()&&g.car.hash()==end,"Changed original drive or end of clip");
        fresh->review(true);fresh->seek(chosen.cue);
        require(fresh->shown().hash()==stamp,"Preview differs from recorded state");
        book.step(*fresh);book.finish(*fresh);require(!book.busy(),"Watching a record created a new one");
        total+=int(fs::file_size(path));
        out<<"| "<<goal.title<<" | "<<chosen.score<<" "<<goal.unit<<" | "<<target*spec::tick
           <<" | "<<clip.size()*spec::tick<<" | "<<offset+clip.size()<<" | "<<fs::file_size(path)/1024
           <<" | "<<std::hex<<stamp<<std::dec<<" |"<<std::endl;
    }
    out<<"\nThe twelve selected replays use "<<total/1048576.<<" MiB. A second generation can remain available for recovery.\n\n";
    require(!library::any(data),"Took over an ordinary save");
    Book reread;reread.open(data);require(reread.filled()==Count,"Missing entry after restart");
}
void interruption(const fs::path& data,std::ostream& out){
    auto owner=std::make_unique<Game>();auto& g=*owner;
    Book book;book.open(data);demo::line(g,Jump);
    for(int tick=0;tick<3400&&!book.working(Jump);++tick){
        g.tick({.analog=true});book.step(g);
    }
    auto end=g.car.hash(),last=g.car.state.tick;
    // Leave the drive immediately after landing, within the quiet
    // window, then keep driving and change station before the write.
    require(book.working(Jump)&&!book.take(),"Did not buffer landing");
    book.finish(g);auto job=book.take();
    require(job.has_value()&&!book.take(),"Duplicate landing job");
    for(int t=0;t<109;t++)g.tick({.power=.9,.analog=true});
    demo::line(g,Climb);
    auto dst=data/"Highlights";
    fs::create_directories(data/"outside");
    fs::create_directory_symlink(data/"outside",dst);
    require(!job->save(data).good()&&fs::is_empty(data/"outside"),"Followed a linked directory");
    fs::remove(dst);
    auto selected=job->save(data);
    book.complete(*job,selected);
    require(selected.good()&&selected.cue<selected.slot.steps&&!book.busy(),"Missing immediate exit recording");
    auto opened=std::make_unique<Game>();
    require(opened->loadSlot(location(data,Jump,selected.copy))&&opened->car.hash()==end&&
            opened->car.state.tick==last,"Appended or replaced when the live car moved on");
    book.meter={};g.tick({.analog=true});
    g.mode=Mode::Compare;require(!book.meter.read(g)[Climb].value&&!book.meter.last,"Blind drive exposed");
    g.mode=Mode::Free;
    // Deliberately pitch to vertical, with the same longitudinal spin
    // rate as a real roll. A steep approach must not award this goal.
    auto& a=g.car.state;
    auto r=a.body.r;
    a.body.r.a=Z;a.body.r.c=-X;a.w.x=4.;
    require(!book.meter.read(g)[Roll].value,"Pitch counted as a roll");
    a.body.r=r;a.body.r.c=Y;a.body.r.b=-Z;
    require(enough(Roll,book.meter.read(g)[Roll].value),"Side tilt ignored");
    a.body.r=r;a.w.x=0;g.tick({.analog=true});
    // A diagonal pair of lightly loaded wheels counts only when the
    // other wheels are still attached. Do not count collision debris.
    a.wheels[0].load=a.wheels[3].load=850.;a.wheels[1].load=a.wheels[2].load=0.;
    a.pathSpeed=4.;
    require(book.meter.read(g)[Diagonal].value==spec::tick,"Diagonal support ignored");
    a.wheels[2].detached=true;
    require(!book.meter.read(g)[Diagonal].value,"Detached wheel counted as lift");
    out<<"Pausing on the landing frame, adding more inputs and restarting on the ice did not change the pinned clip. "
          "The writer refused a linked directory. Separate checks reject pitch alone, detached wheels and blind comparisons.\n\n";
}
void backup(const fs::path& data,std::ostream& out){
    auto owner=std::make_unique<Game>();
    auto& g=*owner;
    Book book;book.open(data);
    auto make=[&](int speed,bool enabled=true){
        demo::line(g,Jump,speed);
        book.enabled=enabled;
        for(int t=0;t<3400;++t){g.tick({.analog=true});book.step(g);}
        book.finish(g);
        while(auto write=book.take()){
            auto stored=write->save(data);
            require(stored.good(),"Write failed");
            book.complete(*write,stored);
        }
        return book.entries[Jump];
    };
    auto a=make(108),same=make(108),b=make(115),lower=make(106),off=make(120,false);
    require(a.good()&&b.good()&&a.copy==same.copy&&a.copy!=b.copy&&a.score<b.score&&b.score==lower.score&&
            b.slot.info.seal==off.slot.info.seal,"Worse or disabled attempt changed the recording");
    auto bad=location(data,Jump,b.copy);
    std::ofstream(bad,std::ios::app)<<"error";
    auto recovered=best(data,Jump);
    require(recovered.good()&&recovered.recovered&&recovered.score==a.score,"Damaged drive hid backup");
    book.open(data);
    b=make(112);
    require(b.good()&&b.copy!=a.copy&&b.score>a.score,"Could not record after recovery");
    std::ofstream(bad.replace_extension(".score"),std::ios::trunc)<<"PG-HIGHLIGHT-1 0 999";
    recovered=best(data,Jump);
    require(recovered.good()&&recovered.recovered&&recovered.slot.info.seal==a.slot.info.seal,"Damaged score hid backup");
    out<<"A "<<a.score<<" m jump survived a damaged recording and a truncated score file. Equal, shorter and disabled attempts kept the existing record. No quick save or player slot was used.\n\n";
}
}
int main(int argc,char** argv){
    try{
        auto dir=argc>1?fs::path(argv[1]):fs::path("runs/highlights");
        auto data=dir/("test-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
        fs::create_directories(data);
        std::ofstream out(dir/"report.md");
        out<<"# Highlights\n\n";
        check(data,out);
        backup(data/"backup",out);
        interruption(data/"handoff",out);
        if(argc<=2)fs::remove_all(data);
        return 0;
    }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
