#include "driver.hpp"
#include "coach.hpp"
#include "gold_line.hpp"
#include <iostream>
#include <fstream>
#include <iomanip>
#include <set>
#include <chrono>
#include <stdexcept>
using namespace pg;
using namespace pg::series;
namespace {
void require(bool ok,std::string message){if(!ok)throw std::runtime_error(std::move(message));}
struct LineChecks {
    int samples=0,painted=0,turns=0,reversing=0,events=0;
    double longest=0.,drift=0.;
    void run(const Game& g,const coach::Notes& notes){
        auto name=std::string(g.attempt.goal().key);
        auto h=g.car.hash();
        gold::Line line;
        require(!line.ready()&&!line.sample(g).valid,"No line on an ordinary drive");
        auto& travel=g.attempt.travel;
        require(line.build(notes.id,g.run,travel,notes.gates)&&line.count()>0,name+" pace line");
        require(!line.sample(g).valid,"No instructions on a result");
        auto own=std::make_unique<Game>();auto& car=*own;
        car.startTrial(notes.id);require(notes.follow(car),"Gold target");
        car.attempt.travel=travel;
        int n=g.run.size();
        double worst=0.,error=0.;
        auto mark=line.sample(car);
        require(mark.valid&&mark.gap<.15&&mark.here.metres<.20,name+" launch");
        int pass=0;
        for(int tick=0;tick<n;tick+=23){
            auto pose=g.run.poseAt(tick).pose;
            car.car.state.body={pose*car.car.sprung.center,pose.r};
            while(pass<int(notes.gates.size())&&notes.gates[pass]<=tick)
                car.attempt.crossed.push_back(notes.gates[pass++]);
            car.gear=g.run.applied(tick).gear;
            car.progress.distance=travel[tick];
            // Feed a deliberately different clock into each of the two
            // queries. The answer depends on pose, course and gear only.
            car.progress.ticks=tick;
            auto f=line.sample(car);
            car.progress.ticks=tick+17000;
            auto again=line.sample(car);
            require(f.valid&&again.valid&&f.here.tick==again.here.tick&&f.gap==again.gap&&
                    f.here.metres==again.here.metres&&f.toChange==again.toChange,name+" followed the clock");
            worst=max(worst,abs(f.here.metres-travel[tick]));error=max(error,f.gap);
            ++samples;turns+=f.toChange>=0.;reversing+=f.here.gear<0;
            if(tick%115==0){
                auto visible=line.visible(f);
                require(visible.size()<=45,"Unbounded marker count");
                double last=f.here.metres-1.0001;
                for(auto& q:visible){
                    require(q.distance>last&&q.distance-f.here.metres<=106.&&abs(norm2(q.forward)-1.)<1.e-6&&
                            norm2(q.center)<1.e8,"Road marker position");
                    last=q.distance;++painted;
                }
            }
        }
        car.reviewing=true;require(!line.sample(car).valid,"No road guide during replay");
        car.reviewing=false;car.guide={};require(!line.sample(car).valid,"Guide belongs to its chase");
        require(h==g.car.hash(),"Preview altered the reference");
        std::cout<<name<<"  along "<<worst<<" m  gap "<<error<<" m"<<std::endl;
        require(error<.25&&worst<.4,name+" wrong segment");
        longest=max(longest,worst);drift=max(drift,error);++events;
    }
    void report(std::ostream& out){
        require(events==count&&turns>1000&&reversing>100&&painted>20000,"Incomplete driving line checks");
        out<<"\n## Gold line\n\n"<<samples<<" positions from "<<events<<" verified drives. The largest along-route error was "
           <<std::setprecision(4)<<longest<<" m. The largest horizontal gap to the path was "<<drift<<" m. At every position a second lookup with the same car and a clock advanced by 34 seconds returned the same instructions. The test also covered "<<reversing<<" reversing positions and checked "<<painted<<" visible marker placements.\n";
    }
} drivingLine;
void proof(Game& g,int id,const fs::path& dir,std::ostream& out){
    constexpr double tick=spec::tick;
    test::Robot robot;
    coach::Log guide;
    g.startTrial(id);
    const auto& t=task(id);const auto& a=g.attempt;
    auto expect=[&](bool ok,const std::string& msg){require(ok,t.key+std::string(" ")+msg);};
    auto h=g.car.hash();
    for(int k=0;k<200;k++)g.tick({});
    expect(g.car.hash()==h&&!g.progress.running&&!g.run.size(),"frozen launch");
    auto& p=g.progress;auto& r=p.result;
    auto flags=g.flags;
    for(int i=0;i<500*t.limit+20&&!r.ended;i++){
        g.tick(robot.drive(g));
        guide.step(g);
    }
    auto lesson=guide.describe(g,true);
    auto& cues=lesson.cues;
    expect(lesson.complete()&&lesson.id==id&&cues.size()>=3,"gold example with intermediate cues");
    expect(cues.front().tick==0&&cues.back().tick==g.run.size(),"example endpoints");
    for(size_t j=1;j<cues.size();++j){
        auto at=cues[j-1].tick,next=cues[j].tick;
        expect(at<next&&lesson.jump(at,1)==next&&lesson.jump(next,-1)==at,"cue navigation");
        auto key=g.run.applied(next-1);
        using A=coach::Action;
        switch(cues[j].action){
        case A::Brake:expect(key.brake>.07,"brake cue");break;
        case A::Reverse:expect(key.gear<0,"gear cue");break;
        case A::Left:expect(key.steer>.077,"left cue");break;
        case A::Right:expect(key.steer<-.077,"right cue");break;
        case A::Power:expect(key.power>.2,"power cue");break;
        default:break;
        }
    }
    expect(int(lesson.gates.size())==a.next,"gate clocks");
    expect(int(a.travel.size())==p.ticks+1&&a.distanceAt(p.ticks)==p.distance,"distance samples");
    for(int tick=0;tick<p.ticks;tick+=139)
        expect(a.distanceAt(a.tickAt(a.distanceAt(tick)))==a.distanceAt(tick),"distance round trip");
    for(int j=0;j<a.next;j++){
        int at=lesson.gates[j];
        expect(a.nextAt(at-1)==j&&a.nextAt(at)==j+1,"arrow advances on the recorded crossing");
    }
    drivingLine.run(g,lesson);
    expect(!lesson.follow(g),"never replace a result with a demonstration");
    expect(r.ended&&r.valid&&r.newBest&&a.persisted,"finish "+r.message);
    expect(t.award(r.value)==3,"gold "+t.format(r.value));
    expect(g.flags==flags&&g.car.healthy(),"driver preferences and state");
    expect(r.seconds==p.ticks*tick&&g.run.size()==p.ticks&&g.run.offset()==0,"clock and replay bounds");
    const auto& f=p.field;
    auto event=Event(id);
    if(t.sky!=Weather::Count){
        expect(g.car.spec.road.weather==t.sky&&g.setup.road.weather==Weather::Clear,"weather overrides without saving");
        if(t.worn>=0)expect(g.car.spec.load.worn==t.worn&&!g.setup.load.worn,"tread override without saving");
    }
    if(event==Event::Wake){
        int charged=0;
        for(int i=1;i<=g.run.size();++i){
            auto loss=g.run.channels(i,telemetry::Hydro);
            charged+=*std::max_element(loss.begin(),loss.end())>20.;
        }
        expect(abs(charged-a.held)<=1&&abs(r.seconds+2*tick*a.held-r.value)<1.e-6,"water penalty from each recorded step");
    }
    if(event==Event::Link)expect(a.held==2*min(a.sides[0],a.sides[1])&&a.held>0,"drift both ways");
    if(event==Event::Touchdown)expect(a.struck==f.longest&&abs(r.value-abs(f.longestDistance-t.minimum))<1.e-7,"longest airborne interval");
    if(event==Event::Squall)expect((g.car.state.inputs.flags&Controls::NoTC)&&!(g.flags&Controls::NoTC),"temporary traction control");
    if(event==Event::Slide)expect(a.held>4500&&g.car.state.inputs.flags&Controls::NoTC&&
        g.car.state.inputs.flags&Controls::NoESC,"banked slide and assist override");
    if(event==Event::Axle)expect(f.twoTicks*tick>=3.&&g.car.damage()<.08,"two unloaded tires");
    if(event==Event::Gap||event==Event::Table)expect(f.longestDistance>=t.minimum,"touchdown distance");
    if(event==Event::Park)expect(g.gear==-1&&a.delta<.35&&abs(a.error)<8.,"parking in reverse");
    if(t.rule==Rule::Impact)expect(g.car.state.shell.impactFrame.object==t.fixture&&abs(a.contactOffset)<=t.route[0].radius,"first contact");
    auto record=g.journal.entries.at(id);
    expect(record.finishes==1&&record.seconds==r.seconds&&record.value==r.value,"record");
    Journal saved;
    expect(saved.load(dir)&&saved.entries==g.journal.entries,"read after save");
    expect(!saved.submit(id,t.medals[0],r.seconds*.5)&&saved.entries[id].value==r.value,"worse score cannot replace best");
    expect(!saved.submit(id,std::numeric_limits<double>::quiet_NaN(),r.seconds),"reject NaN");
    auto hash=g.car.hash();
    g.tick({0.,1.});
    expect(g.car.hash()==hash&&g.journal.entries[id].finishes==1,"only one result");
    auto ghost=g.best.frames;
    if(event==Event::Pole||event==Event::Rain||event==Event::Slide||event==Event::Axle||event==Event::Wake||event==Event::Link){
        expect(g.save(),"write drive");
        auto playback=std::make_unique<Recording>();
        expect(playback->load(g.saveFile()),"input replay reads");
        playback->seek(g.replay,playback->size());
        expect(g.replay.hash()==hash&&playback->finalHash()==hash,"input replay hash at finish");
    }
    out<<"| "<<id+1<<" | "<<t.title<<" | "<<t.format(t.medals[2])<<" | "<<t.format(r.value)
       <<" | "<<std::fixed<<std::setprecision(2)<<r.seconds<<" | "<<g.car.damage()*100.
       <<" | "<<f.peakLoad*.001<<" | "<<f.twoTicks*tick<<" | "<<f.longestDistance<<" |\n";
    std::cout<<id+1<<"  "<<t.title<<"  "<<t.format(r.value)<<"  "<<p.ticks<<" steps"<<std::endl;
    g.reset();
    expect(g.mode==Mode::Trials&&a.selected==id&&!g.progress.result.ended&&g.car.hash()==h&&a.before==record,"reset attempt");
    expect(!g.best.empty()&&g.best.seconds==record.seconds&&ghost.size()==g.best.frames.size()&&
           digest(ghost.data(),ghost.size()*sizeof(PoseSample))==
           digest(g.best.frames.data(),g.best.frames.size()*sizeof(PoseSample)),"reload personal ghost");
    if(t.unit==Unit::Time){
        expect(a.splits.size()==t.route.size(),"all personal splits reconstructed");
        expect(abs(a.splits.back()-record.seconds)<.004,"personal finish within 4 ms");
    }
    for(int k=0;k<80;k++)g.tick({0.,.26});
    expect(bool(g.reference()),"ghost playback");
    g.ghostOn=false;expect(!g.reference(),"hide ghost");g.ghostOn=true;
}
void rules(Game& g,const fs::path& dir){
    Journal before=g.journal;
    auto run=[&](Event e,Driver driver,double limit,const std::string& why){
        g.startTrial(int(e));
        for(int i=0;i<500*limit&&!g.progress.result.ended;++i)g.tick(driver);
        auto& r=g.progress.result;
        require(r.ended&&!r.valid&&r.message==why&&before.entries==g.journal.entries,
                std::string(task(e).key)+" invalid attempt   "+r.message);
    };
    run(Event::Rain,{.8,.85},10,"Left the lane");
    run(Event::Regen,{0.,1.,.04},2,"Brake used");
    run(Event::Elk,{0.,.77},18,"Missed a gate");
    run(Event::Weave,{0.,.86},9,"Marker struck");
    run(Event::Pole,{0.,1.},15,"Missed the contact point");
    run(Event::Slide,{0.,.062,.54},31,"No slide recorded");
    run(Event::Link,{0.,.062,.85},31,"Slide in both directions");
    // Run quicker than the recorded optimum, accepting substantial
    // penalties. Recompute the charge independently from the tape.
    auto wake=int(Event::Wake);
    g.startTrial(wake);
    series::test::Robot fast{26.};
    for(int i=0;i<45000&&!g.progress.result.ended;++i)g.tick(fast.drive(g));
    auto result=g.progress.result;
    int charged=0;
    for(int i=1;i<=g.run.size();++i){
        auto load=g.run.channels(i,telemetry::Hydro);
        if(*std::max_element(load.begin(),load.end())>20.)++charged;
    }
    auto best=before.entries[wake];
    require(result.valid&&result.ended&&charged>3000&&abs(charged-g.attempt.held)<=1&&
        abs(result.value-result.seconds-2*spec::tick*g.attempt.held)<1.e-6&&
        result.seconds<best.seconds&&result.value>best.value&&!result.newBest,
        "fast pass cannot beat a better water score with shorter raw time");
    ++best.finishes;
    require(g.journal.entries[wake]==best,"original water record and ghost kept");
    before.entries[wake]=best;
    g.startTrial(wake);
    require(g.best.seconds==best.seconds&&g.attempt.splits.size()==task(wake).route.size(),"reload raw water splits");
    g.startTrial(int(Event::Breakwater));g.tow();
    g.startTrial(int(Event::Ice));
    for(int i=0;i<500;i++)g.tick({0.,.6});
    g.review(true);g.seek(187);
    g.resumeFromHere();require(g.mode==Mode::Free&&!g.progress.running,"takeover is free drive");
    g.startTrial(int(Event::Gap));g.repair();
    require(g.mode==Mode::Free,"service cancels scoring");
    g.startTrial(int(Event::Weave));g.tow();
    require(g.mode==Mode::Free&&g.loc==Location::Pits,"tow cancels scoring");
    Journal check;
    require(check.load(dir)&&check.entries==before.entries,"aborted runs leave records intact");
    auto recover=dir/"backup";
    require(before.save(recover)&&before.save(recover),"two journal revisions");
    std::ofstream(recover/"driver-records-v1.txt",std::ios::app)<<"bad checksum\n";
    Journal restored;
    require(restored.load(recover)&&restored.entries==before.entries,"backup recovery");
    require(restored.save(recover),"replace bad primary while retaining the backup");
}
}
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"runs/trials";
        fs::create_directories(dir);
        fs::path temp=dir/("test-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
        require(fs::create_directory(temp),"fresh trial profile");
        std::set<std::string> keys;
        for(int i=0;i<series::count;i++){
            const auto& t=task(i);
            require(keys.insert(t.key).second&&t.distance()>0&&t.route.size()&&t.limit<=900,"unique event and positive route");
            double prev=0;
            for(auto& gate:t.route){
                require(gate.distance>prev&&abs(norm2(gate.axis)-1.)<1.e-9&&gate.radius>0,"checkpoint order");
                prev=gate.distance;
            }
            for(int j=0;j<3;j++)require(t.award(t.medals[j])==j+1,"inclusive medal thresholds");
        }
        auto game=std::make_unique<Game>(temp);
        std::ofstream out(dir/"report.md");
        out<<"# Driver trials\n\n"
             "A reference driver sends only steering, accelerator, brake and gear commands to the normal controls. "
             "Each fresh car waits at the start, drives the full route at 500 Hz and reloads the personal record and ghost. "
             "These are automated feasibility runs on the stock setup. They do not measure human difficulty. "
             "Load is the highest single tire load. Lift is cumulative time with two or more tires unloaded. Flight is the horizontal distance of the longest continuous airborne interval.\n\n"
             "| No. | Challenge | Gold | Result | Elapsed s | Damage % | Load kN | Lift s | Flight m |\n"
             "|---:|:---|---:|---:|---:|---:|---:|---:|---:|\n";
        for(int i=0;i<series::count;i++)proof(*game,i,temp,out);
        require(game->journal.complete()==series::count&&game->journal.medals()==series::count*3,"medal total");
        for(int i=0;i<pages;i++)require(game->journal.medals(i)==perPage*3,"section medals");
        rules(*game,temp);
        out<<"\nAll 40 gold scores verified. The suite also checked invalid runs, a corrupt record file, a faster raw pass losing on water penalties, a slower second result, service, tow, replay takeover and six saved input replay hashes.\n";
        drivingLine.report(out);
        fs::remove_all(temp);
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
