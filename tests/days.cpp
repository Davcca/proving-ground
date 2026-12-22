#include "driver.hpp"
#include <iostream>
#include <iomanip>
#include <fstream>
#include <chrono>
#include <stdexcept>
using namespace pg;
using namespace pg::days;
namespace {
void require(bool ok,std::string what){if(!ok)throw std::runtime_error(std::move(what));}
void drive(Game& g){
    series::test::Robot pilot;
    int limit=int(g.day.goal().limit/spec::tick)+3;
    for(int i=0;i<limit&&!g.progress.result.ended;++i)g.tick(pilot.drive(g));
}
void itinerary(Game& g,int id,std::ostream& out){
    const auto& d=plan(id);
    const auto& r=g.calendar.entries[id];
    auto& p=g.progress;
    auto& a=g.car.state;
    auto& v=a.ev;
    require(g.beginDay(id)&&g.day.stage()==0&&g.day.stored,"new day");
    out<<"\n## "<<d.title<<"\n\n"<<d.conditions<<".\n\n"
          "| Test | Result | Elapsed s | Charge % | Warmest tire °C | Hottest disc °C | Damage % | Two wheels up s |\n"
          "|:--|--:|--:|--:|--:|--:|--:|--:|\n";
    for(int i=0;i<stages;i++){
        const auto& t=d.task(i);
        auto expect=[&](bool ok,const std::string& msg){require(ok,std::string(t.key)+" "+msg);};
        expect(g.onDay()&&g.day.stage()==i&&g.day.id==id&& &g.attempt.goal()==&t,"stage order");
        expect(g.car.spec==d.car(i)&&g.setup.coldKPa==260.&&g.car.spec.coldKPa==290.,"fixed setup and untouched personal setup");
        auto key=g.car.hash();
        g.run.seek(g.replay,0);
        expect(key==g.day.start->hash()&&key==g.replay.hash(),"staged car equals recording start");
        auto begin=a.tick;
        for(int j=0;j<79;j++)g.tick({});
        expect(!p.running&&g.car.hash()==key&&g.run.size()==0&&!g.nextStage(),"no start without the accelerator");
        for(int j=0;j<91;j++)g.tick({0,.75});
        g.reset();
        expect(g.onDay()&&g.car.hash()==key&&p.resetCount==1&&g.run.size()==0,"exact retry");
        drive(g);
        auto result=p.result;
        expect(result.ended&&result.valid,result.message);
        expect(t.award(result.value)==3,"gold by normal inputs");
        expect(g.car.healthy()&&a.tick==begin+p.ticks&&g.run.size()==p.ticks,"no missed steps");
        expect(g.day.start->hash()==key&&g.journal.complete()==0,"start state and individual scores unaltered");
        double warm=-1.e6,hot=warm;
        for(auto& c:a.wheels){warm=max(warm,c.tire.carcass);hot=max(hot,c.brake.rotor);}
        out<<"| "<<t.title<<" | "<<t.format(result.value)<<" | "<<result.seconds<<" | "<<100.*v.soc<<" | "
            <<warm<<" | "<<hot<<" | "<<100.*g.car.damage()<<" | "<<p.field.twoTicks*spec::tick<<" |\n"<<std::flush;
        uint64_t end=g.car.hash();
        g.review(true);g.seek(g.run.size());
        expect(g.reviewing&&g.replay.hash()==end&&!g.nextStage(),"replay is exact and cannot advance");
        g.review(false);
        if(i==stages-1){
            expect(result.newBest&&r.best.rank(id)==3&&r.best.service==-1&&!r.saved()&&!g.nextStage(),"completed day");
            if(id==5)expect(v.soc>.02&&v.soc<.08,"low-charge day reaches final obstacle");
        }else{
            auto old=std::make_unique<Car>(g.car);
            double damage=g.car.damage();
            expect(!Day::needsService(g.car)&&g.nextStage(),"progress");
            auto& prev=old->state;
            expect(r.saved()&&g.day.prior==r.session&&r.session.done==i+1,"single score sheet");
            expect(a.clock==prev.clock&&a.tick==prev.tick&&v.soc==prev.ev.soc&&v.pack==prev.ev.pack&&
                   v.usedJ==prev.ev.usedJ&&v.recoveredJ==prev.ev.recoveredJ&&v.coolant==prev.ev.coolant,"battery state");
            for(int j=0;j<2;j++)expect(v.motor[j].temp==prev.ev.motor[j].temp&&v.motor[j].inverter==prev.ev.motor[j].inverter,"motor heat");
            expect(g.car.damage()==damage&&g.attempt.damageAtStart==damage,"existing damage");
            for(int j=0;j<4;j++){
                auto& w=a.wheels[j];auto& l=prev.wheels[j];
                expect(w.tire.totalWear==l.tire.totalWear&&w.tire.carcass==l.tire.carcass&&w.tire.flats==l.tire.flats&&
                    w.tire.kPa==l.tire.kPa&&w.tire.water==l.tire.water&&w.brake.rotor==l.brake.rotor&&w.brake.pad==l.brake.pad&&
                    w.damperC==l.damperC&&w.phase==l.phase&&w.damage.tie==l.damage.tie,"car condition");
            }
        }
        Entry restored;
        expect(g.day.stored&&restored.load(g.data,id)&&!restored.recovered&&restored.session==r.session&&
               restored.best==r.best&&restored.saved()==r.saved()&&(!r.saved()||restored.start->hash()==r.start->hash()),"reload after stage");
        if(restored.saved()){
            uint64_t h=g.car.hash();
            g.restart(Mode::Free,Location::Loop);
            g.calendar.entries[id]=std::move(restored);
            expect(g.beginDay(id)&&g.car.hash()==h,"continue from file");
        }
    }
    out<<"\n"<<r.best.medals(id)<<" medals, "<<r.best.elapsed()<<" s in total without a service.\n";
    std::cout<<d.title<<" passed"<<std::endl;
}

// Isolate a panel strike from the score test. Manufacture the preceding
// score sheet here only. All 40 feasibility runs above use actual finishes.
void secondImpact(){
    auto old=std::make_unique<Car>(plan(0).car());
    old->place({1219.-spec::nose-.13,310.},0,2.5);
    for(int i=0;i<237;i++)old->step({0.,0.,0.,0.,1,Controls::Raw|Controls::Coast});
    auto& hit=old->state.shell.impactFrame;
    require(hit.hit()&&hit.object==0&&old->damage()>.05&&!Day::needsService(*old),"minor contact fixture");
    auto g=std::make_unique<Game>();
    auto& next=g->calendar.entries[0];
    Day stage;stage.begin(0,next,false);
    for(int i=0;i<4;i++)require(stage.advance(next,*old,stage.score(1.,1.),false),"carry prior damage");
    require(g->beginDay(0)&&g->day.last()&&!g->stageImpact(g->car)&&g->car.damage()==old->damage(),"prior impact excluded from this stage");
    drive(*g);
    const auto& f=g->car.state.shell.impactFrame;
    require(g->progress.result.valid&&g->progress.result.seconds>5.&&g->stageImpact(g->car)&&
        f.episodeObject==3&&f.episodes>hit.episodes&&f.object==0,"new strike scores the correct target");
}
void secondSet(Game& g){
    constexpr int id=6;
    auto r=std::make_unique<Game>(g.data);
    auto& h=*r;
    h.setup.road.weather=Weather::Frost;
    h.setup.load.worn=61;
    auto mine=h.setup;
    require(h.beginDay(id,false)&&h.car.spec==plan(id).car(0)&&h.car.spec.load.tenths()==16,"tread prescription");
    drive(h);
    require(h.progress.result.valid&&h.car.state.wheels[0].tire.band[0].depth<=.00161,"used tread to first stop");
    auto& ev=h.car.state.ev;
    auto charge=ev.soc;
    require(h.nextStage(true)&&h.day.stored&&h.day.prior.service==1&&!h.day.canService(),"change wheels after test one");
    auto key=h.car.hash();
    require(h.car.spec==plan(id).car(1,true)&&h.car.spec.load.tenths()==71&&h.car.spec.road.weather==Weather::Downpour,"second set starts on new tires");
    for(auto& wheel:h.car.state.wheels){
        require(wheel.tire.totalWear==0.&&wheel.tire.water==0.&&wheel.rad==spec::radius,"fresh tire and wheel radius");
        for(auto& b:wheel.tire.band)
            require(b.depth==.0071&&!b.load&&!b.film&&!b.fx&&!b.fy,"fresh tread, no inherited road forces");
    }
    require(h.setup==mine&&ev.soc==charge,"charge and profile after replacement");
    auto next=std::make_unique<Game>(g.data);
    require(next->beginDay(id)&&next->car.hash()==key&&next->day.prior.service==1,"saved replacement");
    for(int stage=1;stage<4;++stage){
        drive(*next);
        require(next->progress.result.valid&&!next->nextStage(true)&&next->nextStage(),"carry replacement to next weather");
        auto& car=next->car;
        require(car.spec==plan(id).car(stage+1,true)&&!car.spec.load.worn&&car.spec.road.weather==
            (stage==2?Weather::Rain:Weather::Downpour),"new rubber survives weather transition");
        for(auto& wheel:car.state.wheels)for(auto& b:wheel.tire.band)
            require(b.depth>.005&&!b.load&&!b.film&&!b.fx&&!b.fy,"carry wear and no ghost load at start");
        auto resume=std::make_unique<Game>(g.data);
        require(resume->beginDay(id)&&resume->car.hash()==car.hash()&&resume->day.stored,"next weather from disk");
        next=std::move(resume);
    }
    h.restart(Mode::Free,Location::Loop);
    require(h.setup==mine&&h.car.spec.road.weather==Weather::Frost&&h.car.spec.load.worn==61,"restore personal weather");
}
void otherPaths(Game& g){
    require(g.calendar.complete()==count&&g.calendar.medals()==count*stages*3,"full set");
    auto restored=std::make_unique<Game>(g.data);
    require(restored->calendar.medals()==count*stages*3&&!restored->journal.complete(),"records kept separate");
    require(!g.beginDay(-1)&&!g.beginDay(count),"invalid day rejected");
    g.beginDay(1,false);
    drive(g);
    auto& e=g.calendar.entries[1];
    double charge=g.car.state.ev.soc,heat=g.car.state.ev.motor[0].temp;
    uint64_t ticks=g.car.state.tick;
    auto first=e.best;
    require(g.nextStage(true)&&g.day.prior.service==1&&!g.day.canService()&&e.best==first,"one service");
    auto& a=g.car.state;
    auto fresh=std::make_unique<Car>(g.day.schedule().car());
    fresh->place(g.day.goal().spawn.p,g.day.goal().spawn.yaw,g.day.goal().speed);
    require(a.ev.soc==charge&&a.ev.motor[0].temp==heat&&a.tick==ticks&&g.car.damage()==0.&&
        a.wheels[0].tire==fresh->state.wheels[0].tire&&a.wheels[0].brake.rotor==fresh->state.wheels[0].brake.rotor,"service keeps powertrain, restores running gear");
    auto hash=g.car.hash();
    drive(g);
    require(!g.nextStage(true)&&g.progress.result.valid&&e.start->hash()==hash,"second service declined");
    require(g.nextStage()&&e.saved()&&g.day.stage()==2&&g.day.prior.service==1,"service remembered");
    auto second=g.car.hash();
    restored=std::make_unique<Game>(g.data);
    require(restored->beginDay(1)&&restored->car.hash()==second&&restored->day.prior.service==1,"resume after process restart");
    require(restored->beginDay(1,false)&&restored->day.stage()==0&&restored->calendar.entries[1].saved(),"starting over leaves previous checkpoint until advance");
    restored->beginDay(1);
    require(restored->car.hash()==second,"return to existing checkpoint");
    g.startTrial(0);
    require(!g.onDay()&&!g.nextStage(),"single test replaces current day");
    g.beginDay(1);g.tow();
    require(!g.onDay()&&!g.nextStage()&&e.saved(),"tow cannot enter a score");
    g.beginDay(1);for(int i=0;i<60;i++)g.tick({0,.95});
    g.review(true);g.seek(10);g.resumeFromHere();
    require(!g.onDay()&&!g.nextStage()&&e.saved(),"replay takeover leaves a checkpoint");
    g.beginDay(1);require(g.car.hash()==second,"checkpoint remains available");
    auto file=g.data/"test-day-hot-v1.dat";
    std::ofstream(file,std::ios::app)<<"bad";
    Entry fallback;
    require(fallback.load(g.data,1)&&fallback.saved()&&fallback.recovered&&fallback.start->hash()==hash&&fallback.best==first,"bad primary recovered from backup");
    require(e.write(g.data,1)&&fallback.load(g.data,1)&&!fallback.recovered&&fallback.start->hash()==second,"restored primary");
    auto broken=std::make_unique<Car>(g.car);
    broken->state.wheels[0].detached=1;
    require(Day::needsService(*broken),"disabled car");
    auto blocked=g.data/"unavailable";
    std::ofstream(blocked)<<"file";
    require(!fallback.write(blocked,1)&&fallback.changed&&fallback.start->hash()==second,"write failure preserves progress");
    auto tie=first;
    tie.service=2;tie.result[0].seconds*=.95;
    require(first.beats(1,tie)&&!tie.beats(1,first),"unused service wins ties");
    tie.service=-1;
    require(tie.beats(1,first)&&!first.beats(1,tie),"shorter total time wins remaining ties");
    tie.done=stages+1;
    require(!tie.valid(1),"invalid scores");
}
}
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"runs/days";
        fs::create_directories(dir);
        fs::path temp=dir/("test-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
        require(fs::create_directory(temp),"fresh profile");
        auto ptr=std::make_unique<Game>(temp);
        ptr->setup.coldKPa=260.;
        std::ofstream out(dir/"report.md");
        out<<std::fixed<<std::setprecision(3);
        out<<"# Test days\n\nOne car per day, five stages and no service. The reference driver uses steering, throttle, brakes and gear selection. Each stage is driven at 500 Hz and the next start is reloaded from disk. These runs test feasibility. Human difficulty and playing time have not been measured.\n";
        for(int i=0;i<count;i++)itinerary(*ptr,i,out);
        otherPaths(*ptr);secondImpact();secondSet(*ptr);
        out<<"\nAll eight days completed with 120 medals. The checks cover a service stop from 1.6 to 7.1 mm tread, three weather transfers on the new tires, second service rejection, a shorter run with service losing the tie, powertrain carryover, exact replay, retries, a corrupt save, a blocked write, a tow, takeover and restoration after a restart. A separate wall contact left a drivable dent. The new strike alone scored in the barrier test. No single-test scores changed.\n";
        fs::remove_all(temp);
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
