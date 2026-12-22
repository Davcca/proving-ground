#include "game.hpp"
#include "lanefloor.hpp"
#include "crash.hpp"
#include <random>
#include <cstdio>
namespace pg {
namespace {
double axis(double v,double dead){return sign(v)*sat((abs(v)-dead)/max(.001,1-dead));}
double elapsed(const Progress& p){return p.ticks*spec::tick;}
}
Controls Response::shape(Driver raw,int gear,uint32_t flags,double speed,double dt){
    double x=clamp(raw.steer,-1.,1.);
    double p=raw.power,b=raw.brake;
    bool direct=(flags&Controls::Raw)||raw.wheel;
    if(raw.analog){
        if(!raw.keysSteer){
            // Calibrate each half independently. A keyboard override on
            // one pedal must never change how a stick is interpreted.
            x=(x-axisCenter)/max(.12,x>=axisCenter?axisMax-axisCenter:axisCenter-axisMin);
            x=axis(x,deadzone);
        }
        auto trigger=[&](double v,double limit){return sat((v-triggerFloor)/max(.1,limit-triggerFloor));};
        p=trigger(p,triggerMax);b=trigger(b,brakeMax);
        if(!direct&&!raw.keysSteer)x=mix(x,x*x*x,.46);
    }
    if(direct){steer=x;gas=p;brake=b;flags|=Controls::Raw;}
    else {
        // Optional shaping changes the centre slope only. Both endpoints
        // remain fixed at full mechanical lock at every speed.
        double gain=sensitivity*(speedSteer?mix(1.,.24,smooth(4.,38.,abs(speed))):1.);
        double demand=abs(x)>=1.?x:x*gain/(1.+(gain-1.)*abs(x));
        double rate=(raw.analog&&!raw.keysSteer?8.:3.65)*(abs(demand)<abs(steer)||steer*demand<0?1.8:1.);
        steer=approach(steer,demand,dt*rate);
        gas=approach(gas,p,dt*(raw.analog?18:p>gas?4.7:8.5));
        brake=approach(brake,b,dt*(raw.analog?21:8.5));
    }
    return {steer,sat(gas),sat(brake),raw.park,gear,flags};
}
Game::Game(fs::path dir):data(std::move(dir)){
    if(!data.empty()){std::error_code e;fs::create_directories(data,e);journal.load(data);calendar.load(data);arcade.load(data);loops.load(data);machinery.load(data);mountains.load(data);forest.load(data,true);tour.load(data);}
    restart(Mode::Free,Location::Loop);
}
void Game::inheritRecords(Game& owner){
    // Background file readers start with empty scorebooks. Keep the
    // player's progress if this reader becomes the live game.
    journal=std::move(owner.journal);calendar=std::move(owner.calendar);
    arcade=std::move(owner.arcade);loops=std::move(owner.loops);
    machinery=std::move(owner.machinery);mountains=std::move(owner.mountains);forest=std::move(owner.forest);tour=std::move(owner.tour);
}
void Game::resumeSite(){
    // Old input logs are verified against the old survey. Fork the live
    // drive on the current survey before accepting another input. Keep
    // the car's damage, speed and temperatures. Do not write to the save.
    auto& road=car.spec.road;
    auto& bank=car.state.bridges;
    if(bank.closed){
        bank.closed=0;
        Pose box{car.frame()*V{1.38,0.,.75},car.state.body.r};
        if(bank.overlaps(box,{2.47,1.14,.86},.04)){
            tow();
            say("A new bridge occupies this spot. Your car is in the pits.",4.);
        }else freshRun();
        return;
    }
    if(!original(road))return;
    road.layout=testSite(road)?Fixture::Site:Fixture::KerbFree;
    setup.road.layout=road.layout;
    auto frame=car.frame();
    bool obstructed=false;
    for(double x=-.94;x<=3.81;x+=.31)for(double y:{-1.,-.53,0.,.53,1.}){
        V p=frame*V{x,y,.32};
        if(abs(site().height(p.x,p.y)-originalSite().height(p.x,p.y))>.04)obstructed=true;
        for(int i:site().nearby(p.x,p.y))if(size_t(i)>=site().originalObjects){
            const auto& o=site().objects[i];
            if(!o.deployed(road.track))continue;
            if(nearestPoint(p,o).gap<.36||nearestPoint(p+Z*.69,o).gap<.39)obstructed=true;
        }
    }
    if(bank.overlaps({frame*V{1.38,0.,.75},frame.r},{2.47,1.14,.86},.04))obstructed=true;
    if(obstructed){
        tow();
        say("The course changed here. Your car is in the pits.",4.);
    }else{
        freshRun();
        say("Previous drive restored   /   Recording on the new course",4.);
    }
}
void Game::freshRun(bool practice){
    retry.reset();marks.clear();
    if(!practice){drill.reset();sections.clear();}
    if(mode==Mode::Lap&&!practice){
        timing.begin(best);
        if(timing.path.empty())best={};
    }else timing={};
    match={};round={};launchAngle=launchCM=0;stunt={};crossing={};summit={};gravel={};stage={};passage={};loopKit.reset();runWeather=Weather::Count;tireFault=0;
    reviewing=false;playing=false;playHead=0;response.clear();
    progress={};progress.last=car.frame().p;
    if(car.spec.road.track.enabled)passage.position=progress.last.x+spec::base*.5-builder::begin;
    lap={};run.begin(car);
}
fs::path Game::ghostFile()const{
    if(mode==Mode::Trials)return data/("trial-"+std::to_string(spec::version)+"-"+attempt.goal().key+".pgg");
    return data/("best-"+std::to_string(spec::version)+"-"+std::to_string(int(mode))+".pgg");
}
void Game::startTrial(int id){
    attempt.selected=clamp(id,0,series::count-1);
    restart(Mode::Trials,attempt.goal().area,attempt.goal().speed>0.);
}
const Trial& Game::test()const{return *experiment;}
void Game::stageDay(){
    mode=Mode::Trials;loc=day.goal().area;flying=coastingStart=day.goal().speed>0.;
    entryKmh=0;gear=1;flags&=~Controls::buttons;
    lab.reset();study.reset();comparison=0;reveal=false;guess=-1;driverOffsets={};noticeTime=0;
    ghost={};guide={};best={};
    car=*day.start;
    attempt.begin(day.event(),car,{});
    attempt.damageAtStart=car.damage();
    freshRun();
}
bool Game::beginDay(int id,bool resume){
    if(id<0||id>=days::count)return false;
    day.begin(id,calendar.entries[id],resume);
    stageDay();return true;
}
bool Game::nextStage(bool service){
    if(!onDay()||reviewing||!progress.result.ended||!progress.result.valid||day.last())return false;
    auto& e=calendar.entries[day.id];
    auto& r=progress.result;
    if(!day.advance(e,car,day.score(r.value,r.seconds),service))return false;
    day.stored=e.write(data,day.id);
    stageDay();
    if(!day.stored)say("No checkpoint on disk   /   Playing in memory");
    return true;
}
void Game::restart(Mode what,Location where,bool roll,int customSpeed,int insertMM,int quarterDegrees,std::optional<Suspension> kit,int offsetCM,builder::Track track,Weather temporarySky){
    day={};
    lab.reset();
    flags&=~Controls::buttons;
    if(what==Mode::Free&&where==Location::FullStop&&customSpeed<=0)roll=false;
    mode=what;flying=roll;loc=where;
    const int cm=what==Mode::Free?approachLine::normalize(loc,offsetCM):0;
    entryKmh=what==Mode::Free&&roll?clamp(customSpeed,0,200):0;
    reveal=false;comparison=0;guess=-1;driverOffsets={};noticeTime=0;
    if(study)study->active=false;
    best={};ghost={};guide={};gear=1;
    if(mode==Mode::Lap){loc=Location::Loop;flying=false;}
    if(mode==Mode::Sprint||mode==Mode::Precision){loc=Location::Straight;flying=false;}
    if(mode==Mode::Return){loc=Location::Curb;flying=true;}
    if(mode==Mode::Compare){
        loc=Location::Straight;flying=true;order=(std::random_device{}()&1)!=0;
        if(!experiment)experiment=std::make_unique<Trial>(strikeTest({}));
        car=matchCar(*experiment,order?Match::Damage:Match::Clean,start(loc).p,true);
        Car reference=matchCar(*experiment,order?Match::Clean:Match::Damage,start(loc).p,true);
        for(int i=0;i<3000;i++){guide.add(reference,i);Controls neutral;neutral.gear=0;reference.step(neutral);}
        gear=0;
    }else if(mode==Mode::Trials){
        const auto& t=attempt.goal();
        loc=t.area;flying=t.speed>0.;
        car=Car(t.prepare(setup));car.place(t.spawn.p,t.spawn.yaw,t.speed);
        attempt.begin(attempt.selected,car,journal);
        if(attempt.before.finishes&&!data.empty()&&best.load(ghostFile())&&
           best.seconds!=attempt.before.seconds)best={};
        attempt.readSplits(best);
    }else{
        auto prepared=setup;
        if(mode==Mode::Free&&temporarySky<Weather::Count)prepared.road.weather=temporarySky;
        if(mode==Mode::Free&&loc==Location::Custom&&track.valid()&&track.enabled){
            prepared.road.track=track;
            builder::floorMesh(track); // Avoid a cold mesh build on first body contact.
        }
        if(mode==Mode::Free&&(loop::contains(loc)||works::contains(loc)||alpine::contains(loc)||loc==Location::Custom)&&kit&&kit->valid())prepared.load.kit=*kit;
        if(mode==Mode::Free&&loc==Location::Curb&&insertMM!=97){
            prepared.road.layout=Fixture::AdjustableCurb;
            prepared.road.curbHeight=clamp(insertMM,0,180)*.001;
        }
        car=Car(prepared);
        if(!flying&&loc==Location::Custom&&rollers::stand(prepared.road.track)){
            car.place({rollerStart,builder::center+cm*.01,0.},0.,0.);
        }else if(cm||entryKmh>0||(apron::contains(loc)&&quarterDegrees)){
            auto m=cm?approachLine::approach(loc,cm):apron::approach(loc,quarterDegrees);
            car.place(m.p,m.yaw,entryKmh?entryKmh/3.6:flying?m.flying:0.);
        }else car.station(loc,flying);
    }
    if(!data.empty()&&(mode==Mode::Lap||mode==Mode::Sprint||mode==Mode::Return))best.load(ghostFile());
    coastingStart=flying&&mode!=Mode::Compare;
    freshRun();launchCM=cm;
    if(mode==Mode::Free)runWeather=temporarySky;
    if((loc==Location::Custom||alpine::contains(loc))&&mode==Mode::Free&&kit&&kit->valid())loopKit=kit;
    if(mode==Mode::Free&&archOpen(car.spec.road)&&loop::contains(loc)&&
       (loc!=Location::FullStop||!flying)){
        stunt.id=loop::index(loc);loopKit=kit;
    }
    if(mode==Mode::Free&&archOpen(car.spec.road)&&works::contains(loc)){
        crossing.id=works::index(loc);loopKit=kit;
    }
    if(mode==Mode::Free&&apronOpen(car.spec.road)&&apron::contains(loc)){
        round.id=apron::index(loc);
        if(apron::ballEvent(round.id))launchAngle=clamp(quarterDegrees,-apron::angleMax,apron::angleMax);
    }
}
void Game::startStage(std::shared_ptr<const rally::Pace> reference,int sector){
    if(!reference)return;
    const auto personal=setup;
    setup=reference->race.setup();
    restart(Mode::Free,reference->race.start());
    setup=personal;
    if(sector>=0&&sector<alpine::sectors){
        // A rolling, fresh car. The practice start is excluded from all
        // clocks, even at the first split. Never substitute a partial
        // pose for a dynamic replay state.
        double when=sector?reference->target.fast.gates[sector-1].seconds:0.;
        auto target=reference->line.at(when).car;
        car.placeOnRoad(target.pose.p.flat(),angle(target.pose.r.a),clamp(target.velocity,0.,80./3.6));
        freshRun();
        stage.practice=sector;
        match.staged=coastingStart=true;
    }
    stage.car=std::move(reference);
}
void Game::reset(){
    int n=progress.resetCount+1;
    if(stage.car&&!retry){startStage(stage.car,stage.practice);progress.resetCount=n;return;}
    if(retry){retryStart();progress.resetCount=n;return;}
    if(drill){
        if(practice(timing.range))progress.resetCount=n;
        return;
    }
    if(onDay()){
        stageDay();
        progress.resetCount=n;say("Restored stage start");return;
    }
    if(mode==Mode::Compare){swapTrial();return;}
    if(match.drive){race(match.drive,loc);return;}
    if(chasing()){
        auto example=std::move(guide);
        auto gates=std::move(attempt.splits);
        startTrial(attempt.selected);
        guide=std::move(example);attempt.splits=std::move(gates);
        progress.resetCount=n;
        return;
    }
    int keepFault=tireFault;
    restart(mode,loc,flying,entryKmh,int(std::round(1000.*leftCurb(car.spec.road))),launchAngle,loopKit,launchCM,car.spec.road.track,car.spec.road.track.enabled?car.spec.road.weather:runWeather);
    tireFault=keepFault;
    progress.resetCount=n;
    if(!round.active()&&!stunt.active()&&!crossing.active())say("Fresh car");
}
bool Game::canRepeatBed()const{
    return !reviewing&&mode==Mode::Free&&!match.drive&&loc==Location::Custom&&
           car.state.soil.touched&&soil::uses(car.spec.road.track);
}
bool Game::repeatBed(std::optional<int> nextCM){
    if(!canRepeatBed())return false;
    int resets=progress.resetCount+1;
    auto bed=std::make_unique<soil::Bed>(car.state.soil);
    bed->tires={};
    // A repeat uses a fresh car and preserves only the worked surface.
    restart(mode,loc,flying,entryKmh,97,0,loopKit,nextCM.value_or(launchCM),car.spec.road.track,car.spec.road.weather);
    car.state.soil=*bed;
    run.begin(car);
    progress.resetCount=resets;
    say("Fresh car on existing tracks");
    return true;
}
void Game::repair(){
    if(reviewing||blind())return;
    if(norm(car.state.v)>1){say("Stop before servicing the car");return;}
    coastingStart=false;
    car.renew(true);car.state.v=car.state.w={};
    if(mode!=Mode::Free){day={};mode=Mode::Free;}
    auto line=launchCM;
    auto kit=loopKit;auto sky=runWeather;
    freshRun();launchCM=line;runWeather=sky;
    if(car.spec.road.track.enabled)loopKit=kit;
    say("Repaired  /  new tires");
}
void Game::tow(){
    if(reviewing||blind())return;
    coastingStart=false;
    Car old=car;
    if(adjustable(car.spec.road))car.spec.road.curbHeight=setup.road.curbHeight;
    car.spec.road.layout=setup.road.layout;car.spec.road.track={};
    day={};mode=Mode::Free;loc=Location::Pits;flying=false;entryKmh=0;gear=1;
    car.station(loc);
    auto& a=car.state;
    auto& prev=old.state;
    a.clock=prev.clock+60.;
    a.lighting=prev.lighting;
    a.shell=prev.shell;a.shell.contact=a.shell.noise=a.shell.impact=0;
    relocatePanels(car,old.frame());
    auto& hit=a.shell.impactFrame;
    hit.debris={};hit.awake=0;hit.modal=hit.load=hit.pulse=0;
    for(auto& node:hit.point){node.contact=0;node.velocity={};}
    for(auto& rib:hit.hood)rib.speed=0;
    a.ev.soc=prev.ev.soc;a.ev.pack=prev.ev.pack;a.ev.coolant=prev.ev.coolant;a.ev.cut=prev.ev.cut;
    a.shell.cooler.drain(60.,a.ev.coolant,car.spec.road.air,false);
    a.ev.usedJ=prev.ev.usedJ;a.ev.recoveredJ=prev.ev.recoveredJ;
    for(int i=0;i<2;i++){
        auto& m=a.ev.motor[i];auto& r=prev.ev.motor[i];
        m.temp=r.temp;m.inverter=r.inverter;m.oil=r.oil;
    }
    for(int i=0;i<4;i++){
        auto& w=a.wheels[i];auto& r=prev.wheels[i];
        w.damage=r.damage;w.tire=r.tire;
        for(auto& b:w.tire.band)b.sx=b.sy=0;
        w.damperC=r.damperC;w.brake.rotor=r.brake.rotor;w.brake.pad=r.brake.pad;
        w.freePos=car.hub(i)+Y*side(i)*1.;w.detached=r.detached;
    }
    freshRun();say("Back in the pits  /  F to repair");
}
void Game::changeGear(int value){
    if(value&&car.speed()*value< -1.5){say("Brake to change direction");return;}
    gear=clamp(value,-1,1);
    say(gear<0?"Reverse":gear>0?"Drive":"Neutral",1.3);
}
void Game::tick(Driver raw){
    if(reviewing){replayTick();return;}
    if(practiceStart()){
        // A nonzero steering filter or a trigger in its calibrated dead
        // zone must not release a paused car. Wait for a new pedal input.
        auto direct=response;
        auto u=direct.shape(raw,gear,flags|Controls::Raw,car.speed());
        if(u.power<=.04&&u.brake<=.04&&u.park<=.1)return;
        match.staged=false;
    }
    if(mode==Mode::Free&&run.size()%Recording::interval()==0)checkpoint();
    if(raw.power>.03||raw.brake>.03||raw.park>.03||gear!=1)coastingStart=false;
    auto command=response.shape(raw,gear,coastingStart?flags|Controls::Coast:flags,car.speed());
    flags&=~Controls::buttons;
    if(tireFault&&mode==Mode::Free&&loc==Location::Straight&&car.state.tick==faultAt)
        command.flags|=Controls::failure(tireFault);
    advance(command);
}
void Game::advance(Controls u){
    if(reviewing)return;
    if(mode==Mode::Lap){
        if(progress.result.ended)return;
        if(timing.staged){
            if(u.power<=.04&&u.brake<=.04&&u.park<=.1)return;
            timing.staged=false;
        }
    }
    if(match.staged){
        if(u.power<=.04&&u.brake<=.04&&u.park<=.1)return;
        match.staged=false;
    }
    if(original(car.spec.road)||car.state.bridges.closed)resumeSite();
    if(mode==Mode::Trials){
        // Park even rolling starts on the line until the driver opens
        // the throttle. Menu time and pauses never reach the score.
        if(progress.result.ended||(!progress.running&&u.power<=.04))return;
        u.flags=attempt.goal().assists(u.flags);
    }
    if(mode==Mode::Free&&run.size()%Recording::interval()==0)checkpoint();
    run.record(car,u);
    if(!car.healthy()){restart(Mode::Free,Location::Pits);say("Simulation reset after an invalid state");return;}
    updateProgress();
    if(round.tick(car,arcade)&&!data.empty())round.persisted=arcade.save(data);
    if(stunt.tick(car,loops)&&!data.empty())stunt.persisted=loops.save(data);
    if(car.spec.road.track.enabled)passage.tick(car);
    if(crossing.tick(car,machinery)&&!data.empty())crossing.persisted=machinery.save(data);
    if(mode==Mode::Free&&!match.drive&&!lab&&!retry&&stage.practice<0){
        tarmac.update(car,summit,mountains,false,data);
        dirt.update(car,gravel,forest,true,data);
        if(stage.car){
            const auto& clock=stage.car->race.trail()?gravel:summit;
            if(stage.ended&&clock.running())stage={};
            else if(stage.update(clock,tour)&&!data.empty())stage.stored=tour.save(data);
        }
    }
    if(noticeTime>0)noticeTime-=spec::tick;
}
void Game::finish(bool valid,std::string label,double value){
    auto& p=progress;
    if(p.result.ended)return;
    p.result={true,valid,false,elapsed(p),value,std::move(label)};
    if(onDay()){
        if(valid&&day.last()){
            auto& e=calendar.entries[day.id];
            auto done=day.score(value,p.result.seconds);
            p.result.newBest=done.beats(day.id,e.best);
            if(p.result.newBest)e.best=done;
            e.session={};e.start.reset();
            day.stored=attempt.persisted=e.write(data,day.id);
        }
        return;
    }
    if(valid&&mode==Mode::Trials){
        p.result.newBest=journal.submit(attempt.selected,value,p.result.seconds);
        if(p.result.newBest){
            best=lap;best.seconds=p.result.seconds;
            if(!data.empty()&&!best.save(ghostFile()))attempt.persisted=false;
        }
        if(!data.empty()&&!journal.save(data))attempt.persisted=false;
    }
    if(drill){
        if(valid&&(best.empty()||p.result.seconds<best.seconds)){
            ghost=std::move(best);
            best=lap;best.seconds=p.result.seconds;p.result.newBest=true;
            for(auto& saved:sections)if(saved.section==timing.range){
                saved.ghost=best;saved.splits=timing.actual;break;
            }
        }
        return;
    }
    if(valid&&(mode==Mode::Lap||mode==Mode::Sprint||mode==Mode::Return)){
        if(best.empty()||p.result.seconds<best.seconds){
            if(mode==Mode::Lap)ghost=std::move(best);
            best=lap;best.seconds=p.result.seconds;p.result.newBest=true;
            if(!data.empty()&&!best.save(ghostFile()))say("Best is available for this session");
        }
    }
}
void measureDrive(Progress& p,const Car& car){
    if(p.result.ended)return;
    auto& a=car.state;
    auto pos=car.frame().p;
    double v=norm(a.v),kmh=v*3.6;
    if(!p.running&&(a.inputs.power>.04||v>.24))p.running=true;
    if(p.running){
        p.ticks++;
        p.field.sample(car);
        p.peak=max(p.peak,kmh);p.distance+=gap(pos,p.last);
        if(!p.t30&&kmh>=30)p.t30=elapsed(p);
        if(!p.t60&&kmh>=60)p.t60=elapsed(p);
        if(!p.t100&&kmh>=100)p.t100=elapsed(p);
    }
    p.last=pos;
}
void Game::updateProgress(){
    auto& p=progress;
    if(mode==Mode::Free){measureDrive(p,car);return;}
    if(p.result.ended)return;
    auto& a=car.state;
    V pos=car.frame().p;
    double v=norm(a.v),kmh=v*3.6;
    if(!p.running&&(a.inputs.power>.04||v>.24||drill)){
        p.running=true;
        if(mode==Mode::Lap&&!drill)
            timing.pass(0,{0,run.offset()+run.size()-1,run.speedAt(run.size()-1)});
    }
    if(!p.running){p.last=pos;return;}
    lap.add(car,p.ticks);
    p.ticks++;
    p.field.sample(car);
    p.peak=max(p.peak,kmh);p.distance+=gap(pos,p.last);
    if(!p.t30&&kmh>=30)p.t30=elapsed(p);
    if(!p.t60&&kmh>=60)p.t60=elapsed(p);
    if(!p.t100&&kmh>=100)p.t100=elapsed(p);
    if(v<.18)p.stopped+=spec::tick;else p.stopped=0;
    if(mode==Mode::Trials){updateTrial();p.last=pos;return;}
    if(mode==Mode::Lap){
        const auto& track=site();const auto& g=track.gates[p.gate%track.gates.size()];
        if((p.ticks+timing.phase)%10==0){
            auto projection=track.nearest(pos);
            p.course=projection.distance;
            timing.compare(p.course,p.gate,elapsed(p),car.speed(),a.inputs);
            p.off=gap(projection.p,pos)>13.5?p.off+10:0;
            if(p.off>125)finish(false,"Outside the course");
        }
        if(dot(p.last-g.p,g.along)<=0&&dot(pos-g.p,g.along)>0&&gap(pos,g.p)<13){
            timing.pass(p.gate,{p.ticks,run.offset()+run.size(),car.speed(),p.off});
            if(p.gate==timing.range.last())finish(true,drill?"Section complete":"Lap complete");
            else p.gate++;
        }
    } else if(mode==Mode::Sprint||mode==Mode::Precision){
        double x=pos.x-start(loc).p.x;
        if(abs(pos.y-start(loc).p.y)>6.7||x< -3)finish(false,"Left the lane");
        if(mode==Mode::Sprint&&x>=400)finish(true,"400 m complete",kmh);
        if(mode==Mode::Precision){
            double e=x+spec::nose-400;
            if(p.peak>=80)p.entered=true;
            if(e>25)finish(false,"Past the stop box",e);
            if(p.stopped>.61&&x>30)finish(p.entered&&abs(e)<=2.5,p.entered?(abs(e)<=2.5?"On target":"Outside the box"):"Reach 80 km/h first",e);
        }
    } else if(mode==Mode::Return){
        p.struck|=abs(a.wheels[0].damage.tie)>.0005;
        if(pos.x>1132&&!p.struck)finish(false,"Missed the curb");
        if(a.ev.cut)finish(false,"Drive disabled");
        if(abs(pos.y-390)>22)finish(false,"Outside the service road");
        if(pos.x>1562)finish(false,"Past the pits");
        if(p.struck&&p.stopped>.5&&abs(pos.x-1550)<8&&abs(pos.y-390)<4.5)finish(true,"Back in the pits");
    } else if(mode==Mode::Compare){
        if(p.distance>=50){driverOffsets[comparison]=pos.y-start(loc).p.y;finish(true,"50 m complete",driverOffsets[comparison]);}
    }
    p.last=pos;
}
void Game::say(std::string text,double duration){notice=std::move(text);noticeTime=duration;}
std::optional<Game::Opponent> Game::opponent()const{
    if(mode!=Mode::Free||!ghostOn||reviewing||lab||match.drive||retry||studying())return {};
    auto& t=gravel.running()?gravel:summit;
    if(!t.running())return {};
    if(!stage.ended&&stage.matches(t))
        return Opponent{stage.car->line,t.seconds-stage.delta,t.seconds,true};
    auto& race=t.trail?dirt:tarmac;
    if(!race.available)return {};
    return Opponent{race.personal,race.samePoint(t),t.seconds,false};
}
std::optional<alpine::Picture> Game::mountainGhost()const{
    if(auto race=opponent())return race->view();
    return {};
}
std::optional<PoseSample> Game::reference()const{
    if(lab)return {};
    if(studying()){if(study->ghost)return study->reference();return {};}
    if(!ghostOn||blind()||(!reviewing&&progress.result.ended))return {};
    if(match.drive){
        int k=savedTick();
        if(k<0||k>match.drive->size()||match.staged)return {};
        auto target=match.drive->poseAt(k);
        // Keep the driver's view clear when both cars coincide.
        if(norm(target.pose.p-shown().frame().p)<.33)return {};
        return target;
    }
    if(auto p=mountainGhost()){
        if(gap(p->car.pose.p,car.frame().p)<.33)return {};
        return p->car;
    }
    const Ghost& g=mode==Mode::Compare||chasing()?guide:mode==Mode::Lap&&progress.result.newBest?ghost:best;
    if(g.empty())return {};
    int k=reviewing?playHead:progress.ticks;
    if(mode==Mode::Lap){
        auto launch=timing.actual[timing.range.first];
        if(!launch.reached())return {};
        if(reviewing)k+=run.offset()-launch.position;
        // A lap ghost starts after the first command. Keep parked
        // time and a discarded replay prefix out of its clock.
        k--;
    }
    double t=k*spec::tick;
    if(t>g.seconds+.1||t<.12)return {};
    auto other=g.at(t);
    if((mode==Mode::Lap||chasing())&&gap(other.pose.p,shown().frame().p)<.33)return {};
    return other;
}
void Game::revealComparison(){
    if(mode!=Mode::Compare)return;
    reveal=true;ghostOn=true;
    if(!study)study=std::make_unique<Comparison>(*experiment);
    say(order?"Bent front-left tie rod":"Intact steering",4.);
}
void Game::swapTrial(){
    if(mode!=Mode::Compare)return;
    order=!order;comparison^=1;
    car=matchCar(*experiment,order?Match::Damage:Match::Clean,start(loc).p,true);
    gear=0;guide={};
    Car other=matchCar(*experiment,order?Match::Clean:Match::Damage,start(loc).p,true);
    Controls u;u.gear=0;
    for(int i=0;i<3000;i++){guide.add(other,i);other.step(u);}
    freshRun();if(reveal)revealComparison();
}
void Game::review(bool toggle){
    if(!toggle){reviewing=playing=false;return;}
    if(run.size()<2){say("Drive a little further to record a replay");return;}
    reviewing=playing=true;playback=1;
    seek(max(0,run.size()-6500));
}
void Game::seek(int k){
    playHead=clamp(k,0,run.size());run.seek(replay,playHead);
    if(playHead==run.size())playing=false;
}
void Game::replayTick(){
    if(reviewing&&playing&&playHead<run.size()){
        run.play(replay,playHead++);
        if(playHead>=run.size())playing=false;
    }
}
void Game::resumeFromHere(){
    if(!reviewing)return;
    // A gate may already be behind us, a pin back upright or a ball
    // rolling back from its longest shot. Keep the actual approach so
    // saving a branch and loading it can reconstruct the same history.
    if(replay.spec.road.track.objects&&mode==Mode::Free&&playHead>0&&!marks.empty()){
        const int boundary=run.offset()+playHead;
        if(playHead<run.size()){
            RetrySource source{run.fileSnapshot(),marks,0};
            auto at=source.solve(playHead);
            if(!at||at->car.hash()!=replay.hash()){say("Could not resume this lane");return;}
            at->prefix.copyTracks(run,at->car.state.tick);
            run=std::move(at->prefix);
            passage=at->mark.passage;progress=at->mark.progress;
            while(!marks.empty()&&marks.back().index>=boundary)marks.pop_back();
        }
        car=replay;gear=car.state.inputs.gear;
        coastingStart=bool(car.state.inputs.flags&Controls::Coast);
        response.clear();response.steer=car.state.inputs.steer;
        response.gas=car.state.inputs.power;response.brake=car.state.inputs.brake;
        if(retry){retry.reset();match={};}
        summit={};gravel={};stage={};
        playing=reviewing=false;playHead=0;
        say("Driving from replay");return;
    }
    auto previous=match;
    previous.offset=savedTick();
    coastingStart=false;best={};guide={};car=replay;gear=car.state.inputs.gear;
    day={};mode=Mode::Free;
    if(original(car.spec.road)||car.state.bridges.closed)resumeSite();
    else{
        auto kit=loopKit;
        auto line=launchCM;
        freshRun();
        if(approachLine::available(loc))launchCM=line;
        if(car.spec.road.track.enabled)loopKit=kit;
        if(previous.drive)match=previous;
        say("Driving from replay");
    }
}
library::Label Game::label()const{
    auto u=run.applied(run.firstDrive());
    return {loc,mode==Mode::Trials?attempt.selected:-1,u.flags&~Controls::buttons,u.gear};
}
bool Game::save(){
    bool ok=library::store(run,label(),data,0);
    say(ok?"Drive saved":"Could not save drive");return ok;
}
bool Game::hasSave()const{
    std::error_code e;return !data.empty()&&fs::is_regular_file(saveFile(),e);
}
bool Game::load(){
    if(!hasSave()||!loadSlot(saveFile())){say("No compatible saved drive");return false;}
    return true;
}
bool Game::loadSlot(const fs::path& path,library::Progress* job){
    library::Slot entry;
    // Rebuild the instruments during the existing integrity pass. Nothing
    // touches the live session until the final state has verified.
    std::deque<HistoryMark> saved;
    Progress meters;builder::Pass lane;
    auto read=[&](const Car& c,int n){
        if(!n){
            meters.last=c.frame().p;
            if(c.spec.road.track.enabled)lane.position=meters.last.x+spec::base*.5-builder::begin;
        }else{
            measureDrive(meters,c);
            if(c.spec.road.track.enabled)lane.tick(c);
        }
        if(!(n%Recording::interval()))
            saved.push_back({n,meters,lane,bool(c.state.inputs.flags&Controls::Coast)});
    };
    if(!run.load(path,job,&entry,read))return false;
    restore(entry);
    if(run.size()&&!saved.empty())saved.front().coast=run.applied(0).flags&Controls::Coast;
    marks=std::move(saved);passage=lane;progress=meters;
    return true;
}
void Game::restore(const library::Slot& entry){
    tireFault=0;
    retry.reset();marks.clear();
    drill.reset();timing={};sections.clear();
    round={};launchAngle=launchCM=0;stunt={};crossing={};summit={};gravel={};stage={};passage={};loopKit.reset();
    coastingStart=false;run.seek(car,run.size());if(!car.spec.road.track.enabled)setup=car.spec;
    setup.road.contactLaw=1;
    if(adjustable(setup.road)){setup.road.layout=Fixture::Site;setup.road.curbHeight=curbStock;}
    if(trackside(setup.road)||apronOnly(setup.road)||fixedStacks(setup.road)||surveyShift(setup.road.layout)!=0)setup.road.layout=curbFree(setup.road)?Fixture::KerbFree:Fixture::Site;
    if(original(setup.road))setup.road.layout=testSite(setup.road)?Fixture::Site:Fixture::KerbFree;
    gear=car.state.inputs.gear;flags=car.state.inputs.flags&~Controls::buttons;
    if(entry.status==library::Slot::Recorded)loc=entry.info.label.loc;
    else{
        V at=run.poseAt(0).pose.p;
        loc=Location::Loop;
        for(int i=1;i<int(Location::Count);i++)
            if(gap(at,start(Location(i)).p)<gap(at,start(loc).p))loc=Location(i);
    }
    entryKmh=0;reviewing=playing=flying=false;progress={};progress.last=car.frame().p;
    day={};mode=Mode::Free;match={};best={};guide={};lap={};study.reset();lab.reset();
    if(car.spec.road.track.enabled){
        loc=Location::Custom;
        auto p=run.poseAt(0);
        if(abs(p.pose.p.x-builder::startPoint.x)<.1||
           (rollers::stand(car.spec.road.track)&&abs(p.pose.p.x-rollerStart)<.1)){
            auto cm=int(std::round((p.pose.p.y-builder::center)*20.))*5;
            launchCM=approachLine::normalize(loc,cm);
            entryKmh=clamp(int(std::round(p.velocity*3.6)),0,200);
            flying=entryKmh>0;
        }
        loopKit=car.spec.load.kit;
    }else if(!run.initial().tick&&approachLine::available(loc)&&entry.info.label.trial<0){
        auto pos=run.poseAt(0);auto& at=start(loc);
        int cm=approachLine::normalize(loc,int(std::round(100.*dot(pos.pose.p-at.p,left(heading(at.yaw))))));
        if(gap(pos.pose.p,approachLine::approach(loc,cm).p)<.06){
            launchCM=cm;
            flying=pos.velocity>.05;
            entryKmh=abs(pos.velocity-at.flying)<.00001?0:clamp(int(std::round(pos.velocity*3.6)),0,200);
        }
    }
    response.clear();playHead=0;say("Saved drive restored");
}
void Game::race(std::shared_ptr<const Recording> drive,Location station){
    if(!drive||drive->size()<2)return;
    const int tick=drive->firstDrive();
    drive->seek(car,tick);
    if(!car.spec.road.track.enabled)setup=car.spec;
    setup.road.contactLaw=1;
    if(adjustable(setup.road)){setup.road.layout=Fixture::Site;setup.road.curbHeight=curbStock;}
    if(trackside(setup.road)||apronOnly(setup.road)||fixedStacks(setup.road)||surveyShift(setup.road.layout)!=0)setup.road.layout=curbFree(setup.road)?Fixture::KerbFree:Fixture::Site;
    gear=drive->applied(tick).gear;loc=station;entryKmh=0;
    if(original(car.spec.road)||car.state.bridges.closed){
        // A recent obstacle may now occupy the start of an older run.
        // Fall back to the same recovery as ordinary replay takeover.
        reviewing=false;auto here=car.frame().p;
        resumeSite();
        if(gap(here,car.frame().p)>.01)return;
    }
    coastingStart=flying=abs(car.speed())>.24;
    day={};mode=Mode::Free;best={};guide={};lab.reset();study.reset();
    freshRun();
    if(car.spec.road.track.enabled){loc=Location::Custom;loopKit=car.spec.load.kit;}
    match={std::move(drive),tick,true};ghostOn=true;
    noticeTime=0;
}
bool Game::exportData(){
    bool ok=!data.empty()&&run.writeCSV(data/"telemetry.csv");
    say(ok?"Saved telemetry.csv":"Could not write telemetry");return ok;
}
V Game::nextTarget()const{
    if(mode==Mode::Trials)return attempt.target().at;
    if(mode==Mode::Precision||mode==Mode::Sprint)return {520,1060};
    if(mode==Mode::Return)return progress.struck?V{1550,390}:V{1126,390};
    if(mode==Mode::Compare)return start(loc).p+X*50;
    return site().gates[progress.gate%site().gates.size()].p;
}
Driver follow(const Car& c,double target){
    // Reference driver for run-throughs. Only sends pedals and handwheel input.
    auto& track=site();V p=c.frame().p;
    auto r=track.nearest(p);
    double v=max(0.,c.speed());
    auto look=track.at(r.distance+6+.45*v);
    V local=c.frame().local(look.p+Z*p.z);
    double curvature=2*local.y/max(12.,norm2(local.flat()));
    double desired=target;
    for(double d=0;d<150;d+=7.5){
        auto a=track.at(r.distance+d-8),b=track.at(r.distance+d+8);
        double k=abs(wrap(angle(b.tangent)-angle(a.tangent)))/16;
        desired=min(desired,sqrt(4.5/max(.0005,k)+2*min(4.1,3.8)*max(0.,d-8.)));
    }
    double steer=std::atan((spec::base+.0029*v*v)*curvature)/.54;
    double speedError=desired-v;
    return {clamp(steer,-1.,1.),sat(.117+.148*speedError),sat(-.154*speedError-.05),0,true};
}
}
