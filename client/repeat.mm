#include "pilot.hpp"
#include "repeat.hpp"
#include "guide.hpp"
#include "weather.hpp"
#include "tirelab.hpp"
#include "draw.hpp"
namespace pg::art {
using namespace ui;
namespace v=variation;
std::string Experiment::value(v::Factor f,double x){
    auto& d=v::dial(f);
    if(v::timing(f))return x?fmt("%.0f ms %s",abs(x),x<0.?"earlier":"later"):"As driven";
    if(f==v::LaneShape)return v::laneChoices[clamp(int(x),0,int(v::laneChoices.size()-1))];
    if(f==v::TireStacks)return x>.5?"Strapped":"Fixed";
    if(f==v::LineOffset&&abs(x)==approachLine::dockPost)return x>0?"Left stack":"Right stack";
    if(f==v::LineOffset)return x==0.?"Centered":fmt("%.0f cm %s",abs(x),x>0?"left":"right");
    if(f==v::Puncture){
        int n=int(x);
        if(n<1||n>8)return "Unchanged";
        return fmt("%s   %s",wheelName(Controls::damagedCorner(n)),n>4?"Slow leak":"Rapid loss");
    }
    if(f==v::Fitment){
        auto t=TireSet::at(int(x));
        if(t.matched())return rubber::name(t.front);
        return fmt("%s / %s",rubber::name(t.front),rubber::name(t.rear));
    }
    if(f==v::Conditions)return weather::name(Weather(int(x)));
    if(f==v::DriveUnits)return DriveKit::name(Motors(int(x)));
    if(f==v::LimitedSlip)return DriveKit::name(Clutches(int(x)));
    if(f==v::Hardware)return Suspension::tune(Package(int(x))).name;
    if(d.switchable())return x>.5?"On":"Off";
    int digits=abs(std::round(x)-x)>.01?1:0;
    return fmt("%.*f%s%s",digits,x,d.units[0]=='%'?"":" ",d.units);
}
namespace {
int stoppingTicks(Weather original,const v::Request& request){
    auto duration=[](Weather w){return w==Weather::Frost?24000:w==Weather::Snow?13000:7500;};
    int steps=duration(original);
    if(request.factor==v::Conditions)steps=max(steps,duration(Weather(int(request.value))));
    return steps;
}
}
void ExperimentJob::perform(){
    try{
        if(!original)original=std::make_shared<Game>();
        if(tireTest>=0){
            auto& g=*original;g.setup=*stopTest;g.flags=Controls::Raw|Controls::Coast;
            const auto& test=rubber::trials[tireTest];
            test.stage(g);
            progress.total=test.steps;
            for(int i=0;i<test.steps&&progress.next(i);i++)g.tick(test.drive(i));
            if(!progress.cancel.load()){
                source.read(g.run,g.label());
                if(test.fault)source.event=Game::faultAt;
                inputs=std::shared_ptr<const Recording>(original,&g.run);
            }
        }else if(launchTest){
            // A fresh start on identical ground. Both variants replay the
            // exact same accelerator position with all driver aids enabled.
            auto& g=*original;g.setup=*launchTest;
            g.setup.road.weather=Weather::Clear;
            g.flags=Controls::Raw;
            const bool split=request.factor==v::LimitedSlip;
            g.restart(Mode::Free,split?Location::SplitGrade:Location::Straight);
            const int steps=split?2000:3000;
            progress.total=steps;
            for(int i=0;i<steps&&progress.next(i);i++)
                g.tick({0.,split?.35:1.,0.,0.,true});
            if(!progress.cancel.load()){
                source.read(g.run,g.label());
                inputs=std::shared_ptr<const Recording>(original,&g.run);
            }
        }else if(stopTest){
            // A fixed command schedule for both cars. The longer frozen
            // runs can continue braking for a full 47 seconds.
            auto& g=*original;
            g.setup=*stopTest;g.flags=Controls::Raw|Controls::Coast;
            g.restart(Mode::Free,Location::Straight,true,100);
            int steps=stoppingTicks(g.setup.road.weather,request);
            progress.total=steps;
            for(int i=0;i<steps;++i){
                if(!progress.next(i))break;
                Driver u{};u.analog=true;u.brake=i>=500?1.:0.;
                g.tick(u);
            }
            if(!progress.cancel.load()){
                source.read(g.run,g.label());
                inputs=std::shared_ptr<const Recording>(original,&g.run);
            }
        }else if(example>=0){
            // Recreate the full guide clip at its native rate. Opening it
            // during the first frame must yield the same comparison as
            // opening it just before the demonstration loops.
            auto& g=original;
            auto& lesson=guide::motion[example];
            guide::startExample(*g,example);
            int steps=int(lesson.seconds/spec::tick+1.e-8);
            guide::advance(*g,lesson,steps,&progress);
            if(!progress.cancel.load()){
                auto at=guide::launchPoint(example);
                source.read(g->run,g->label(),example>=guide::special?nullptr:&at);
                inputs=std::shared_ptr<const Recording>(original,&g->run);
            }
        }
        experiment=std::make_unique<Game>();
        if(inputs)status=v::run(source,request,*inputs,experiment->run,result,progress);
        if(status==v::Status::Ready&&!progress.cancel.load()){
            auto& g=*experiment;
            if(tireTest>=0&&rubber::trials[tireTest].lock&&request.factor==v::ABS){
                // Focus the comparison on the physical casing sector,
                // leaving ordinary ABS experiments on wheel speed.
                result.focus={telemetry::FlatSpots};
                for(int i=1;i<=g.run.size();i++)result.focus.compare(*inputs,g.run,i);
            }
            g.run.seek(g.car,g.run.size());
            g.match={inputs,-g.run.offset(),false};g.ghostOn=true;
            if(g.car.hash()!=result.modified){status=v::Status::Mismatch;}
            else{
                g.reviewing=true;g.playing=false;
                g.playback=result.focus.group==telemetry::Strike?.125:(result.focus.group==telemetry::Toe||result.focus.group==telemetry::Heading)?.25:1.;
                const bool squeeze=request.factor==v::TargetMass;
                const int start=squeeze&&result.a.squeezePeak?result.a.squeezePeak:firstKnock()?firstKnock():result.focus.tick;
                if(squeeze)g.playback=.125;
                if(firstKnock()||(request.factor==v::LaneShape&&request.value>=v::lockPlates))g.playback=.25;
                // Start both cars at the last intact state. The graph
                // still locates peak pressure separation on demand.
                if(request.factor==v::Puncture)g.playback=.5;
                if(v::timing(request.factor))g.playback=.25;
                g.seek(request.factor==v::Puncture?source.event:start);
                g.loc=original->loc;
                original->reviewing=true;original->playing=false;original->ghostOn=false;
                original->seek(g.playHead);
            }
        }
    }catch(const std::exception&){status=v::Status::Invalid;}
    if(progress.cancel.load())status=v::Status::Cancelled;
    done.store(true,std::memory_order_release);ended.set_value();
}
void Experiment::finish(){
    if(!job)return;
    job->progress.cancel=true;
    job->finished.wait();
    job.reset();
}
void Experiment::select(int index){
    if(running()||pendingLesson()||index<0||index>=v::Count)return;
    auto f=v::Factor(index);
    if(!source.available(f))return;
    if(f!=request.factor||!source.different(f,request.value)){
        job.reset();tab=0;error.clear();
        source.timingFrom=0;
        request={f,source.suggested(f)};
    }
}
std::string Experiment::setting()const{
    return std::string(v::dial(request.factor).name)+"   "+value(request.factor,request.value);
}
void Experiment::open(Pilot& p){
    auto& g=p.game;
    if(p.screen!=Screen::Replay||g.run.size()<2||g.blind())return;
    if(watching()){returnToTest(p);return;}
    if(p.shelf.busy()){p.notify("Finish the current file first");return;}
    g.playing=false;keepHUD=p.hideHUD;p.hideHUD=false;
    guideIndex=weatherRow=driveRow=-1;sample.reset();location=g.loc;
    source.read(g.run,g.label(),nullptr,g.playHead);
    commands.group=telemetry::Input;commands.scan(g.run,1,g.run.size());
    job.reset();tab=0;error.clear();
    v::Factor f=v::TC;
    if(g.loc==Location::Split||g.loc==Location::Wet)f=v::ABS;
    if(source.fresh){
        if(g.car.state.shell.impactFrame.hit())f=v::Strength;
        if(g.loc==Location::Rollers||g.loc==Location::Articulation||g.loc==Location::Garden||g.loc==Location::Ruts)f=v::Dampers;
        if(g.loc==Location::Gap||g.loc==Location::Flight||g.loc==Location::IceGrade)f=v::EntrySpeed;
    }
    if(g.loc==Location::Straight&&source.available(v::Conditions)){
        if(g.car.spec.road.weather==Weather::Downpour&&source.fresh)f=v::TreadDepth;
        else if(g.car.spec.road.weather!=Weather::Clear||source.first.brake>.1)f=v::Conditions;
    }
    if(source.available(v::LineOffset)&&(source.offsetCM||g.loc==Location::SplitGrade))f=v::LineOffset;
    if(source.available(v::LaneShape))f=v::LaneShape;
    if(source.curb)f=v::Curb;
    if(source.decks)f=v::Metering;
    if(source.stacks)f=v::TireStacks;
    if(source.available(v::TargetMass))f=v::TargetMass;
    if(f==v::TargetMass&&fans()&&source.available(v::LaneShape))f=v::LaneShape;
    if(source.available(v::Fitment)&&(g.loc==Location::IceGrade||g.loc==Location::SnowGrade||
        g.loc==Location::ShaleGrade||alpine::contains(g.loc)))f=v::Fitment;
    request={f,source.suggested(f)};
    p.noticeLeft=0;
    p.enter(Screen::Repeat);
}
void Experiment::fromGuide(Pilot& p){
    if(!guide::preview(p)||watching()||running())return;
    if(p.shelf.busy()){p.notify("Finish the current file first");return;}
    static constexpr v::Request examples[]={
        {v::ABS,0},{v::EntrySpeed,60},{v::Grip,75},{v::TC,1},{v::EntrySpeed,85},{v::Strength,80},
        {v::Dampers,65},{v::EntrySpeed,40},{v::ABS,0},{v::Ballast,150},{v::Pressure,220},{v::EntrySpeed,40},
        {v::LineOffset,0},{v::TreadDepth,1.6},{v::EntrySpeed,54},{v::EntrySpeed,132},{v::Metering,50},{v::EntrySpeed,84}
    };
    static_assert(std::size(examples)==std::size(guide::motion));
    driveRow=weatherRow=-1;
    guideIndex=(p.guidePage-1)*guide::rows+clamp(p.cursor,0,guide::rows-1);
    location=guide::area(guideIndex);returnTo=p.origin;
    sample.reset();job.reset();error.clear();source={};
    request=examples[guideIndex];
    keepHUD=p.hideHUD;p.hideHUD=false;p.noticeLeft=0.;
    p.enter(Screen::Repeat);
    start(p);
}
void Experiment::fromDriveline(Pilot& p){
    if(!p.drivetrainRow()||watching()||running())return;
    if(p.shelf.busy()){p.notify("Finish the current file first");return;}
    driveRow=p.cursor;weatherRow=guideIndex=-1;
    const auto kit=p.game.setup.load.drive;
    location=driveRow==Pilot::MotorsRow?Location::Straight:Location::SplitGrade;
    returnTo=p.origin;
    sample.reset();job.reset();error.clear();source={};
    if(driveRow==Pilot::MotorsRow)request={v::DriveUnits,kit.motors()==Motors::Both?1.:0.};
    else request={v::LimitedSlip,kit.clutches()==Clutches::Open?1.:0.};
    keepHUD=p.hideHUD;p.hideHUD=false;p.noticeLeft=0.;
    p.enter(Screen::Repeat);
    start(p);
}
void Experiment::fromTires(Pilot& p){
    if(!p.workshop.open||watching()||running())return;
    if(p.shelf.busy()){p.notify("Finish the current file first");return;}
    weatherRow=Pilot::TireRow;driveRow=guideIndex=-1;
    const auto& test=rubber::trials[p.workshop.trial];
    location=test.place;returnTo=p.origin;
    sample.reset();job.reset();error.clear();source={};
    request=test.lock?v::Request{v::ABS,0.}:
        test.fault?v::Request{v::Puncture,double(test.fault)}:
        v::Request{v::Fitment,double(test.versus(p.game.setup.load.tires).index())};
    keepHUD=p.hideHUD;p.hideHUD=false;p.noticeLeft=0.;
    p.enter(Screen::Repeat);
    start(p);
}
void Experiment::fromWeather(Pilot& p){
    if(!p.waterRow()||watching()||running())return;
    if(p.shelf.busy()){p.notify("Finish the current file first");return;}
    weatherRow=p.cursor;driveRow=guideIndex=-1;
    location=Location::Straight;returnTo=p.origin;
    sample.reset();job.reset();error.clear();source={};
    const auto& s=p.game.setup;
    if(weatherRow==Pilot::WeatherRow)request={v::Conditions,s.road.weather==Weather::Clear?2.:0.};
    else request={v::TreadDepth,s.load.worn?7.1:1.6};
    keepHUD=p.hideHUD;p.hideHUD=false;p.noticeLeft=0.;
    p.enter(Screen::Repeat);
    start(p);
}
void Experiment::leave(Pilot& p){
    job.reset();sample.reset();p.hideHUD=keepHUD;
    if(driveRow>=0){
        int index=driveRow;driveRow=-1;
        p.enter(Screen::Settings,index);p.page=1;p.origin=returnTo;
    }else if(weatherRow>=0){
        int index=weatherRow;weatherRow=-1;
        p.enter(Screen::Settings,index);p.page=0;p.origin=returnTo;
        p.workshop.open=index==Pilot::TireRow;
    }else if(guideIndex>=0){
        int index=guideIndex;guideIndex=-1;
        p.enter(Screen::Help,index%guide::rows);p.guidePage=index/guide::rows+1;p.origin=returnTo;
    }else p.enter(Screen::Replay);
}
void Experiment::watch(Pilot& p){
    if(watching()||!ready()||!job->experiment)return;
    p.game.playing=false;
    parked=std::make_unique<Game>(std::move(p.game));
    sourcePlot=std::move(p.plot);
    p.game=std::move(*job->experiment);job->experiment.reset();
    p.game.loc=location;p.game.data=parked->data;
    p.game.flags=parked->flags;p.game.response=parked->response;p.game.setup=parked->setup;
    p.hideHUD=false;p.noticeLeft=0.;
    job->original->loc=location;
    split=true;p.game.ghostOn=true;
    sync(p.game.playHead);
    p.enter(Screen::Replay);
    p.plot={};p.comparisonPlot={};
    auto& focus=job->result.focus;
    p.plot.group=focus.group;
    p.plot.solo=(focus.group==telemetry::Squeeze||focus.group==telemetry::WheelDrive)?-1:focus.channel;p.plot.open=!job->firstKnock();p.plot.aim();
    if(focus.group==telemetry::FlatSpots){
        p.plot.distance=.315;p.plot.pitch=.115;
    }
    if(request.factor==v::Puncture){
        p.plot.solo=Controls::damagedCorner(int(request.value));p.plot.aim();
        p.plot.distance=.315;p.plot.pitch=.115;
    }
    if(focus.difference>0.){
        // Peak separation may lie at either end of the changed interval.
        // Leave room on both sides to see the two inputs arrive.
        if(v::timing(request.factor)){
            double delay=abs(request.value);
            p.plot.zoom=delay<=70?3:delay<=450?2:1;
        }else if(request.factor==v::LaneShape&&v::changePlates(request.value))p.plot.zoom=3;
        else if(focus.group==telemetry::BeltSpeed||focus.group==telemetry::WindForce)p.plot.zoom=1;
        else if(focus.group==telemetry::FloorSpeed&&p.game.run.size()>500)p.plot.zoom=2;
        else if((focus.group==telemetry::Strike||focus.group==telemetry::Squeeze)&&p.game.run.size()>100)p.plot.zoom=3;
        else if((focus.group==telemetry::Toe||focus.group==telemetry::Heading)&&p.game.run.size()>500)p.plot.zoom=2;
        else if(p.game.run.size()>5000)p.plot.zoom=1;
    }
}
void Experiment::sync(int t){
    auto& a=*job->original;
    if(t<a.playHead||t-a.playHead>32)a.seek(t);
    else while(a.playHead<t)a.run.play(a.replay,a.playHead++);
}
void Experiment::cycle(Pilot& p){
    if(!watching()||p.screen!=Screen::Replay)return;
    auto& g=p.game;
    if(split){split=false;g.ghostOn=true;}
    else if(g.ghostOn)g.ghostOn=false;
    else{split=true;g.ghostOn=true;p.plot.inspect=true;sync(g.playHead);}
    p.rig.cut=true;
    p.notify(split?"Side by side":g.ghostOn?"Original as ghost":"Test car only");
}
void Experiment::returnToTest(Pilot& p){
    if(!watching())return;
    p.game.playing=false;
    split=false;
    job->experiment=std::make_unique<Game>(std::move(p.game));
    p.game=std::move(*parked);parked.reset();
    p.plot=std::move(sourcePlot);p.plot.dirty=true;p.comparisonPlot.reset();
    p.hideHUD=false;p.noticeLeft=0;
    p.enter(Screen::Repeat);
}
void Experiment::update(Pilot& p){
    if(!job||running())return;
    auto status=job->status;
    if(status==v::Status::Ready&&!job->progress.cancel.load()){
        if(pendingLesson()||(job->stopTest&&sample!=job->inputs)){
            source=job->source;sample=job->inputs;
            commands.group=telemetry::Input;commands.scan(*sample,1,sample->size());
            p.lastMenu=-1;p.hits.clear();
        }
        return;
    }
    if(pendingLesson()){
        bool failure=status!=v::Status::Cancelled&&!job->progress.cancel.load();
        leave(p);
        if(failure)p.notify("Could not compare this example");
        return;
    }
    if(status==v::Status::Mismatch)error="The original replay did not match. Kept the original.";
    else if(status!=v::Status::Cancelled&&!job->progress.cancel.load())
        error="Could not finish this test. Try another setting.";
    job.reset();p.lastMenu=-1;p.hits.clear();
}
void Experiment::key(Pilot& p,Key k){
    if(k==Key::Back||k==Key::Replay||k==Key::W){
        if(running()){job->progress.cancel=true;return;}
        leave(p);return;
    }
    if(running()||pendingLesson())return;
    if(v::timing(request.factor)){
        if(k==Key::Space){
            if(!source.timingFrom&&(source.event<=0||source.lastChange(request.factor)<=source.event)){
                error="Move the cursor before a change in this input.";
                return;
            }
            source.timingFrom=source.timingFrom?0:source.event;
            job.reset();tab=0;error.clear();p.hits.clear();return;
        }
        if(k==Key::FrameBack||k==Key::FrameNext){
            const auto& d=v::dial(request.factor);
            double x=clamp(request.value+(k==Key::FrameBack?-2.:2.),d.lo,d.hi);
            if(x!=request.value){request.value=x;job.reset();tab=0;error.clear();p.hits.clear();}
            return;
        }
    }
    if(k==Key::Up||k==Key::Down){
        int i=int(request.factor);
        do{i=wrapI(i+(k==Key::Down?1:-1),v::Count);}while(!source.available(v::Factor(i)));
        select(i);
        return;
    }
    if(k==Key::Left||k==Key::Right||k==Key::Reset){
        auto f=request.factor;
        auto& d=v::dial(f);
        double x=k==Key::Reset?source.suggested(f):d.switchable()?1.-request.value:
            f==v::LineOffset?approachLine::normalize(source.lane,int(request.value)+approachLine::increment(source.lane)*(k==Key::Left?1:-1)):
            f==v::TireStacks?1.-request.value:
            f==v::Curb?curbStep(int(request.value),k==Key::Right?1:-1):
            clamp(request.value+d.step*(k==Key::Right?1.:-1.),d.lo,d.hi);
        if(f==v::LaneShape&&k!=Key::Reset){
            // Omit edits that leave this layout identical, including flat
            // sections and symmetric tracks. Every course can change.
            int step=k==Key::Left?-1:1;
            for(int i=1;i<=int(v::laneChoices.size());i++){
                auto next=wrapI(int(request.value)+i*step,int(v::laneChoices.size()));
                if(source.different(f,next)){x=next;break;}
            }
        }
        if(x!=request.value){request.value=x;job.reset();tab=0;error.clear();}
        return;
    }
    if(ready()&&(k==Key::Strip||k==Key::PaintPlus||k==Key::PaintMinus)){
        tab=wrapI(tab+(k==Key::PaintMinus?-1:1),pages());return;
    }
    if(k!=Key::Accept)return;
    if(ready()){watch(p);return;}
    if(!source.different(request.factor,request.value)){
        error="Choose a different value.";return;
    }
    start(p);
}
void Experiment::start(Pilot& p){
    error.clear();
    using enum v::Factor;
    switch(request.factor){
    case Puncture:case DriveUnits:case LimitedSlip:tab=pages()-1;break;
    case ABS:tab=weatherRow==Pilot::TireRow?pages()-1:4;break;
    case Fitment:
        tab=weatherRow==Pilot::TireRow&&!rubber::trials[p.workshop.trial].climb()?4:0;
        break;
    case SteerTime:case PedalTime:
        tab=source.plates()?platePage():request.factor==SteerTime?1:4;
        break;
    case TC:case ESC:case Grip:case Wind:case Pressure:tab=1;break;
    case Hardware:case Height:case Springs:case Dampers:case Ballast:case EntrySpeed:tab=2;break;
    case Strength:tab=3;break;
    case LineOffset:
        tab=location==Location::SplitGrade?1:location==Location::Split?4:
            location==Location::Pole||location==Location::Target||location==Location::Offset||
            location==Location::EdgeRight||location==Location::EdgeLeft?3:
            location==Location::Wet||location==Location::Straight?6:2;
        break;
    case LaneShape:
        if(fans()&&v::changeFans(request.value))tab=windPage();
        else if(source.plates()&&v::changePlates(request.value))tab=platePage();
        else if(source.belts()&&request.value>=v::lockBelts&&request.value<=v::heavyBelts)tab=beltPage();
        else if(objects()&&(request.value>=v::clearProps||!source.soft))tab=7+int(source.decks)+int(source.soft);
        else if(source.soft)tab=7+int(source.decks);
        else tab=request.value>=14.||(request.value>=3.&&request.value<=5.)?1:2;
        break;
    case Metering:tab=7;break;
    case TireStacks:tab=pages()-1-int(source.target>=0);break;
    case TargetMass:tab=pages()-1;break;
    case Curb:tab=5;break;
    case Conditions:case TreadDepth:tab=6;break;
    default:tab=0;
    }
    auto work=std::make_shared<ExperimentJob>();
    // Extending a generated braking exercise is safe when a second
    // comparison now needs longer to stop. A user's own recording is
    // never extended, even if the second car is still moving at the end.
    auto base=weatherRow==Pilot::TreadRow?Weather::Downpour:p.game.setup.road.weather;
    if(weatherRow==Pilot::TireRow&&!sample){
        work->tireTest=p.workshop.trial;
        work->stopTest=p.game.setup;
    }else if(driveRow>=0&&!sample)work->launchTest=p.game.setup;
    else if(weatherRow>=0&&weatherRow!=Pilot::TireRow&&(!sample||sample->size()<stoppingTicks(base,request))){
        work->stopTest=p.game.setup;
        work->stopTest->road.weather=base;
    }else if(pendingLesson())work->example=guideIndex;
    else{
        // Share the immutable blocks and retain the original surface trails.
        // The aliasing pointer keeps the baseline alive for paired CSV export.
        work->original=std::make_shared<Game>();
        work->original->run=sample?*sample:p.game.run;
        work->inputs=std::shared_ptr<const Recording>(work->original,&work->original->run);
    }
    work->source=source;work->request=request;
    job=work;
    if(!p.asynchronous){work->perform();update(p);return;}
    NSThread* worker=[[NSThread alloc]initWithBlock:^{@autoreleasepool{work->perform();}}];
    worker.name=@"Replay experiment";
    worker.stackSize=8*1024*1024;
    worker.qualityOfService=NSQualityOfServiceUserInitiated;
    [worker start];
}
} // namespace pg::art
