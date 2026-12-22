#include "pilot.hpp"
#include "draw.hpp"
#include "playground.hpp"
#include "highloop.hpp"
#include "works_view.hpp"
#include <mutex>


namespace pg::art {
using K=Key;
using A=coach::Action;
struct GoldView::Job {
    struct Clip {std::shared_ptr<Recording> run;coach::Notes notes;std::vector<double> travel;};
    std::atomic<bool> cancel=false,failed=false;
    std::mutex guard;
    std::unique_ptr<Clip> ready;

    void perform(int id){
        try{
            bool ok=coach::drive(id,cancel,[&](const Game& g,coach::Notes&& notes){
                auto next=std::make_unique<Clip>();
                // A snapshot kept by a viewer must not share a writable tail.
                // Recording handles copy-on-write and owns the tire prints.
                next->run=std::make_shared<Recording>(g.run);
                next->notes=std::move(notes);
                next->travel=g.attempt.travel;
                std::lock_guard lock(guard);
                ready=std::move(next);
            });
            if(!ok&&!cancel)failed=true;
        }catch(...){failed=true;}
    }
};
struct GoldView::Seek {
    struct FramePair {
        Car right,left;
        int tick=0,player=0;
    };
    std::mutex guard;
    bool running=false,closed=false,failed=false;
    int wanted=0,player=0;
    std::shared_ptr<const Recording> gold,you;
    std::unique_ptr<FramePair> ready;
    void perform(){
        try{
            auto pair=std::make_unique<FramePair>();
            for(;;){
                int t,u;std::shared_ptr<const Recording> a,b;
                {
                    std::lock_guard lock(guard);
                    if(closed)return;
                    a=gold;b=you;t=wanted;u=player;
                }
                a->seek(pair->right,t);if(b)b->seek(pair->left,u);
                std::lock_guard lock(guard);
                if(closed)return;
                if(t!=wanted||u!=player||a!=gold||b!=you)continue;
                pair->tick=t;pair->player=u;ready=std::move(pair);running=false;
                return;
            }
        }catch(...){
            std::lock_guard lock(guard);
            running=false;failed=true;
        }
    }
};
namespace {
void background(NSString* name,void (^run)()){
    NSThread* worker=[[NSThread alloc]initWithBlock:run];
    worker.name=name;worker.stackSize=8*1024*1024;
    worker.qualityOfService=NSQualityOfServiceUserInitiated;
    [worker start];
}
constexpr double rates[]={.1,.25,.5,1.,2.};
void initialise(Game& view){
    view.ghostOn=false;view.reviewing=true;view.playing=false;
    view.seek(0);
}
}
int GoldView::event(const Pilot& p){
    if(p.screen==Screen::Stations)return coach::stationId(stations[p.station].loc);
    if(p.screen==Screen::Events&&!p.showDays&&p.book>0&&p.book<=series::pages&&
       p.cursor>=0&&p.cursor<series::perPage)return (p.book-1)*series::perPage+p.cursor;
    auto& g=p.game;
    if(p.screen==Screen::Result&&g.mode==Mode::Trials&&!g.onDay()&&g.progress.result.ended)
        return g.attempt.selected;
    return -1;
}
bool GoldView::scoredStation(const Pilot& p){
    if(p.screen!=Screen::Stations||p.game.loc!=stations[p.station].loc||
       !(p.origin==Screen::Drive||p.origin==Screen::Pause))return false;
    int end=coach::stationScore(p.game).end;
    return end>=2&&end<=p.game.run.size();
}
bool GoldView::syncAvailable()const{
    return split&&source&&(!coach::station(id)||(personalSync>0&&notes.sync>0));
}
int GoldView::offset()const{return aligned&&coach::station(id)?personalSync-notes.sync:0;}
double GoldView::speed()const{return rates[rate];}
int GoldView::pairedTick(int t)const{
    if(!personal||!other)return 0;
    if(split&&byDistance()&&example&&source)return personal->attempt.tickAt(example->attempt.distanceAt(t));
    return clamp(t+offset(),0,personalEnd);
}
bool GoldView::seeking()const{
    return display!=position||(personal&&personal->playHead!=pairedTick(position));
}
int GoldView::end()const{
    if(!source)return 0;
    if(split&&!byDistance()&&other&&notes.complete())return max(source->size(),personalEnd-offset());
    return source->size();
}
void GoldView::open(Pilot& p){
    const int choice=event(p);
    if(choice<0||p.shelf.opening())return;
    bool cached=choice==id&&source&&notes.complete();
    bool compare=scoredStation(p);
    auto stage=[&](Game& g){
        if(coach::station(choice))coach::exampleStart(choice).stage(g);
        else g.startTrial(choice);
    };
    from=p.screen;
    p.screen=Screen::Coach;p.hits.clear();p.lastMenu=-1;
    p.scrub=p.rig.drag=false;p.acoustics.clear();p.feel.clear();
    id=choice;failed=false;aligned=false;position=display=0;owed=0;rate=3;playing=true;
    personalEnd=0;personalSync=-1;view=coach::station(id)?5:0;
    seek=std::make_shared<Seek>();
    example=std::make_shared<Game>();stage(*example);
    personal.reset();other.reset();
    if((from==Screen::Result||compare)&&p.game.run.size()>=2){
        personal=std::make_shared<Game>();stage(*personal);
        personal->run=p.game.run;
        if(compare){
            auto score=coach::stationScore(p.game);
            personalEnd=score.end;personalSync=score.sync;
            personal->progress.result=std::move(score.result);
        }else{
            personalEnd=p.game.run.size();
            personal->progress.result=p.game.progress.result;
            personal->attempt.crossed=p.game.attempt.crossed;
            personal->attempt.travel=p.game.attempt.travel;
        }
        other=p.game.run.fileSnapshot();
        initialise(*personal);
    }
    split=bool(personal);
    if(cached){
        example->run=*source;example->attempt.crossed=notes.gates;
        example->attempt.travel=std::move(savedTravel);
        initialise(*example);
        return;
    }
    notes={};source.reset();savedTravel.clear();
    job=std::make_shared<Job>();
    auto work=job;
    if(!p.asynchronous){work->perform(choice);update(p);return;}
    background(@"Challenge example", ^{@autoreleasepool{work->perform(choice);}});
}
void GoldView::close(Pilot& p){
    if(p.screen!=Screen::Coach)return;
    if(seek){
        std::lock_guard lock(seek->guard);
        seek->closed=true;
    }
    if(job)job->cancel=true;
    seek.reset();job.reset();
    if(notes.complete()&&example)savedTravel=std::move(example->attempt.travel);
    personal.reset();other.reset();example.reset();
    // Cache one verified example for an immediate comparison after a try.
    if(!notes.complete()){notes={};source.reset();}
    p.screen=from;p.scrub=p.rig.drag=false;
    p.acoustics.clear();p.feel.clear();p.lastMenu=-1;p.hits.clear();
}
void GoldView::watch(Pilot& p){
    if(!notes.complete())return;
    close(p);
    if(coach::station(id)){
        // Carry only the approach into the existing map. The driver
        // still owns the car, weather, aids and decision to launch.
        auto start=coach::exampleStart(id);
        p.flying=start.rolling;p.speedStation=p.station;p.customSpeed=start.speed;
        if(p.canAim())p.approachAngles[p.station-apronFirst]=start.aim;
        if(p.packageMenu())p.loopChoice=start.kit&&start.kit->trim>0?1:0;
        p.notify("Gold start   /   Your car and weather",2.5);
        return;
    }
    p.book=1+id/series::perPage;p.event=id%series::perPage;
    p.launch(Mode::Trials);
    if(notes.follow(p.game)){
        p.releasePedals=p.device.power>.04||p.device.brake>.04||p.pressed(K::W)||p.pressed(K::Up);
        if(source)p.racingLine.build(id,*source,savedTravel,notes.gates);
        p.notify(p.showsLine()?"Gold line   /   Mint is throttle   ·   White is lift   ·   Orange is brake":"Gold ghost   /   Your own setup",2.5);
    }
}
void GoldView::pick(Pilot& p,double fraction){
    go(p,int(std::round(end()*sat(fraction))));
}
void GoldView::go(Pilot& p,int at){
    if(!seek||!source||failed)return;
    playing=false;owed=0;p.acoustics.clear();
    at=clamp(at,0,end());
    if(position==at&&!seeking())return;
    position=at;
    {
        std::lock_guard lock(seek->guard);
        seek->wanted=at;seek->player=pairedTick(at);seek->ready.reset();
        seek->gold=source;seek->you=other;
        if(seek->running)return;
        if(!seeking())return;
        seek->running=true;
    }
    auto work=seek;
    if(!p.asynchronous){work->perform();update(p);return;}
    background(@"Seek example", ^{@autoreleasepool{work->perform();}});
}
void GoldView::update(Pilot& p){
    if(job){
        std::unique_ptr<Job::Clip> next;
        {
            std::lock_guard lock(job->guard);
            if(job->ready)next=std::move(job->ready);
            failed=job->failed;
        }
        if(next){
            bool first=!source;
            source=std::move(next->run);
            notes=std::move(next->notes);
            example->run=*source;example->attempt.crossed=notes.gates;
            example->attempt.travel=std::move(next->travel);
            if(first)initialise(*example);
        }
        if(notes.complete()||failed)job.reset();
    }
    if(failed||!source||!seek)return;
    std::unique_ptr<Seek::FramePair> answer;
    {
        std::lock_guard lock(seek->guard);
        failed=seek->failed;
        if(seek->ready)answer=std::move(seek->ready);
    }
    if(answer&&answer->tick==position&&answer->player==pairedTick(position)){
        example->playHead=min(position,source->size());
        example->replay=std::move(answer->right);
        if(personal){
            personal->playHead=answer->player;
            personal->replay=std::move(answer->left);
        }
        display=position;
    }
    if(!p.active||!playing||seeking()||failed)return;
    const int limit=end();
    // Never skip a control. Leave the shorter car at its actual finish.
    owed=min(.10,owed+p.dt*speed());
    int steps=min(limit-display,min(32,int(owed/spec::tick)));
    bool audio=!p.config.mute&&p.config.volume>0;
    int budget=36;
    for(int k=0;k<steps;++k){
        int next=pairedTick(display+1);
        // Where one car pauses, the nearest distance on that recording
        // can jump by several seconds. Restore from a checkpoint off the
        // drawing thread. Both cars must move together at the next draw.
        if(personal&&next-personal->playHead>budget){
            if(k)break;
            go(p,display+1);playing=true;return;
        }
        if(display<source->size()){
            if(audio)p.acoustics.sample(example->replay.state,example->replay.frame());
            source->play(example->replay,example->playHead++);
            if(audio)p.acoustics.sample(example->replay.state,example->replay.frame());
        }
        if(personal)while(personal->playHead<next){
            other->play(personal->replay,personal->playHead++);
            --budget;
        }
        display++;owed-=spec::tick;
    }
    position=display;
    if(display>=limit){owed=0;if(notes.complete())playing=false;}
}
void GoldView::key(Pilot& p,Key k){
    if(k==K::Back){close(p);return;}
    if(failed)return;
    if(k==K::Camera){view=(view+1)%(coach::station(id)?6:5);return;}
    if(k==K::Reset){watch(p);return;}
    if(k==K::Telemetry&&personal){
        split=!split;
        if(!split)aligned=false;
        if(position>end()||seeking())go(p,position);
        return;
    }
    if(k==K::Tow&&syncAvailable()){
        aligned=!aligned;
        go(p,position);return;
    }
    if(k==K::Up||k==K::Down){
        rate=clamp(rate+(k==K::Up?1:-1),0,int(std::size(rates))-1);
        return;
    }
    if(k==K::Accept||k==K::Space){
        if(source&&position>=end()&&notes.complete())go(p,0);
        playing=!playing;owed=0;p.acoustics.clear();return;
    }
    if(!source)return;
    if(k==K::Left||k==K::Right)go(p,position+(k==K::Left?-50:50));
    if(k==K::FrameBack||k==K::FrameNext)go(p,position+(k==K::FrameBack?-1:1));
    if(k==K::PaintMinus||k==K::PaintPlus){
        int next=notes.jump(position,k==K::PaintMinus?-1:1);
        if(k==K::PaintPlus&&next<=position)next=end();
        go(p,next);
    }
}

void GoldView::frame(Pilot& p,Frame& f,double aspect){
    auto settings=p.config;
    settings.view=view==5?0:view==2||view==4?3:view==3?4:view;
    if(split)settings.distance=max(settings.distance,111);
    settings.zoom=1.;
    auto lens=[&](const Game& g){
        if(view==5){
            std::optional<Camera> action;
            if(apron::contains(g.loc))action=playground::actionCamera(g);
            else if(loop::contains(g.loc))action=highloop::actionCamera(g);
            else if(works::contains(g.loc))action=plant::actionCamera(g);
            if(action){
                // The live inset is wide. A vertical comparison has to
                // keep the car and contact patch inside a much narrower shot.
                action->view=5;
                action->fov=clamp(action->fov*max(1.,(split?2.:1.)*1.16/aspect),34.,71.);
                return *action;
            }
        }
        Motion rig;
        rig.cut=true;
        rig.orbit=view==4?.79:pi;
        rig.incline=view==4?.245:1.285;
        rig.zoom=view==4?(split?1.12:.9):1.48;
        auto& c=g.shown();
        auto camera=rig.camera(c,sample(c),Screen::Replay,settings,0.,p.time,aspect/(split?2.:1.),false);
        if(camera.view==0||camera.view==3)camera.raise=.13;
        if(split&&view==1)camera.fov=74.;
        return camera;
    };
    f.preview=example;
    f.interpolated=sample(example->shown());
    f.cabinPage=0;f.mirror=false;
    f.camera=lens(*example);
    if(split&&personal){
        f.original=personal;f.originalCamera=lens(*personal);
    }
}
namespace {
using namespace ui;
constexpr RGB ink=0x07121b,gold=0xffce73,soft=0xa9bbc7;
string clockText(int k){
    int ms=k*2;
    return fmt("%d:%02d.%03d",ms/60000,ms/1000%60,ms%1000);
}
string actionText(const coach::Cue& cue){
    switch(cue.action){
    case A::Start:return "Start";
    case A::Power:return "Power on";
    case A::Lift:return "Lift off";
    case A::Brake:return "Brake";
    case A::Release:return "Release brake";
    case A::Left:return "Steer left";
    case A::Right:return "Steer right";
    case A::Reverse:return "Select reverse";
    case A::Handbrake:return "Parking brake";
    case A::Slide:return "Slide begins";
    case A::Light:return "Two wheels light";
    case A::Air:return "Takeoff";
    case A::Land:return "Landing";
    case A::Contact:return "Body contact";
    case A::Load:return fmt("Peak tire   %.1f kN",cue.amount);
    case A::Fastest:return fmt("Peak   %.1f km/h",cue.amount);
    case A::Gate:return fmt("Gate %d",int(cue.amount));
    case A::Hit:return cue.amount?fmt("First hit   %.1f km/h",cue.amount):"First row";
    case A::Tip:return fmt("%d down",int(cue.amount));
    case A::Color:return fmt("Amber %d",int(cue.amount));
    case A::Crown:return fmt("Crown  %.1f km/h",cue.amount);
    case A::Deck:return fmt("Deck %d loaded",int(cue.amount));
    case A::Hold:return "Holding level";
    case A::Finish:return "Finish";
    }
    return {};
}
string lessonScore(int id,double v,bool target=false){
    if(!coach::station(id))return series::task(id).format(v);
    if(id<coach::loopBase)return playground::scoreText(id-coach::apronBase,v,target);
    if(id<coach::worksBase)return highloop::scoreText(id-coach::loopBase,v,target);
    return plant::scoreText(id-coach::worksBase,v,target);
}
struct Brief {
    string section,title,guide,startInfo="Standard car",syncLabel="Same distance";
    double gold=0;
    explicit Brief(int id){
        if(!coach::station(id)){
            const auto& goal=series::task(id);
            section=fmt("%02d   /   %s",id+1,series::sections[id/series::perPage]);
            title=goal.title;guide=goal.guide;gold=goal.medals[2];return;
        }
        auto setup=coach::exampleStart(id);
        const auto m=start(setup.loc);
        title=m.label;
        auto& s=stations[stationIndex(setup.loc)];
        section=s.zone;
        startInfo=setup.rolling?fmt("%.0f km/h",setup.speed?double(setup.speed):3.6*m.flying):"Standing start";
        if(setup.aim)startInfo+=fmt("    /    %.2f° %s",abs(setup.aim)*.25,setup.aim>0?"left":"right");
        if(setup.kit)startInfo+=fmt("    /    Raised  +%d mm",setup.kit->height());
        startInfo+="    /    Clear";
        if(id<coach::loopBase){
            int i=id-coach::apronBase;
            section+="   /   THE APRON";gold=apron::goals[i].gold;
            syncLabel=i==int(apron::Event::Colors)?"First row":"First hit";
        }else if(id<coach::worksBase){
            section+="   /   HIGH LOOP";gold=loop::goals[id-coach::loopBase].gold;
            syncLabel="First crown";
        }else{
            section+="   /   THE WORKS";gold=works::goals[id-coach::worksBase].gold;
            syncLabel="First load";
        }
        constexpr const char* hints[]={
            "Coast squarely into the middle of the rack. Brake just after contact.",
            "Touch the first pin, then brake hard and let the chain run.",
            "Line up 3° to the right. Coast to the ball and brake just after you hit it.",
            "Stay centered, then brake 0.20 s after the tap. Let the ball roll into the rings.",
            "Steer for the next amber drum while passing the current one.",
            "Hit the ball straight on and brake 0.20 s later. Let the ball do the bowling.",
            "Coast straight through. Watch all four tires stay loaded at the crown.",
            "Coast at the lower entry speed. The car floats upside down without scraping.",
            "Extra ride height protects the floor in compression. Coast all the way through.",
            "Build speed from rest. Ease off at the loop, then brake for the marked box.",
            "Coast through, move left on the apron and turn right to face the return lane.",
            "Brake hard when the center passes the pivot. Hold still as the deck settles.",
            "Coast at a steady entry speed. Watch the second deck catch the right wheels.",
            "Hold 8 km/h on the climbs. Ease off before each deck tips over.",
            "Aim for 19 km/h. Correct the small sideways kicks to stay centered.",
            "Coast from 82 km/h. Watch the tire loads on the landing deck."
        };
        static_assert(std::size(hints)==coach::count-coach::apronBase);
        guide=hints[id-coach::apronBase];
    }
};
string stationMetric(const Game& g){
    auto& c=g.shown();auto& s=c.state;
    auto f=c.frame();
    if(apron::contains(g.loc)){
        int id=apron::index(g.loc);
        const auto& t=apron::tests[id];
        int j=int(site().apronFirst)+t.first;
        auto& bodies=s.markers;
        if(apron::ballEvent(id)){
            auto& m=site().markers[j];
            auto pose=bodies.pose(m,j);
            V ball=pose.p+pose.r.c*m.balance();
            if(!bodies.displaced(j))return fmt("%.2f m  to ball",gap(f*V{spec::nose,0,0},ball));
            return fmt("Ball   %.1f km/h    /    %.2f m to target",norm(bodies.bodies[j].velocity.value())*3.6,gap(ball,t.end));
        }
        int count=0,blue=0;
        bool row=id==int(apron::Event::Colors);
        for(int i=0;i<t.size;++i)if(bodies.displaced(i+j)){
            if(row){if(i%2)++blue;else ++count;}
            else if(bodies.pose(site().markers[i+j],i+j).r.c.z<.48)++count;
        }
        return row?fmt("%d amber     /     %d blue",count,blue):fmt("%d / %d   down now",count,t.size);
    }
    if(loop::contains(g.loc)){
        auto loads=loop::Loads(c);
        if(g.loc==Location::FullStop&&f.p.x>loop::exit().x+10.)
            return fmt("%.2f m  to center",gap(f.p,loop::stop()));
        return fmt("%.1f m high   /   %d tires   /   %.2f× weight",s.body.p.z,loads.planted,loads.weight);
    }
    int id=works::index(g.loc);
    if(id==int(works::Event::Twin))
        return fmt("%+.2f° roll",atan2(s.body.r.b.z,s.body.r.c.z)/deg);
    if(id==int(works::Event::Center)){
        int i=tilt::first[id];
        return fmt("Deck   %+.2f°    /    %.2f m to pivot",s.bridges.angle(i)/deg,tilt::decks[i].pin.y-s.body.p.y);
    }
    double peak=0;int air=0;
    for(auto& wheel:s.wheels){peak=max(peak,wheel.load);air+=wheel.load<1.;}
    return fmt("%d light     /     %.2f kN max tire",air,.001*peak);
}
string lessonMetric(const Game& g){
    if(g.mode==Mode::Free&&coach::stationId(g.loc)>=0)return stationMetric(g);
    using R=series::Rule;
    const auto& t=g.attempt.goal();
    const auto& car=g.shown();
    const auto& s=car.state;
    auto nose=car.frame()*V{spec::nose,0,0};
    V center=series::Attempt::center(car);
    if(t.route.empty())return {};
    auto& gate=t.route.front();
    if(t.rule==R::Stop||t.rule==R::Pedal){
        double x=dot(gate.at-nose,gate.axis);
        return x<0.?fmt("%.2f m  past line",-x):fmt("%.2f m  to line",x);
    }
    if(t.rule==R::Reverse){
        double turn=wrap(angle(s.body.r.a)-.5*pi)/deg;
        return fmt("%.2f m  to center     /     %+.1f°",gap(center,gate.at),turn);
    }
    if(t.rule==R::Impact){
        auto& hit=s.shell.impactFrame;
        if(hit.hit())return fmt("%.0f kN  contact",s.shell.contact*.001);
        double off=dot(nose-gate.at,left(gate.axis));
        return fmt("%.1f m to target     /     %.2f m %s",dot(gate.at-nose,gate.axis),abs(off),off<0?"right":"left");
    }
    if(t.rule==R::Drift||t.rule==R::Links){
        double slip=std::atan2(s.latSpeed,max(.1,s.pathSpeed))/deg;
        return fmt("Slip    %+.1f°      /      %.1f°/s yaw",slip,s.w.z/deg);
    }
    if(t.rule==R::Jump||t.rule==R::Landing||t.rule==R::Axle||t.rule==R::Load||t.rule==R::Leap){
        double peak=0;int air=0;
        for(auto& wheel:s.wheels){
            air+=!wheel.detached&&wheel.load<1.;
            peak=max(peak,wheel.load);
        }
        if(air==4)return fmt("In flight     /     %+.1f m/s vertical",s.v.z);
        return fmt("%d light     /     %.2f kN max tire",air,.001*peak);
    }
    int next=g.attempt.nextAt(g.playHead);
    if(next>=int(t.route.size()))return "All gates passed";
    return fmt("Gate %d / %d     ·     %.1f m",next+1,int(t.route.size()),gap(center,t.route[next].at));
}
void readInputs(const Game& g,double x,double y,double w,const char* label,RGB tone,bool showClock,int limit){
    const Car& c=g.shown();
    auto& run=g.run;
    bool ended=g.playHead==limit;
    Controls u=g.playHead?run.applied(g.playHead-1):Controls{};
    rect(x,y,w,73,ink,.91,9);
    auto metric=lessonMetric(g);
    if(!metric.empty()){
        double a=x+w*.5;
        if(showClock)metric=clockText(g.playHead)+"     /     "+metric;
        double size=showClock?359.:266.;
        rect(a-.5*size,y-41,size,35,ink,.91,8);
        text(metric,a,y-23.,16,tone,Medium,.5,0,1,size-24);
    }
    text(label,x+19,y+21,13,tone,Bold,0,1.15);
    string speed=fmt("%.1f",norm(c.state.v)*3.6);
    text(speed,x+18,y+47,25,white,Digits,0,-.8,1,77);
    text("km/h",x+97,y+48,13,soft,Bold);
    auto gear=u.gear==0?"N":u.gear>0?"D":"R";
    rect(x+146,y+23,27,27,ended?accent:tone,.20,5);
    text(ended?"■":gear,x+159.5,y+36.5,17,ended?accent:tone,Bold,.5);
    const double dx=(w-200.)/3.;
    auto meter=[&](int i,const char* title,double value,RGB shade){
        double at=x+191+i*dx;
        double len=dx-15;
        string percent=fmt("%.0f%%",100.*abs(value));
        if(!i&&abs(value)>.005)percent=(value>0?"L ":"R ")+percent;
        text(title,at,y+25,14,muted,Medium);
        text(percent,at+len,y+25,15,shade,Digits,1);
        rect(at,y+45,len,6,white,.16,3);
        if(i){if(value>.001)rect(at,y+45,value*len,6,shade,1.,2);}
        else{
            double a=at+len*.5,b=a-len*.5*value;
            if(a!=b)rect(min(a,b),y+45,abs(a-b),6,shade);
            rect(a-1,y+41,2,14,white,.48);circle(b,y+48,4.5,shade);
        }
    };
    meter(0,"Steer",u.steer,white);meter(1,"Power",u.power,ice);
    meter(2,u.park>0.?"Park":"Brake",u.park>0.?u.park:u.brake,accent);
}
}
void GoldView::draw(Pilot& p){
    using namespace ui;
    const Brief goal(id);
    const bool local=coach::station(id);
    const double w=p.width,h=p.height,x=43.,edge=w-x;
    bool pad=p.padHints(),full=notes.complete();
    double y=h-153.;
    auto control=[&](double l,double t,double b,string s,K k,RGB color=white,bool strong=false){
        rect(l,t,b,41,strong?gold:ink,strong?.99:.83,7);
        if(!strong)border(l,t,b,41,color,.22,7);
        text(s,l+b*.5,t+20.5,16,strong?ink:color,Bold,.5,-.05,1,b-16);
        p.hit(l,t,b,41,Click::KeyAction,int(k));
    };
    if(split)rect(w*.5-1,0,2,y,ink,.85);
    double lip=local&&split?146.:112.;
    gradient(0,0,w,lip,ink,ink,.94,.71,true);
    gradient(0,lip,w,104,ink,ink,.71,0.,true);
    text(goal.section,x,29,15,gold,Bold,0,1.1);
    double room=syncAvailable()?min(w*.38,edge-x-694.):w*.38;
    text(goal.title,x,66,34,white,Bold,0,-.86,1,room);
    text(goal.guide,x,103,17,white,Medium,0,0,1,w*.54);
    control(edge-115.,26,115.,pad?"B    Back":"ESC    Back",K::Back);
    const char* camera=std::array{"Chase","Cockpit","Overhead","Wheel","Front","Action"}[view];
    control(edge-275.,26,148.,fmt("%s    %s",pad?"X":"C",camera),K::Camera);
    if(syncAvailable())control(edge-679.,26,200.,fmt("%s    %s",pad?"L3":"T",aligned?goal.syncLabel.c_str():"Same time"),K::Tow,ice);
    if(personal)control(edge-467.,26,180.,fmt("%s    %s",pad?"R3":"V",split?"Gold only":"Compare"),K::Telemetry);
    if(failed||!source){
        rect(0,138,w,h-138,ink,.76);
        text(failed?"Drive unavailable":"Preparing the example",w*.5,h*.5-18,30,white,Bold,.5);
        text(failed?"Go back and try the example again.":"Standard car    /    Live physics    /    No medals awarded",
             w*.5,h*.5+22,18,muted,Medium,.5);
        return;
    }
    string subtitle=full?"Gold   "+lessonScore(id,notes.result.value):"Driving   "+clockText(source->size());
    if(split&&personal){
        auto& r=personal->progress.result;
        subtitle="You   "+(r.valid?lessonScore(id,r.value):(r.message.empty()?"Missed":r.message))+"     /     "+subtitle;
    }else if(full)subtitle=goal.startInfo+"     /     "+subtitle;
    if(local&&split)text("Gold start    /    "+goal.startInfo,edge,136,16,soft,Medium,1,0,1,w*.43);
    text(subtitle,edge,103,18,gold,Bold,1,0,1,w*.36);
    gradient(0,y-149,w,149,ink,ink,0.,.84,true);
    rect(0,y,w,h-y,ink,.97);
    double half=min(695.,(w-2.*x-26.)*.5);
    if(split)readInputs(*personal,w*.5-13.-half,y-86.,half,"YOUR DRIVE",ice,aligned,personalEnd);
    readInputs(*example,split?w*.5+13:(w-half)*.5,y-86.,half,"GOLD RUN",gold,aligned,source->size());
    const int n=end(),index=notes.near(display);
    const bool moving=this->seeking();
    string status=moving?"Seeking":playing&&display==n?"Buffering":playing?"Playing":display>=n?"End":"Paused";
    if(full&&display>=n)status="Finished";
    if(byDistance()){
        text(fmt("%.2f m",example->attempt.distanceAt(display)),x,y+24,22,white,Digits,0,-.5,1,145);
        text("traveled",x+159,y+24,16,soft,Medium);
    }else{
        text(clockText(display),x,y+24,22,white,Digits,0,-.5);
        text(" /  "+clockText(n),x+118,y+24,17,muted,Digits,0,-.23);
    }
    text(status+"   "+fmt("%.2g×",speed()),x+252,y+24,17,muted,Medium);
    if(index>=0){
        auto& cue=notes.cues[index];
        text(actionText(cue),w*.5-13,y+24,19,gold,Bold,1,0,1,w*.5-455.);
        if(index+1<int(notes.cues.size())){
            auto& next=notes.cues[index+1];
            text("Next   "+actionText(next)+fmt("   in %.2f s",(next.tick-display)*spec::tick),
                 w*.5+13,y+24,17,white,Medium,0,0,1,w*.5-281);
        }
    }
    if(full)text("Gold target    "+lessonScore(id,goal.gold,true),edge,y+24,17,soft,Medium,1,0,1,228);
    else text("Simulating ahead",edge,y+24,17,soft,Medium,1);
    p.scrubX=x;p.scrubW=w-2.*x;
    auto at=[&](int t){return x+p.scrubW*t/max(n,1);};
    double rail=y+61.;
    p.hit(x-9,rail-17,p.scrubW+18,34,Click::Seek);
    rect(x,rail-2,p.scrubW,4,white,.22,2);
    rect(x,rail-2,at(display)-x,4,gold,1,2);
    for(auto& c:notes.cues){
        double arm=c.action==A::Gate?5:9;
        RGB color=c.action==A::Brake?accent:c.action==A::Power?ice:c.tick<=display?gold:white;
        rect(at(c.tick)-1.4,rail-arm,2.8,arm*2,color,.92,1);
    }
    if(split&&!byDistance()&&personal&&personalEnd-offset()<=n)circle(at(personalEnd-offset()),rail,6,ice);
    circle(at(position),rail,11,ink);circle(at(position),rail,7.8,white);
    auto pair=[&](double left,double size,string a,string b,string title,K one,K two){
        double t=y+92.;
        rect(left,t,size,41,white,.06,6);
        text(a,left+24,t+21,15,white,Bold,.5);
        text(b,left+size-24,t+21,15,white,Bold,.5);
        text(title,left+size*.5,t+21,15,soft,Medium,.5);
        p.hit(left,t,size*.5,41,Click::KeyAction,int(one));
        p.hit(left+size*.5,t,size*.5,41,Click::KeyAction,int(two));
    };
    string action=playing?"Pause":(display>=n&&full?"Restart":"Play");
    control(x,y+92.,157.,(pad?"A    ":"SPACE    ")+action,K::Space);
    pair(x+171.,180,pad?"LB":"[",pad?"RB":"]","Cue",K::PaintMinus,K::PaintPlus);
    pair(x+363.,164,"←","→","0.1 s",K::Left,K::Right);
    pair(x+539.,173,pad?"LT":",",pad?"RT":".","2 ms",K::FrameBack,K::FrameNext);
    pair(x+724.,182,"↓","↑","Rate",K::Down,K::Up);
    if(full)control(edge-235.,y+92.,235.,string(pad?"Y    ":"R    ")+(local?"Use this start":"Chase gold"),K::Reset,white,true);
    else text(local?"Finishing the drive":"Chase after finish",edge-14.,y+113,16,soft,Bold,1);
}
} // namespace pg::art
