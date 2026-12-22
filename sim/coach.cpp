#include "coach.hpp"
#include "example_driver.hpp"
#include "apron_example.hpp"
#include "loop_example.hpp"
#include "works_example.hpp"
#include <algorithm>
#include <cmath>

namespace pg::coach {
Start exampleStart(int id){
    if(!station(id))return {};
    if(id<loopBase){
        int i=id-apronBase;
        return {apron::location(i),true,apron::demo::entry[i],apron::demo::direction[i],{}};
    }
    if(id<worksBase){
        int i=id-loopBase;
        int speed=std::array{136,131,164,0,136}[i];
        return {loop::location(i),speed>0,speed,0,Suspension{Package::Raised,int8_t(i==2?20:0)}};
    }
    int i=id-worksBase;
    return {works::location(i),true,works::demo::speeds[i],0,Suspension{Package::Raised,0}};
}
void Start::stage(Game& g)const{
    g.restart(Mode::Free,loc,rolling,speed,97,aim,kit);
}
Score stationScore(const Game& g){
    Score score;
    if(g.mode!=Mode::Free||g.run.offset())return score;
    auto read=[&](auto& r,int sync){
        int lead=g.run.size()-r.ticks;
        if(!r.active()||lead<0)return;
        if(sync>0)score.sync=lead+sync;
        if(!r.done())return;
        score.end=lead+r.ended;
        score.result={true,r.finished(),false,r.ended*spec::tick,r.value,{}};
    };
    if(g.round.active()){
        read(g.round,g.round.first);
        score.result.seconds=g.round.seconds;
    }else if(g.stunt.active())read(g.stunt,g.stunt.firstCrown);
    else if(g.crossing.active())read(g.crossing,g.crossing.boarded);
    return score;
}
bool Notes::complete()const{
    if(!result.ended||!result.valid||id<0||id>=count)return false;
    if(id<apronBase)return series::task(id).award(result.value)==3&&!ghost.empty();
    if(sync<1)return false;
    if(id<loopBase)return apron::award(id-apronBase,result.value)==3;
    if(id<worksBase)return loop::award(id-loopBase,result.value)==3;
    return works::award(id-worksBase,result.value)==3;
}
int Notes::near(int t)const{
    auto after=std::upper_bound(cues.begin(),cues.end(),t,[](int k,const Cue& c){return k<c.tick;});
    return int(after-cues.begin())-1;
}
int Notes::jump(int t,int dir)const{
    if(cues.empty())return t;
    int k=(dir>0)?near(t)+1:near(t-1);
    return cues[clamp(k,0,int(cues.size())-1)].tick;
}
bool Notes::follow(Game& player)const{
    if(station(id)||!complete()||player.mode!=Mode::Trials||player.onDay()||player.reviewing||
       player.attempt.selected!=id||player.progress.running||player.run.size())return false;
    player.guide=ghost;
    player.ghostOn=true;
    player.attempt.splits.clear();
    if(player.attempt.goal().unit==series::Unit::Time)
        for(auto k:gates)player.attempt.splits.push_back(k*spec::tick);
    return true;
}
void Log::step(const Game& g){
    auto& p=g.progress;
    auto& a=g.attempt;
    bool local=g.mode==Mode::Free;
    int k=local?g.run.size():p.ticks;
    if((!local&&!p.running)||k<=0)return;
    id=local?stationId(g.loc):a.selected;
    const auto& s=g.car.state;
    auto& u=s.inputs;
    auto mark=[&](Action action,int priority,double amount=0.,int at=-1){
        events.push_back({{at<0?k:at,action,amount},priority});
    };
    if(local){
        if(g.round.active()){
            auto& r=g.round;
            if(r.first==k)mark(Action::Hit,23,r.event()==apron::Event::Colors?0.:r.impact*3.6);
            if(r.tipped()>tips){tips=r.tipped();mark(Action::Tip,8,tips);}
            if(r.amber()>points&&r.event()==apron::Event::Colors){
                points=r.amber();mark(Action::Color,11,points);
            }
        }else if(g.stunt.active()){
            auto& r=g.stunt;
            if(!crown&&r.stage==loop::Stage::Drop){
                crown=true;mark(Action::Crown,23,r.topSpeed);
            }
            if(r.stage==loop::Stage::Turn)crown=false;
        }else if(g.crossing.active()){
            auto& r=g.crossing;
            if(r.boarded==r.ticks)mark(Action::Deck,23,1.);
            int j=tilt::first[r.id]+max(1,plates);
            if(j<tilt::first[r.id+1]&&s.bridges.at[j].load>1.){
                plates=j+1-tilt::first[r.id];mark(Action::Deck,11,plates);
            }
            if(r.held==1)mark(Action::Hold,14);
        }
    }else if(!a.crossed.empty()&&a.crossed.back()==k)mark(Action::Gate,1,a.next);
    // Hysteresis keeps a small correction around centre from becoming
    // dozens of cues. Actual control readouts still have 2 ms resolution.
    if(!power&&u.power>.20){power=true;if(k>125)mark(Action::Power,4,u.power);}
    if(power&&u.power<.04){power=false;mark(Action::Lift,6);}
    if(!brake&&u.brake>.07){brake=true;mark(Action::Brake,g.round.active()?15:11,u.brake);}
    if(brake&&u.brake<.02){brake=false;mark(Action::Release,5);}
    if(!park&&u.park>.1){park=true;mark(Action::Handbrake,12);}
    if(park&&u.park<.02)park=false;
    if(u.gear<0&&!reverse){reverse=true;mark(Action::Reverse,17);}
    if(u.gear>0)reverse=false;
    int side=u.steer>.077?1:u.steer<-.077?-1:0;
    if(!side&&abs(u.steer)<.031)turn=0;
    if(side&&turn!=side){
        bool change=turn!=0;turn=side;
        mark(side>0?Action::Left:Action::Right,change?9:7);
    }
    if(!a.on)slide=false;
    if(!local&&a.on&&!slide&&(a.goal().rule==series::Rule::Drift||a.goal().rule==series::Rule::Links)){
        mark(Action::Slide,13,a.error);slide=true;
    }
    int lifted=0;
    for(auto& w:s.wheels){
        lifted+=!w.detached&&w.load<1.;
        if(w.load>load){load=w.load;maxLoad=k;}
    }
    if(lifted>=2){
        if(light<0)light=k;
        if(k-light==50)mark(Action::Light,8,0.,light);
    }else light=-1;
    if(lifted==4){
        if(air<0)air=k;
        if(k-air==30)mark(Action::Air,15,0.,air);
    }else if(air>=0){
        if(k-air>30)mark(Action::Land,14,(k-air)*spec::tick);
        air=-1;
    }
    if(!contact&&s.shell.contact>1000.){
        mark(Action::Contact,16,s.shell.contact);contact=true;
    }
    double v=norm(s.v)*3.6;
    if(v>fastest){fastest=v;maxSpeed=k;}
}
Notes Log::describe(const Game& g,bool finished)const{
    Notes result;
    result.id=id;
    if(station(id)){
        auto score=stationScore(g);
        result.sync=score.sync;
        if(finished)result.result=score.result;
    }else result.gates=g.attempt.crossed;
    auto& m=result.cues;
    const int end=g.run.size();
    std::vector<Marker> list=events;
    m.push_back({0,Action::Start});
    if(finished){
        if(!station(id)){
            result.result=g.progress.result;
            result.ghost=g.best;
        }
        result.finishHash=g.car.hash();
        if(maxLoad&&load>8000.)list.push_back({{maxLoad,Action::Load,.001*load},7});
        if(maxSpeed&&fastest>=20)list.push_back({{maxSpeed,Action::Fastest,fastest},3});
        m.push_back({end,Action::Finish});
    }
    // Keep major decisions and remove clusters of nearby minor actions.
    // On long events leave room for every corner of the lap.
    std::stable_sort(list.begin(),list.end(),[](auto& a,auto& b){return a.priority>b.priority;});
    int spacing=clamp(end/24,155,1900);
    for(auto& e:list){
        if(e.cue.tick<=0||e.cue.tick>end)continue;
        int skip=e.priority>=14?36:e.priority>=10?min(225,spacing):e.priority>=7?min(470,spacing):spacing;
        if(std::any_of(m.begin(),m.end(),[&](auto& c){return std::abs(e.cue.tick-c.tick)<skip;}))continue;
        m.push_back(e.cue);
        if(m.size()>=96)break;
    }
    std::sort(m.begin(),m.end(),[](auto& a,auto& b){return a.tick<b.tick;});
    return result;
}
bool drive(int id,const std::atomic<bool>& cancel,const Emit& publish){
    if(id<0||id>=count||cancel)return false;
    auto car=std::make_unique<Game>();
    auto& g=*car;
    bool local=station(id);
    if(local)exampleStart(id).stage(g);
    else g.startTrial(id);
    series::example::Robot robot;
    loop::demo::DriverAI arch;
    Log log;
    const int maxTicks=local?45020:int(500*series::task(id).limit)+20;
    for(int k=0;k<maxTicks;++k){
        if(cancel.load(std::memory_order_relaxed))return false;
        if(!local)g.tick(robot.drive(g));
        else if(g.round.active())g.tick(apron::demo::controls(g));
        else if(g.stunt.active())g.tick(arch.drive(g));
        else if(g.crossing.active())g.tick(works::demo::drive(g));
        else return false;
        if(local?g.mode!=Mode::Free||stationId(g.loc)!=id:g.mode!=Mode::Trials)return false;
        log.step(g);
        int n=g.run.size();
        if(local?g.round.done()||g.stunt.done()||g.crossing.done():g.progress.result.ended){
            auto result=log.describe(g,true);
            if(!result.complete()||n<2||n!=(local?stationScore(g).end:g.progress.ticks)||g.run.offset())return false;
            publish(g,std::move(result));
            return true;
        }
        // Publish at immutable replay boundaries. The player can watch
        // the start of a long event while the driver finishes the lap.
        if(n==250||n==1000||n==2000||(n&&n%4000==0))publish(g,log.describe(g,false));
    }
    return false;
}
} // namespace pg::coach
