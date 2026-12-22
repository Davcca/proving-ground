#include "game.hpp"
#include <algorithm>
#include <cmath>

namespace pg::circuit {
namespace {
// Use the active pair of gates to unwrap the seam at the start line.
// A reversal or spin cannot advance the comparison to a different lap.
double station(double distance,int next){
    auto length=site().length;
    auto centre=length*(next-.5)/gates;
    return distance+length*std::round((centre-distance)/length);
}
double line(int gate){return site().length*gate/gates;}
bool usable(const PoseSample& sample){
    auto p=sample.pose.p;
    return norm2(p)<1.e8&&std::abs(sample.velocity)<500.;
}
}
void Clock::begin(const Ghost& ghost,Section span,const Marks* exact){
    *this={};
    if(!span.valid()&&(span.first||span.width!=gates))return;
    range=span;
    recent=span.first;
    const auto& frames=ghost.frames;
    if(frames.size()<2||!(ghost.seconds>0&&ghost.seconds<=1201.)||
       site().gates.size()!=gates)return;
    const int ticks=int(std::lround(ghost.seconds/spec::tick));
    if((ticks+Ghost::interval-1)/Ghost::interval!=int(frames.size()))return;
    int next=span.first+1;
    auto prev=frames.front();
    if(!usable(prev)||gap(prev.pose.p,site().gates[span.first].p)>14.)return;
    Marks found{};
    found[span.first]={0,0,prev.velocity};
    std::vector<Reading> passage;
    passage.reserve(frames.size()+2);
    passage.push_back({line(span.first),0,prev.velocity});
    for(int i=0;i<int(frames.size());i++){
        const auto& current=frames[i];
        if(!usable(current))return;
        auto p=current.pose.p;
        int now=1+i*Ghost::interval; // Ghost::add samples AFTER each recorded command.
        if(next<span.last()){
            auto g=site().gates[next];
            double d0=dot(prev.pose.p-g.p,g.along),d1=dot(p-g.p,g.along);
            if(d0<=0&&d1>0&&gap(p,g.p)<15.){
                auto t=-d0/(d1-d0);
                auto k=now-Ghost::interval+int(std::floor(t*Ghost::interval))+1;
                found[next++]={k,k,mix(prev.velocity,current.velocity,t)};
            }
        }
        auto s=station(site().nearest(p).distance,next);
        // Keep the first arrival at any distance, even if the driver
        // backed up, or made a second attempt at a missed gate.
        if(s>passage.back().distance+.00001&&s<line(span.last())&&
           s<=line(next)+13.&&now<ticks)
            passage.push_back({s,now*spec::tick,current.velocity});
        prev=current;
    }
    if(next!=span.last()||gap(prev.pose.p,site().gates[next%gates].p)>20.)return;
    found[next]={ticks,ticks,prev.velocity};
    passage.push_back({line(next),ghost.seconds,prev.velocity});
    reference=exact?*exact:found;
    path=std::move(passage);
}
std::optional<Reading> read(const std::vector<Reading>& path,double s){
    if(path.size()<2||s<path.front().distance-.01||s>path.back().distance+.01)return {};
    auto b=std::lower_bound(path.begin()+1,path.end()-1,s,[](auto& v,double x){return v.distance<x;});
    auto a=b-1;
    const double f=sat((s-a->distance)/(b->distance-a->distance));
    return Reading{s,mix(a->time,b->time,f),mix(a->speed,b->speed,f),
        float(mix(a->throttle,b->throttle,f)),float(mix(a->brake,b->brake,f))};
}
void Clock::compare(double course,int next,double seconds,double speed,Controls input){
    delta={};
    auto s=station(course,next);
    if(!lineTrace.empty()&&s>=lineTrace.back().distance+1.&&s<line(next))
        lineTrace.push_back({s,seconds,speed,float(input.power),float(input.brake)});
    if(auto r=read(path,s))delta={seconds-r->time,speed-r->speed,true};
}
void Clock::pass(int index,Mark point){
    recent=index;
    actual[index]=point;
    double s=line(index);
    if(lineTrace.empty()||s>lineTrace.back().distance)
        lineTrace.push_back({s,point.time(),point.speed,lineTrace.empty()?0:lineTrace.back().throttle,
                            lineTrace.empty()?0:lineTrace.back().brake});
    auto target=reference[index];
    if(target.reached())delta={point.time()-target.time(),point.speed-target.speed,true};
}
bool Clock::available(Section span,const Recording& run)const{
    if(!span.valid())return false;
    auto m=actual[span.first];
    return m.reached()&&m.position>=run.offset()&&m.position<run.offset()+run.size();
}
Target Clock::crop(Section span,const Recording& run)const{
    Target best;
    if(!available(span,run))return best;
    best.section=span;
    int ticks=duration(actual,span);
    if(ticks<=0)return best; // Allow another attempt at an unfinished section.
    int first=actual[span.first].position-run.offset();
    if(first+ticks>run.size())return best;
    for(int i=span.first;i<=span.last();i++){
        auto& m=best.splits[i];
        m=actual[i];
        m.ticks-=actual[span.first].ticks;
        m.position=m.ticks;
    }
    best.ghost.seconds=ticks*spec::tick;
    best.ghost.frames.reserve((ticks+Ghost::interval-1)/Ghost::interval);
    for(int t=1;t<=ticks;t+=Ghost::interval)
        best.ghost.frames.push_back(run.poseAt(first+t));
    return best;
}
Section Clock::suggest()const{
    Section next;
    int loss=0;
    for(int i=0;i<gates;i+=8){
        Section span{i,8};
        int elapsed=duration(actual,span),target=duration(reference,span);
        if(elapsed<0)return span;
        if(target>=0&&elapsed-target>loss){loss=elapsed-target;next=span;}
    }
    return next;
}
}

namespace pg {
bool Game::startsAt(circuit::Section span)const{
    if(mode!=Mode::Lap)return false;
    return drill?drill->timing.available(span,drill->run):timing.available(span,run);
}
bool Game::practice(circuit::Section span){
    if(!startsAt(span)||reviewing||lab||(!drill&&!progress.result.ended))return false;
    auto visit=std::move(drill);
    if(!visit){
        visit=std::make_unique<CircuitVisit>();
        visit->finish=car;
        visit->run=std::move(run);
        visit->progress=progress;
        visit->timing=std::move(timing);
        visit->lap=std::move(lap);
        visit->best=std::move(best);
        visit->previous=std::move(ghost);
        visit->gear=gear;
    }
    const auto& original=visit->run;
    auto start=visit->timing.actual[span.first];
    int k=start.position-original.offset();
    original.seek(car,k);
    gear=original.applied(k).gear;
    flags&=~Controls::buttons;
    coastingStart=false;noticeTime=0;
    ghost={};best={};
    freshRun(true);
    drill=std::move(visit);
    auto& targets=sections;
    auto it=std::find_if(targets.begin(),targets.end(),[&](auto& t){return t.section==span;});
    if(it==targets.end()){
        targets.push_back(drill->timing.crop(span,original));
        it=targets.end()-1;
    }
    best=it->ghost;
    timing.begin(best,span,&it->splits);
    timing.staged=true;
    timing.phase=start.ticks%10;
    timing.pass(span.first,{0,0,car.speed(),start.off});
    progress.gate=span.first+1;
    progress.off=start.off;
    progress.course=site().nearest(car.frame().p).distance;
    return true;
}
bool Game::returnToLap(){
    if(!drill||reviewing||lab)return false;
    auto visit=std::move(drill);
    car=visit->finish;
    progress=visit->progress;
    run=std::move(visit->run);
    timing=std::move(visit->timing);
    lap=std::move(visit->lap);
    best=std::move(visit->best);
    ghost=std::move(visit->previous);
    noticeTime=0;playHead=0;playing=false;
    gear=visit->gear;flags&=~Controls::buttons;
    response.clear();
    return true;
}
}
