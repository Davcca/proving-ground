#include "game.hpp"
#include <algorithm>
namespace pg {
namespace {
void filter(Response& r,const Controls& u){
    r.steer=u.steer;r.gas=u.power;r.brake=u.brake;
}
}
// Half-second samples retain the readings derived from the entire
// approach. They do not enter the file format or the car's state hash.
void Game::checkpoint(){
    const int next=run.offset()+run.size();
    while(!marks.empty()&&marks.front().index<next-Recording::limit())marks.pop_front();
    if(marks.empty()||marks.back().index!=next)
        marks.push_back({next,progress,passage,coastingStart});
}
bool Game::canRetry()const{
    return (!reviewing||!playing)&&mode==Mode::Free&&!match.drive&&!retry&&!drill&&!onDay()&&run.size()>=2&&
           !original(car.spec.road)&&!car.state.bridges.closed&&!lab&&!studying();
}
RetrySource Game::choices()const{
    if(!canRetry())return {};
    return {run.fileSnapshot(),marks,car.hash()};
}
std::shared_ptr<RestartPoint> RetrySource::solve(int index,const std::atomic<int>* wanted)const{
    if(!drive||index<0||index>=drive->size())return {};
    auto current=[&](){return !wanted||wanted->load(std::memory_order_relaxed)==index;};
    if(!current())return {};
    auto p=std::make_shared<RestartPoint>();
    p->parent=parent;p->total=drive->size();p->from=drive->offset();
    if(!drive->prefix(index,p->car,p->prefix))return {};
    auto& point=p->mark;
    const int previous=p->prefix.size();
    const int n=previous+drive->offset();
    auto found=std::lower_bound(marks.begin(),marks.end(),n,
        [](const HistoryMark& m,int tick){return m.index<tick;});
    if(found!=marks.end()&&found->index==n)point=*found;
    else{
        // A caller can also supply a recording directly, without a game.
        // Fall back to the available block for that case.
        point.progress.last=p->car.frame().p;
        if(p->car.spec.road.track.enabled)
            point.passage.position=point.progress.last.x+spec::base*.5-builder::begin;
    }
    point.index=index+p->from;
    for(int k=previous;k<index;k++){
        if(!current())return {};
        auto u=drive->applied(k);
        point.coast=bool(u.flags&Controls::Coast);
        p->prefix.recordVariant(p->car,*drive,k,0,false);
        if(!p->car.healthy())return {};
        measureDrive(point.progress,p->car);
        if(p->car.spec.road.track.enabled)point.passage.tick(p->car);
    }
    return current()?p:nullptr;
}
bool Game::setRetry(std::shared_ptr<RestartPoint> p){
    if(!p||!canRetry()||run.size()!=p->total||run.offset()!=p->from||
       p->parent!=car.hash()||p->prefix.size()>=run.size()||
       p->mark.index!=p->prefix.size()+run.offset()||
       p->car.state.tick!=run.initial().tick+p->prefix.size())return false;
    if(p->car.spec!=car.spec){
        // The driver can choose a point before a live setup edit.
        auto original=std::make_unique<Car>();
        run.seek(*original,p->prefix.size());
        if(original->hash()!=p->car.hash())return false;
    }
    auto visit=std::make_unique<RetryVisit>();
    p->prefix.copyTracks(run,p->car.state.tick);
    visit->point=std::move(p);
    visit->original=std::make_shared<Recording>(std::move(run));
    visit->end=car;visit->progress=progress;visit->passage=passage;
    visit->stunt=stunt;visit->round=round;visit->crossing=crossing;visit->summit=summit;visit->gravel=gravel;
    visit->filter=response;visit->gear=gear;visit->coast=coastingStart;
    visit->marks=std::move(marks);
    retry=std::move(visit);
    retryStart();
    return true;
}
void Game::retryStart(){
    if(!retry)return;
    const auto& p=*retry->point;
    run=p.prefix;car=p.car;
    progress=p.mark.progress;passage=p.mark.passage;
    marks.clear();
    for(auto& m:retry->marks){
        if(m.index>=p.mark.index)break;
        marks.push_back(m);
    }
    // A practice pass never earns or changes a medal. Keep the parked
    // attempt intact, including a partial bowling rack or a moving deck.
    round={};stunt={};crossing={};summit={};gravel={};
    coastingStart=p.mark.coast;
    gear=run.size()?car.state.inputs.gear:retry->original->applied(0).gear;
    filter(response,car.state.inputs);
    flags&=~Controls::buttons;
    match={retry->original,-run.offset(),true};
    playing=reviewing=false;playHead=0;
    noticeTime=0;
}
bool Game::originalDrive(){
    if(!retry)return false;
    auto old=std::move(retry);
    run=*old->original;car=old->end;match={};
    marks=std::move(old->marks);
    progress=old->progress;passage=old->passage;
    round=old->round;stunt=old->stunt;crossing=old->crossing;summit=old->summit;gravel=old->gravel;
    gear=old->gear;coastingStart=old->coast;
    response.steer=old->filter.steer;response.gas=old->filter.gas;response.brake=old->filter.brake;
    flags&=~Controls::buttons;
    playing=reviewing=false;playHead=0;
    say("Original drive restored");
    return true;
}
void Game::keepDrive(){
    if(!retry||match.staged)return;
    retry.reset();match={};say("Kept this drive");
}
} // namespace pg
