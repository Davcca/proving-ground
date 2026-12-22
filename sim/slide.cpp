#include "slide.hpp"
#include "lane_objects.hpp"
#include "personal.hpp"
#include <stdexcept>

namespace pg::slide {
namespace {
constexpr char file[]="slide-school.txt",signature[]="PGSLIDE1";
}
builder::Plan course(int id,unsigned directions){
    if(id<0||id>=count)throw std::out_of_range("Unknown exercise");
    auto plan=builder::preset(lessons[id].recipe);
    unsigned bit=1;
    for(auto& m:plan.track.bays)if(m.shape==builder::Shape::Kick){
        // Draw once per physical plate. The signed throw is part of the
        // normal lane layout from this point on, including replays.
        m.level=int8_t((directions&bit?1:-1)*std::abs(int(m.level)));
        bit<<=1;
    }
    return plan;
}
bool Score::valid(int i)const{
    if(i<0||i>set||value<Retry||value>Quick||!std::isfinite(seconds))return false;
    int movements=i==set?4:lessons[i].kicks;
    return value?seconds>=movements*.5&&seconds<=35.*(i==set?count:1):seconds==0.;
}
bool Log::load(const std::filesystem::path& dir){return personal::load(*this,dir,file,signature);}
bool Log::save(const std::filesystem::path& dir)const{return personal::save(*this,dir,file,signature);}
bool Log::award(int i,Score result){
    if(!result.valid(i)||!result.better(best[i]))return false;
    best[i]=result;
    return true;
}
void Series::begin(int id){
    if(id==0||id!=next){next=0;total={};}
}
bool Series::add(int id,Score result){
    if(id!=next||id>=count||!result.value||!result.valid(id)){
        next=0;total={};return false;
    }
    total.value=next?std::min(total.value,result.value):result.value;
    total.seconds+=result.seconds;
    return ++next==count;
}
void Run::begin(int index){
    auto plan=course(index,0);
    *this={};
    id=index;
    needed=builder::Goals(plan.track).gates;
    trace.reserve(1800);
}
void Run::sample(const Car& car,const builder::Pass& pass){
    if(finished)return;
    const auto& a=car.state;
    const auto& track=car.spec.road.track;
    const double input=a.inputs.steer;
    const int direction=input>deadband?1:input< -deadband?-1:0;
    const auto& exercise=lessons[id];
    ++ticks;
    // Sample at 100 Hz and retain short digital edges in between.
    // The timer itself reads every 500 Hz sample.
    if(ticks%5==1||std::abs(trace.back().steer-input)>.1)
        trace.push_back({a.clock,input,std::atan2(a.body.r.a.y,a.body.r.a.x)/deg});
    auto& history=pass.recovery;
    if(history.attempts>started&&history.last>=0){
        int bay=history.last;
        auto& m=history.at[bay];
        if(m.number!=1||started>=exercise.kicks)doubled=true;
        else{
            auto& target=moves[started];
            target.bay=bay;
            target.side=track.bays[bay].level>0?1:-1;
            target.impact=m.when;target.speed=m.speed;
            // Coasting from the published entry speed keeps both shots
            // in range. Braking to a crawl cannot win a quick recovery.
            target.slow=m.speed+double(started?12:5)<builder::recipes[exercise.recipe].speed;
            target.early=centred<neutralTicks||direction;
            ++started;
        }
    }
    centred=direction?0:std::min(neutralTicks,centred+1);
    if(started){
        auto& target=moves[started-1];
        const auto& m=history.at[target.bay];
        // An input on the tick of contact was already present when the
        // plate fired. Never call it a zero-latency reaction.
        if(!target.first&&!target.recovery&&direction){
            target.first=direction;target.when=a.clock;
        }
        target.recovery=m.saved;target.yaw=m.yaw;target.excursion=m.offset;
    }
    gates=pass.tally.gates();
    status=pass.state;
    if(!pass.done()&&!doubled&&ticks<17500&&pass.quiet<750)return;
    finished=true;
    assess();
}
void Run::assess(){
    score={};
    if(!finished||doubled||status!=builder::Pass::Completed||started!=lessons[id].kicks)return;
    double sum=0.;
    bool fast=true;
    for(int i=0;i<started;++i){
        if(!moves[i].recovery)return;
        sum+=moves[i].recovery;
        fast&=moves[i].timely();
    }
    score={gates!=needed?Score::Held:fast?Score::Quick:Score::Clean,sum};
}
} // namespace pg::slide
