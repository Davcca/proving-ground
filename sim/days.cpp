#include "days.hpp"
#include "game.hpp"
#include "crash.hpp"
#include <fstream>
#include <cmath>

namespace pg::days {
namespace {
using E=series::Event;
constexpr Plan plans[]={
    {"first","First shift","A tight gate, a sudden turn and a jump. Stop in the rain before the final crush test.",
        "Stock car   /   20 °C   /   80% charge",
        {E::Needle,E::Elk,E::Table,E::Rain,E::Crush}},
    {"hot","Heat soak","Warm the tires on the circle. Watch the brake discs after the split stop. Finish with one pedal.",
        "Hot pavement   /   34 °C   /   80% charge",
        {E::Pad,E::Weave,E::Split,E::Freight,E::Regen}},
    {"frost","Below zero","Climb snow, ice and a split surface. Hold the circle, then catch a slide with the assists off.",
        "Cold tires and battery   /   −8 °C",
        {E::Snow,E::Ice,E::Half,E::Skate,E::Slide}},
    {"cargo","Heavy going","Take a passenger and luggage through the Quarry. Save the service for the roughest crossing.",
        "75 kg passenger   /   45 kg in the trunk",
        {E::Crests,E::Ruts,E::Axle,E::Rock,E::Rally}},
    {"wind","Crosswind","Hold a steady pace across the ripples. Correct for wind over the jumps and go for distance.",
        "Wind from the south   /   5 m/s",
        {E::Tempo,E::Gravel,E::Gap,E::Hills,E::Leap}},
    {"reserve","In reserve","Run the longer routes on low charge. Reach the pits with enough power left for one final impact.",
        "Low battery   /   18% charge",
        {E::Surface,E::Ride,E::Park,E::Tour,E::Pole}},
    {"storm","Second set","Start on 1.6 mm tires. A service puts on a fresh set. Decide when to take it.",
        "Rain and downpours   /   16 °C   /   Worn tires",
        {E::Breakwater,E::Wake,E::ReverseSlalom,E::Upstream,E::Squall}},
    {"white","First snow","Stop in freezing fog, change lanes and link slides. Finish with a full lap on snow.",
        "Freezing fog, then snow   /   −5 °C",
        {E::FogStop,E::SnowElk,E::Link,E::Touchdown,E::White}}
};
constexpr bool covers(){
    int seen[series::count]{};
    for(auto& d:plans)for(auto e:d.test)++seen[int(e)];
    for(int n:seen)if(n!=1)return false;
    return true;
}
static_assert(std::size(plans)==count&&covers());
}
const Plan& plan(int id){return plans[clamp(id,0,count-1)];}
Setup Plan::car(int stage,bool serviced)const{
    Setup s;
    switch(test[0]){
    case E::Pad:s.road.air=s.road.pavement=34.;s.packC=34.;break;
    case E::Snow:s.road.air=s.road.pavement=s.packC=-8.;break;
    case E::Crests:s.load.passenger=75;s.load.ballast=45;break;
    case E::Tempo:s.road.wind.y=5.;break;
    case E::Surface:s.initialSOC=.18;break;
    case E::Breakwater:s.road.air=s.road.pavement=16.;s.load.worn=serviced?0:55;break;
    case E::FogStop:s.road.air=s.road.pavement=-5.;s.packC=-5.;break;
    default:break;
    }
    auto sky=task(stage).sky;
    if(sky!=Weather::Count)s.road.weather=sky;
    return s;
}

double Sheet::elapsed()const{
    double s=0.;
    for(int i=0;i<done;++i)s+=result[i].seconds;
    return s;
}
int Sheet::medals(int id)const{
    int points=0;
    for(int i=0;i<done;++i)points+=plan(id).task(i).award(result[i].value);
    return points;
}
int Sheet::rank(int id)const{return done<stages?0:medals(id)/stages;}
bool Sheet::valid(int id)const{
    if(id<0||id>=count||done<0||done>stages||
        (service!=-1&&(service<1||service>done||service>=stages)))return false;
    for(int i=0;i<stages;i++){
        auto [v,t]=result[i];
        if(i>=done){if(v!=0.||t!=0.)return false;continue;}
        if(!(t>0&&t<=plan(id).task(i).limit+.005&&v>=0&&v<1.e5))return false;
    }
    return true;
}
bool Sheet::beats(int id,const Sheet& b)const{
    if(done!=stages)return false;
    if(!b.done)return true;
    int d=medals(id)-b.medals(id);
    if(d)return d>0;
    if((service<0)!=(b.service<0))return service<0;
    return elapsed()<b.elapsed()-.0001;
}
Sheet Day::score(double value,double seconds)const{
    Sheet after=prior;
    if(after.done<stages)after.result[after.done++]={value,seconds};
    return after;
}
int Book::medals()const{
    int total=0;
    for(int i=0;i<count;++i)total+=entries[i].best.medals(i);
    return total;
}
int Book::complete()const{
    int total=0;
    for(auto& e:entries)total+=e.best.done==stages;
    return total;
}
void Day::begin(int index,const Entry& entry,bool resume){
    *this={};id=index;
    if(resume&&entry.saved()){start=entry.start;prior=entry.session;stored=!entry.changed;return;}
    auto car=std::make_shared<Car>(schedule().car());
    const auto& t=goal();
    car->place(t.spawn.p,t.spawn.yaw,t.speed);
    start=std::move(car);
}
bool Day::needsService(const Car& c){
    if(c.state.ev.cut||c.damage()>=.24||c.state.shell.impactFrame.airbags)return true;
    for(auto& w:c.state.wheels)if(w.detached||w.tire.kPa<60.)return true;
    return false;
}
bool Day::advance(Entry& entry,const Car& previous,const Sheet& completed,bool service){
    if(last()||(service&&!canService())||(!service&&needsService(previous))||
       !completed.valid(id)||completed.done!=stage()+1)return false;

    const auto& t=schedule().task(completed.done);
    auto next=std::make_shared<Car>(schedule().car(completed.done,service||completed.service>=0));
    next->place(t.spawn.p,t.spawn.yaw,t.speed);
    auto& a=next->state;
    const auto& old=previous.state;
    // Transfer is instantaneous. A tow back to the start sets the new
    // pose and neutral controls. The motor speeds match the new rolling
    // start. No new charge, cooling time or driver inputs are invented.
    a.clock=old.clock;a.tick=old.tick;a.random=old.random;
    a.ev.soc=old.ev.soc;a.ev.pack=old.ev.pack;a.ev.coolant=old.ev.coolant;
    a.ev.usedJ=old.ev.usedJ;a.ev.recoveredJ=old.ev.recoveredJ;
    for(int i=0;i<2;++i){
        auto& m=a.ev.motor[i];auto& r=old.ev.motor[i];
        m.temp=r.temp;m.inverter=r.inverter;m.oil=r.oil;
    }
    if(!service){
        a.lighting=old.lighting;
        a.shell=old.shell;
        a.shell.contact=a.shell.noise=a.shell.impact=0;
        relocatePanels(*next,previous.frame());
        auto& hit=a.shell.impactFrame;
        hit.debris={};hit.awake=0;hit.modal=hit.load=hit.pulse=0;
        // A new staging area always breaks a prior contact episode, even
        // if a wheel or the floor was touching a rock at the finish.
        if(hit.hit())hit.lastTime=min(hit.lastTime,a.clock-.12);
        for(auto& node:hit.point){node.contact=0;node.velocity={};}
        for(auto& rib:hit.hood)rib.speed=0;
        for(int i=0;i<4;i++){
            auto& w=a.wheels[i];auto& r=old.wheels[i];
            w.damage=r.damage;w.tire=r.tire;
            for(auto& b:w.tire.band){
                b.sx=b.sy=0;
                // The old road loads and film belong to a different
                // station. Keep wear, temperatures and carried water.
                b.load=b.fx=b.fy=b.slipW=b.film=0;
            }
            w.damperC=r.damperC;w.phase=r.phase;
            w.brake.rotor=r.brake.rotor;w.brake.pad=r.brake.pad;w.brake.wet=r.brake.wet;
        }
    }
    if(!next->healthy())return false;
    prior=completed;
    if(service)prior.service=stage();
    start=std::move(next);entry.session=prior;entry.start=start;
    return true;
}
} // namespace pg::days
